"""Guard-gated launcher for the unmodified waypoint follower.

This process owns startup ordering only.  It does not publish velocity commands,
resume the route, or replace the follower's existing stop and cleanup paths.
"""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
import signal
import threading
from time import monotonic
from typing import Any, Optional, Sequence

from care_patrol.person_stop_guard import (
    GuardReadinessSnapshot,
    PersonStopGuard,
    StopState,
)
import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Bool
from std_srvs.srv import SetBool


class LauncherState(str, Enum):
    """Externally inspectable launcher lifecycle states."""

    WAITING_FOR_READY = 'waiting_for_ready'
    READY_CANDIDATE = 'ready_candidate'
    RUNNING = 'running'
    PERSON_HANDLING = 'person_handling'
    START_BLOCKED = 'start_blocked'
    RUNTIME_PAUSE_REQUESTED = 'runtime_pause_requested'
    RUNTIME_PAUSE_ACCEPTED = 'runtime_pause_accepted'
    STOP_HOLD_OBSERVED = 'stop_hold_observed'
    FAULT = 'fault'
    CLOSED = 'closed'


class LauncherAction(str, Enum):
    NONE = 'none'
    START = 'start'
    BLOCK_START = 'block_start'
    REQUEST_RUNTIME_PAUSE = 'request_runtime_pause'
    REPORT_GUARD_FAULT = 'report_guard_fault'


PERSON_STOP_FLOW_STATES = frozenset({
    StopState.WAITING_FOR_SERVICE,
    StopState.REQUEST_SENT,
    StopState.REQUEST_ACCEPTED_UNCONFIRMED,
    StopState.STOP_CONFIRMED,
})


@dataclass(frozen=True)
class LauncherDecision:
    action: LauncherAction
    reason: str = ''
    expected_generation: Optional[int] = None


class LauncherGate:
    """Pure decision state machine, kept independent from ROS transport."""

    def __init__(self) -> None:
        self.state = LauncherState.WAITING_FOR_READY
        self.started = False
        self.start_count = 0
        self._candidate_generation: Optional[int] = None
        self._runtime_pause_requested = False

    def evaluate(
        self,
        snapshot: GuardReadinessSnapshot,
        *,
        navigation_ready: bool,
    ) -> LauncherDecision:
        if self.state in {LauncherState.START_BLOCKED, LauncherState.CLOSED}:
            return LauncherDecision(LauncherAction.NONE)
        if not self.started:
            if snapshot.state is not StopState.MONITORING:
                self.state = LauncherState.START_BLOCKED
                self._candidate_generation = None
                return LauncherDecision(
                    LauncherAction.BLOCK_START,
                    'guard left monitoring before route start: '
                    f'{snapshot.state.value}',
                )
            if not snapshot.ready or not navigation_ready:
                self.state = LauncherState.WAITING_FOR_READY
                self._candidate_generation = None
                return LauncherDecision(LauncherAction.NONE)
            if self._candidate_generation != snapshot.generation:
                self._candidate_generation = snapshot.generation
                self.state = LauncherState.READY_CANDIDATE
                return LauncherDecision(LauncherAction.NONE)
            return LauncherDecision(
                LauncherAction.START,
                expected_generation=snapshot.generation,
            )

        if self._runtime_pause_requested or self.state is LauncherState.FAULT:
            return LauncherDecision(LauncherAction.NONE)
        if snapshot.state in PERSON_STOP_FLOW_STATES:
            self.state = LauncherState.PERSON_HANDLING
            return LauncherDecision(LauncherAction.NONE)
        if snapshot.state is StopState.MONITORING and snapshot.ready:
            self.state = LauncherState.RUNNING
            return LauncherDecision(LauncherAction.NONE)
        self._runtime_pause_requested = True
        if snapshot.state in {
            StopState.REQUEST_REJECTED,
            StopState.REQUEST_OUTCOME_UNKNOWN,
            StopState.SAFETY_VIOLATION,
        }:
            self.state = LauncherState.FAULT
            return LauncherDecision(
                LauncherAction.REPORT_GUARD_FAULT,
                'guard pause path failed after dispatch; automatic retry is forbidden: '
                f'{snapshot.state.value}',
            )
        self.state = LauncherState.RUNTIME_PAUSE_REQUESTED
        return LauncherDecision(
            LauncherAction.REQUEST_RUNTIME_PAUSE,
            'guard monitoring became unavailable during route execution: '
            f'state={snapshot.state.value}, ready={snapshot.ready}',
        )

    def mark_started(self) -> None:
        if self.started:
            raise RuntimeError('Follower.start() was already committed')
        self.started = True
        self.start_count += 1
        self.state = LauncherState.RUNNING

    def invalidate_candidate(self) -> None:
        if not self.started:
            self._candidate_generation = None
            self.state = LauncherState.WAITING_FOR_READY

    def close(self) -> None:
        self.state = LauncherState.CLOSED


class ThesisLauncherCoordinator(Node):
    """Coordinate current guard state with exactly one Follower.start() call."""

    def __init__(self, *, follower: Any, guard: PersonStopGuard) -> None:
        super().__init__('care_patrol_thesis_launcher')
        self.follower = follower
        self.guard = guard
        self.declare_parameter('start_commit_timeout_sec', 2.0)
        self.start_commit_timeout_sec = float(
            self.get_parameter('start_commit_timeout_sec').value
        )
        if self.start_commit_timeout_sec <= 0.0:
            raise ValueError('start_commit_timeout_sec must be positive')
        self.gate = LauncherGate()
        self._terminal_failure = False
        self._pause_future: Optional[Any] = None
        self._runtime_lock = threading.RLock()
        self._pause_sent_at: Optional[float] = None
        self._pause_accepted_at: Optional[float] = None
        self._last_stop_true_at: Optional[float] = None
        # Reuse the guard's configured service/observation contracts.
        self._response_timeout = guard.service_response_timeout_sec
        self._hold_timeout = guard.stop_confirmation_timeout_sec
        self._hold_freshness = guard.stop_observation_timeout_sec
        self._pause_client = self.create_client(SetBool, guard.pause_service)
        self._destroy_started = False
        self._start_timed_out = False
        self._stop_subscription = None
        self._timer = self.create_timer(0.05, self._evaluate)
        self.get_logger().info(
            'Follower constructed but not started; waiting for current guard '
            'readiness and Nav2 action availability'
        )

    @property
    def state(self) -> LauncherState:
        return self.gate.state

    @property
    def terminal_failure(self) -> bool:
        return self._terminal_failure

    def _navigation_ready(self) -> bool:
        action_client = getattr(self.follower, 'action_client', None)
        return bool(
            action_client is not None and action_client.server_is_ready()
        )

    def _evaluate(self) -> None:
        with self._runtime_lock:
            if self._destroy_started or self._terminal_failure:
                return
            if self._pause_sent_at is not None:
                self._check_runtime_pause_deadlines(monotonic())
                return
        snapshot = self.guard.readiness_snapshot()
        decision = self.gate.evaluate(
            snapshot, navigation_ready=self._navigation_ready()
        )
        if decision.action is LauncherAction.START:
            if not self._navigation_ready():
                self.gate.invalidate_candidate()
                return
            self._start_timed_out = False
            watchdog = threading.Timer(
                self.start_commit_timeout_sec,
                self._abort_hung_start,
            )
            watchdog.daemon = True
            watchdog.start()
            try:
                committed = self.guard.execute_if_ready(
                    decision.expected_generation,
                    self.follower.start,
                )
                if not committed:
                    self.gate.invalidate_candidate()
                    return
            except Exception as exc:
                self.gate.state = LauncherState.FAULT
                self._terminal_failure = True
                self.get_logger().fatal(
                    f'Follower.start() failed: {type(exc).__name__}: {exc}'
                )
                return
            finally:
                watchdog.cancel()
            if self._start_timed_out or self.follower._is_shutting_down():
                self.gate.state = LauncherState.FAULT
                self._terminal_failure = True
                self.get_logger().fatal(
                    'Follower.start() did not commit promptly after Nav2 was ready; '
                    'startup was canceled before accepting operation'
                )
                return
            self.gate.mark_started()
            self.get_logger().info(
                'current guard status revalidated; Follower.start() committed once'
            )
        elif decision.action is LauncherAction.BLOCK_START:
            self._terminal_failure = True
            self.get_logger().error(decision.reason)
        elif decision.action is LauncherAction.REQUEST_RUNTIME_PAUSE:
            self.get_logger().error(decision.reason)
            self._request_runtime_pause()
        elif decision.action is LauncherAction.REPORT_GUARD_FAULT:
            with self._runtime_lock:
                self._runtime_fault(decision.reason)

    def _abort_hung_start(self) -> None:
        self._start_timed_out = True
        try:
            self.follower.request_shutdown('thesis launcher start commit timeout')
        except Exception as exc:
            self.get_logger().fatal(
                'could not cancel a hung Follower.start(): '
                f'{type(exc).__name__}: {exc}'
            )

    def _runtime_fault(self, reason: str) -> None:
        """Latch failure: neither late evidence nor a second request may clear it."""
        if self._terminal_failure or self._destroy_started:
            return
        self.gate.state = LauncherState.FAULT
        self._terminal_failure = True
        self._last_stop_true_at = None
        self.get_logger().fatal(
            f'{reason}; no automatic retry or resume; physical intervention is required'
        )

    def _check_runtime_pause_deadlines(self, now: float) -> bool:
        """Call under _runtime_lock, including before accepting incoming evidence."""
        if self._terminal_failure or self._destroy_started:
            return False
        if self._pause_sent_at is None:
            return True
        if self._pause_accepted_at is None:
            if now - self._pause_sent_at >= self._response_timeout:
                self._runtime_fault('runtime pause response timed out; outcome unknown')
                return False
        elif self._last_stop_true_at is None:
            if now - self._pause_accepted_at >= self._hold_timeout:
                self._runtime_fault('runtime pause accepted but stop hold was not observed')
                return False
        elif now - self._last_stop_true_at >= self._hold_freshness:
            self._runtime_fault('runtime pause stop hold observations stopped')
            return False
        return True

    def _request_runtime_pause(self) -> None:
        with self._runtime_lock:
            if (
                self._pause_sent_at is not None
                or self._terminal_failure or self._destroy_started
            ):
                return
            # Latch before calling the client: even a send exception has unknown outcome.
            self._pause_sent_at = monotonic()
            try:
                if not self._pause_client.service_is_ready():
                    self._runtime_fault('existing pause service is unavailable')
                    return
                request = SetBool.Request()
                request.data = True
                self._pause_future = self._pause_client.call_async(request)
                self._pause_future.add_done_callback(self._on_runtime_pause_response)
            except Exception as exc:
                self._runtime_fault(
                    f'runtime pause dispatch failed: {type(exc).__name__}: {exc}'
                )

    def _on_runtime_pause_response(self, future: Any) -> None:
        with self._runtime_lock:
            now = monotonic()
            if (
                self._pause_sent_at is None or future is not self._pause_future
                or self._pause_accepted_at is not None
                or not self._check_runtime_pause_deadlines(now)
            ):
                return
            try:
                response = future.result()
            except Exception as exc:
                self._runtime_fault(
                    f'runtime pause result is unknown: {type(exc).__name__}: {exc}'
                )
                return
            if response is None or not response.success:
                message = '' if response is None else response.message
                self._runtime_fault(f'runtime pause was rejected: {message}')
                return
            self._pause_accepted_at = now
            # Only evidence received after acceptance counts for this request.
            self._last_stop_true_at = None
            self.gate.state = LauncherState.RUNTIME_PAUSE_ACCEPTED
            try:
                # Volatile subscription created after acceptance, like the guard.
                self._stop_subscription = self.create_subscription(
                    Bool, self.guard.stop_confirmation_topic, self._on_stop_hold, 10
                )
            except Exception as exc:
                self._runtime_fault(f'could not observe runtime pause stop hold: {exc}')
                return
            self.get_logger().warning(
                'runtime pause accepted; waiting for a fresh /stop hold signal'
            )

    def _on_stop_hold(self, message: Bool) -> None:
        with self._runtime_lock:
            now = monotonic()
            if (
                self._pause_accepted_at is None
                or not self._check_runtime_pause_deadlines(now)
            ):
                return
            if not bool(message.data):
                if self._last_stop_true_at is not None:
                    self._runtime_fault('runtime pause stop hold was released')
                return
            first = self._last_stop_true_at is None
            self._last_stop_true_at = now
            if first:
                self.gate.state = LauncherState.STOP_HOLD_OBSERVED
                self.get_logger().warning(
                    'current software stop hold observed; this is not proof of physical stop'
                )

    def destroy_node(self) -> bool:
        with self._runtime_lock:
            if self._destroy_started:
                return True
            self._destroy_started = True
            self.gate.close()
        try:
            self._timer.cancel()
        except Exception:
            pass
        return super().destroy_node()


def _load_follower_class() -> Any:
    try:
        from robotbase_waypoint.waypoint_follow import WaypointFollower
    except ImportError as exc:
        raise RuntimeError(
            'robotbase_waypoint overlay is required for thesis_launcher'
        ) from exc
    return WaypointFollower


def main(args: Optional[Sequence[str]] = None) -> int:
    """Run the gated launcher and retain the Follower's cleanup contract."""
    shutdown_event = threading.Event()
    previous_handlers = {}
    follower = None
    guard = None
    coordinator = None
    executor = None
    cleanup_confirmed = False
    run_failed = False

    def handle_signal(_signum: int, _frame: Any) -> None:
        shutdown_event.set()

    try:
        for signum in (signal.SIGINT, signal.SIGTERM):
            previous_handlers[signum] = signal.signal(signum, handle_signal)
        rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
        follower = _load_follower_class()()
        guard = PersonStopGuard()
        coordinator = ThesisLauncherCoordinator(follower=follower, guard=guard)
        executor = MultiThreadedExecutor(num_threads=4)
        executor.add_node(follower)
        executor.add_node(guard)
        executor.add_node(coordinator)
        # Runtime faults stay latched until an operator has established physical
        # safety and explicitly requests process shutdown. release_stop() may unlock.
        while (
            rclpy.ok()
            and not shutdown_event.is_set()
            and (not coordinator.terminal_failure or coordinator.gate.started)
            and (not follower._is_shutting_down()
                 or (coordinator.terminal_failure and coordinator.gate.started))
        ):
            executor.spin_once(timeout_sec=0.1)
    except Exception as exc:
        run_failed = True
        if coordinator is not None:
            coordinator.get_logger().fatal(
                f'thesis launcher terminated: {type(exc).__name__}: {exc}'
            )
        else:
            print(f'thesis launcher initialization failed: {exc}')
    finally:
        if coordinator is not None and coordinator.terminal_failure:
            run_failed = True
        if executor is not None:
            for node in (coordinator, guard, follower):
                if node is not None:
                    try:
                        executor.remove_node(node)
                    except Exception:
                        pass
        for node in (coordinator, guard):
            if node is not None:
                try:
                    node.destroy_node()
                except Exception:
                    run_failed = True
        if follower is not None:
            try:
                try:
                    cleanup_confirmed = bool(follower.release_stop())
                except Exception:
                    run_failed = True
            finally:
                try:
                    follower.destroy_node()
                except Exception:
                    run_failed = True
        if executor is not None:
            try:
                executor.shutdown(timeout_sec=3.0)
            except Exception:
                run_failed = True
        try:
            if rclpy.ok():
                rclpy.shutdown()
        except Exception:
            run_failed = True
        for signum, previous in previous_handlers.items():
            signal.signal(signum, previous)
    return 0 if cleanup_confirmed and not run_failed else 2


if __name__ == '__main__':
    raise SystemExit(main())
