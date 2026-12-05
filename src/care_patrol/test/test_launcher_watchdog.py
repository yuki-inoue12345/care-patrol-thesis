"""Regression tests using the production methods without a ROS graph or hardware."""

from concurrent.futures import Future
from threading import Event, RLock, Thread
from types import SimpleNamespace
from unittest.mock import Mock, patch

from care_patrol.person_stop_guard import (
    ConsecutivePersonGate,
    DetectionObservation,
    PersonStopGuard,
    StopState,
)
from care_patrol.thesis_launcher import (
    LauncherAction,
    LauncherGate,
    LauncherState,
    ThesisLauncherCoordinator,
)
import pytest


class GuardHarness:
    """Exercise real guard logic while replacing only devices and ROS transport."""

    def __init__(self, *, warmed=False):
        self._status_lock = RLock()
        self._frame_in_progress = False
        self._input_closed = False
        self._frame_idle = Event()
        self._frame_idle.set()
        self._monitor_started_at = 10.0
        self._last_frame_at = 10.0 if warmed else None
        self._last_inference_at = 10.0 if warmed else None
        self.monitoring_timeout_sec = 2.0
        self.monitoring_startup_timeout_sec = 10.0
        self.state = StopState.MONITORING
        self._destroy_started = False
        self._preview = None
        self._preview_sequence = 0
        self._ready = warmed
        self._ready_published = True
        self._readiness_generation = 1
        self._ready_publisher = Mock()
        self._first_frame_received = warmed
        self._first_inference_succeeded = warmed
        self._readiness_service_wait_started_at = None
        self._processing_timer = Mock()
        self._processing_timer.is_canceled.return_value = False
        self._pause_client = Mock()
        self._pause_client.service_is_ready.return_value = True
        self.pause_service = '/mock/pause'
        self._gate = ConsecutivePersonGate(1)
        self._frame_source = Mock()
        self._frame_source.read.return_value = (True, object())
        self._detector = Mock()
        self._detector.detect.return_value = DetectionObservation(True, 0.9, 1)
        self._try_dispatch_pause = Mock()
        self.get_logger = Mock(return_value=Mock())

    _process_frame = PersonStopGuard._process_frame
    _expire_monitoring_locked = PersonStopGuard._expire_monitoring_locked
    readiness_snapshot = PersonStopGuard.readiness_snapshot
    execute_if_ready = PersonStopGuard.execute_if_ready
    _publish_ready = PersonStopGuard._publish_ready
    _set_state = PersonStopGuard._set_state
    _update_readiness = PersonStopGuard._update_readiness
    _cancel_processing_timer = PersonStopGuard._cancel_processing_timer
    _close_input = PersonStopGuard._close_input
    _stop_input = PersonStopGuard._stop_input
    _monitor_interaction_safety = PersonStopGuard._monitor_interaction_safety


@pytest.mark.parametrize('warmed', [False, True])
@pytest.mark.parametrize('stage', ['read', 'detect'])
def test_hung_frame_does_not_block_watchdog_and_late_result_is_discarded(warmed, stage):
    guard = GuardHarness(warmed=warmed)
    entered, release, snapshot_done = Event(), Event(), Event()
    snapshots = []
    now = [10.1]
    gate = LauncherGate()
    if warmed:
        gate.mark_started()

    def hang(*_args):
        entered.set()
        if not release.wait(4.0):
            raise RuntimeError('test release deadline exceeded')
        if stage == 'read':
            return True, object()
        return DetectionObservation(True, 0.9, 1)

    if stage == 'read':
        guard._frame_source.read.side_effect = hang
    else:
        guard._detector.detect.side_effect = hang

    def take_snapshot():
        snapshots.append(guard.readiness_snapshot())
        snapshot_done.set()

    worker = Thread(target=guard._process_frame, daemon=True)
    reader = Thread(target=take_snapshot, daemon=True)
    with patch('care_patrol.person_stop_guard.monotonic', side_effect=lambda: now[0]):
        worker.start()
        try:
            assert entered.wait(1.0)
            if warmed:
                start = Mock()
                assert not guard.execute_if_ready(1, start)
                start.assert_not_called()
            now[0] = 12.2 if warmed else 20.2
            reader.start()
            assert snapshot_done.wait(1.0), 'watchdog blocked behind device/inference'
            assert snapshots[0].state is StopState.FAULT
            assert not snapshots[0].ready
            decision = gate.evaluate(snapshots[0], navigation_ready=True)
            expected = (
                LauncherAction.REQUEST_RUNTIME_PAUSE if warmed else LauncherAction.BLOCK_START
            )
            assert decision.action is expected
            guard._frame_source.close.assert_not_called()
        finally:
            release.set()
            worker.join(2.0)
            if reader.ident is not None:
                reader.join(2.0)
        assert not worker.is_alive()
        assert not reader.is_alive()
        assert guard.state is StopState.FAULT
        assert not guard.readiness_snapshot().ready
        guard._try_dispatch_pause.assert_not_called()
        guard._frame_source.close.assert_called_once()


def test_idle_stale_readiness_blocks_start_without_new_frame():
    guard = GuardHarness(warmed=True)
    start = Mock()
    with patch('care_patrol.person_stop_guard.monotonic', return_value=12.1):
        assert not guard.execute_if_ready(1, start)
        assert guard.state is StopState.FAULT
    start.assert_not_called()


def test_current_idle_readiness_permits_start():
    guard = GuardHarness(warmed=True)
    start = Mock()
    with patch('care_patrol.person_stop_guard.monotonic', return_value=10.2):
        assert guard.execute_if_ready(1, start)
    start.assert_called_once()


def test_completed_interaction_still_detects_hold_loss():
    guard = GuardHarness(warmed=True)
    guard.state = StopState.STOP_CONFIRMED
    guard._interaction = Mock(active=False)
    guard._confirmation = Mock()
    guard._confirmation.safety_issue.return_value = 'stop hold was released'
    guard._monitor_interaction_safety(12.0)
    assert guard.state is StopState.SAFETY_VIOLATION
    guard._interaction.abort.assert_not_called()


class LauncherHarness:
    """Run real timeout and stop callbacks with a controllable service future."""

    def __init__(self):
        self._runtime_lock = RLock()
        self._destroy_started = False
        self._terminal_failure = False
        self._pause_future = None
        self._pause_sent_at = None
        self._pause_accepted_at = None
        self._last_stop_true_at = None
        self._response_timeout = 5.0
        self._hold_timeout = 10.0
        self._hold_freshness = 0.5
        self.gate = LauncherGate()
        self.gate.mark_started()
        self.gate.state = LauncherState.RUNTIME_PAUSE_REQUESTED
        self.guard = SimpleNamespace(stop_confirmation_topic='/mock/stop')
        self._pause_client = Mock()
        self._pause_client.service_is_ready.return_value = True
        self.future = Future()
        self._pause_client.call_async.return_value = self.future
        self.get_logger = Mock(return_value=Mock())
        self.create_subscription = Mock()

    _request_runtime_pause = ThesisLauncherCoordinator._request_runtime_pause
    _on_runtime_pause_response = ThesisLauncherCoordinator._on_runtime_pause_response
    _on_stop_hold = ThesisLauncherCoordinator._on_stop_hold
    _runtime_fault = ThesisLauncherCoordinator._runtime_fault
    _check_runtime_pause_deadlines = ThesisLauncherCoordinator._check_runtime_pause_deadlines
    _evaluate = ThesisLauncherCoordinator._evaluate


@pytest.fixture
def runtime():
    launcher = LauncherHarness()
    now = [10.0]
    with patch('care_patrol.thesis_launcher.monotonic', side_effect=lambda: now[0]):
        launcher._request_runtime_pause()
        yield launcher, now


def accept(launcher):
    launcher.future.set_result(SimpleNamespace(success=True, message='accepted'))


def stop(launcher, active):
    launcher._on_stop_hold(SimpleNamespace(data=active))


def test_pause_response_timeout_latches_and_ignores_late_response(runtime):
    launcher, now = runtime
    now[0] = 15.0
    launcher._evaluate()
    assert launcher._terminal_failure
    assert launcher.gate.state is LauncherState.FAULT
    accept(launcher)
    stop(launcher, True)
    launcher._request_runtime_pause()
    assert launcher.gate.state is LauncherState.FAULT
    launcher._pause_client.call_async.assert_called_once()
    launcher.create_subscription.assert_not_called()


def test_late_response_is_rejected_even_before_next_timer_tick(runtime):
    launcher, now = runtime
    now[0] = 15.1
    accept(launcher)
    assert launcher._terminal_failure
    assert launcher.gate.state is LauncherState.FAULT


def test_accepted_pause_without_hold_times_out(runtime):
    launcher, now = runtime
    accept(launcher)
    assert launcher.gate.state is LauncherState.RUNTIME_PAUSE_ACCEPTED
    now[0] = 20.0
    launcher._evaluate()
    assert launcher._terminal_failure
    stop(launcher, True)
    assert launcher.gate.state is LauncherState.FAULT


def test_pre_acceptance_true_false_are_not_hold_evidence(runtime):
    launcher, _ = runtime
    stop(launcher, True)
    stop(launcher, False)
    accept(launcher)
    assert launcher.gate.state is LauncherState.RUNTIME_PAUSE_ACCEPTED
    assert launcher._last_stop_true_at is None
    stop(launcher, True)
    assert launcher.gate.state is LauncherState.STOP_HOLD_OBSERVED
    assert not launcher._terminal_failure


def test_hold_false_invalidates_latched_observation(runtime):
    launcher, _ = runtime
    accept(launcher)
    stop(launcher, True)
    stop(launcher, False)
    assert launcher._terminal_failure
    assert launcher.gate.state is LauncherState.FAULT
    stop(launcher, True)
    assert launcher.gate.state is LauncherState.FAULT


@pytest.mark.parametrize('late_message', [False, True])
def test_hold_gap_invalidates_evidence(runtime, late_message):
    launcher, now = runtime
    accept(launcher)
    stop(launcher, True)
    now[0] = 10.6
    if late_message:
        stop(launcher, True)
    else:
        launcher._evaluate()
    assert launcher._terminal_failure
    assert launcher.gate.state is LauncherState.FAULT


def test_hold_periodically_refreshed_stays_observed(runtime):
    launcher, now = runtime
    accept(launcher)
    for i in range(1, 21):
        now[0] = 10.0 + i * 0.1
        stop(launcher, True)
        launcher._evaluate()
    assert launcher.gate.state is LauncherState.STOP_HOLD_OBSERVED
    assert not launcher._terminal_failure


def test_shutdown_discards_pending_response(runtime):
    launcher, _ = runtime
    launcher._destroy_started = True
    launcher.gate.close()
    accept(launcher)
    stop(launcher, True)
    assert launcher.gate.state is LauncherState.CLOSED
    launcher.create_subscription.assert_not_called()


@pytest.mark.parametrize('height', [20, 80, 250])
def test_person_size_never_changes_stop_condition(height):
    from care_patrol.person_preview import make_box

    guard = GuardHarness(warmed=True)
    box = make_box((100, 100, 150, 100 + height), 0.9, 640, 480)
    guard._detector.detect.return_value = DetectionObservation(True, 0.9, 1, (box,))
    with patch('care_patrol.person_stop_guard.monotonic', return_value=10.1):
        guard._process_frame()
    assert guard._try_dispatch_pause.called
    assert guard._gate.latched


def test_preview_failure_does_not_prevent_pause_dispatch():
    guard = GuardHarness(warmed=True)
    guard._preview = Mock()

    def fail_preview(*args, **kwargs):
        assert guard._try_dispatch_pause.call_count == 1
        raise OSError('injected preview failure')

    guard._preview.submit.side_effect = fail_preview
    with patch('care_patrol.person_stop_guard.monotonic', return_value=10.1):
        guard._process_frame()
    assert guard._gate.latched
    assert guard._try_dispatch_pause.call_count == 1
    assert guard._preview.submit.call_count == 1
