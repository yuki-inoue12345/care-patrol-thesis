"""ROS state machine for the private, in-process live camera trial."""

from dataclasses import asdict, dataclass, field
from enum import Enum
import math
from threading import Event
from time import monotonic, time_ns
from typing import Callable
from uuid import uuid4

from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Bool
from std_srvs.srv import SetBool

from care_patrol.person_stop_guard import (
    ConsecutivePersonGate, StopConfirmationTracker,
)


FRAME_AGE = 0.5
OBSERVATION_GAP = 0.6
ABSENCE_SAMPLES = 3
STOP_AGE = 0.5
ODOM_AGE = 1.0


class Phase(str, Enum):
    MONITORING = 'monitoring'
    PAUSE_SENT = 'stop requested'
    STOP_PENDING = 'stop accepted / unconfirmed'
    STOPPED = 'stop confirmed / awaiting completion'
    RESUME_SENT = 'resume requested'
    RESUME_PENDING = 'resume accepted / unconfirmed'
    RESUMED = 'mock resume confirmed'
    RECOVERY_SENT = 'recovery stop requested'
    RECOVERY_PENDING = 'recovery stop accepted / unconfirmed'
    FAULT = 'fault'


RESUMING = {Phase.RESUME_SENT, Phase.RESUME_PENDING}
RECOVERING = {Phase.RECOVERY_SENT, Phase.RECOVERY_PENDING}


class ResumeOutcome(str, Enum):
    UNPROCESSED = 'unprocessed'
    REJECTED = 'rejected'
    EXECUTED = 'executed'
    UNKNOWN = 'unknown'
    CONFIRMED = 'confirmed'


@dataclass
class Permit:
    pause: bool
    event_id: str
    deadline: float
    clock: Callable[[], float]
    blocked: Callable[[], bool]
    outcome: ResumeOutcome = ResumeOutcome.UNPROCESSED


@dataclass(frozen=True)
class Endpoints:
    namespace: str = field(default_factory=lambda: '/care_patrol_mock_' + uuid4().hex)

    @property
    def pause(self):
        return self.namespace + '/pause'

    @property
    def stop(self):
        return self.namespace + '/stop'

    @property
    def odom(self):
        return self.namespace + '/odom'


class MockFollower(Node):
    """Own the trial endpoints and release only a pause created by this trial."""

    def __init__(self, context):
        super().__init__('trial_follower', context=context, use_global_arguments=False)
        self.endpoints = Endpoints()
        self.paused = False
        self.owned_event = None
        self.released_event = None
        self.permit = None
        self.requests = []
        self.stop = self.create_publisher(Bool, self.endpoints.stop, 10)
        self.odom = self.create_publisher(Odometry, self.endpoints.odom, 10)
        self.create_service(SetBool, self.endpoints.pause, self._handle)
        self.create_timer(0.05, self._publish)

    def _handle(self, request, response):
        self.requests.append(bool(request.data))
        permit = self.permit
        if permit is None or permit.pause != request.data:
            response.message = 'no matching one-shot trial permit'
            return response
        self.permit = None
        event_id = permit.event_id
        if permit.clock() >= permit.deadline or permit.blocked() or (
            permit.clock() >= permit.deadline
        ):
            permit.outcome = ResumeOutcome.REJECTED
            response.message = 'trial permit expired or invalidated'
            return response
        if request.data and not self.paused:
            self.paused = True
            self.owned_event = event_id
            self.released_event = None
            response.success = True
        elif not request.data and self.paused and self.owned_event == event_id:
            self.paused = False
            self.owned_event = None
            self.released_event = event_id
            response.success = True
        permit.outcome = ResumeOutcome.EXECUTED if response.success else ResumeOutcome.REJECTED
        response.message = 'mock state changed' if response.success else 'mock ownership mismatch'
        return response

    def _publish(self):
        self.stop.publish(Bool(data=self.paused))
        message = Odometry()
        message.header.stamp = self.get_clock().now().to_msg()
        message.twist.twist.linear.x = 0.0 if self.paused else 0.2
        self.odom.publish(message)


def _stamp_ns(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def _speed(vector):
    return math.hypot(vector.x, vector.y, vector.z)


class TrialControl(Node):
    """All state changes and mock service callbacks run on one ROS executor."""

    def __init__(self, mock, feed, journal, *, enable_resume=False,
                 interaction=None, clock=monotonic, response_timeout=2.0,
                 confirmation_timeout=3.0, startup_timeout=15.0):
        if type(mock) is not MockFollower:
            raise TypeError('trial requires its own in-process MockFollower')
        super().__init__('trial_guard', context=mock.context, use_global_arguments=False)
        self.mock = mock
        self.feed = feed
        self.journal = journal
        self.enable_resume = enable_resume
        self.interaction = interaction
        self.clock = clock
        self.response_timeout = response_timeout
        self.confirmation_timeout = confirmation_timeout
        self.startup_timeout = startup_timeout
        self.created = clock()
        self.phase = Phase.MONITORING
        self.display = (self.phase, 0, '', None)
        self.note = ''
        self.event = None
        self.stops_confirmed = 0
        self.completed = []
        self.shutdown_requested = Event()
        self.shutdown_settled = Event()
        self.resume_permit = None
        self.recovery_reason = None
        self.future = None
        self.deadline = None
        self.evidence_after_ns = 0
        self.stop_source_ns = 0
        self.release_at = None
        self.last_seq = 0
        self.last_result_seq = 0
        self.last_capture = None
        self.last_result_at = None
        self.absence = 0
        self.clear_after = None
        self.resumed_at = None
        self.completion_seq = 0
        self.gate = ConsecutivePersonGate(3)
        self.tracker = StopConfirmationTracker(
            require_odometry=True, stationary_samples=3,
            linear_threshold=0.03, angular_threshold=0.05,
            stop_observation_timeout_sec=STOP_AGE,
            odometry_observation_timeout_sec=ODOM_AGE, clock=clock,
        )
        self.client = self.create_client(SetBool, mock.endpoints.pause)
        self.create_subscription(Bool, mock.endpoints.stop, self.observe_stop, 10)
        self.create_subscription(
            Odometry, mock.endpoints.odom, self.observe_odom, qos_profile_sensor_data,
        )
        self.create_timer(0.02, self.step)

    def _update(self, phase, note=''):
        self.phase = phase
        self.note = note
        self._display()
        if self.event is not None:
            self.event['final_state'] = phase.value
            self.event['reason'] = note or None
            self.journal.update(self.event)

    def _display(self):
        event_id = self.event['event_id'] if self.event is not None else None
        self.display = (self.phase, self.gate.consecutive_frames, self.note, event_id)

    def fault(self, reason):
        if self.phase is Phase.FAULT:
            return
        self.mock.permit = None
        self.future = None
        self._reset_gate()
        if self.phase in RESUMING:
            recorded = self.event['resume_outcome']
            self._record_resume_execution(
                ResumeOutcome(recorded) if recorded in {'unknown', 'rejected'} else None
            )
            if self.mock.released_event == self.event['event_id'] and not self.mock.paused:
                self.recovery_reason = reason
                error = self._dispatch(True, self.clock(), recovery=True)
                if not error:
                    self._update(Phase.RECOVERY_SENT, reason)
                    return
                reason += f'; recovery dispatch failed: {error}'
                self.mock.permit = None
        if self.phase in RECOVERING:
            if not reason.startswith(self.recovery_reason):
                reason = f'{self.recovery_reason}; recovery unconfirmed: {reason}'
        self._update(Phase.FAULT, reason)
        self.get_logger().error(reason)

    def _record_resume_execution(self, outcome=None):
        actual = self.resume_permit.outcome
        self.event['mock_resume_execution'] = actual.value
        self.event['resume_outcome'] = (outcome or actual).value

    def _dispatch(self, pause, now, *, recovery=False):
        if not self.client.service_is_ready():
            return 'private mock pause service unavailable'
        key = 'recovery' if recovery else 'stop' if pause else 'resume'
        self.event[f'{key}_requested_at'] = now
        event_id = self.event['event_id']
        self.deadline = now + self.response_timeout

        def blocked():
            if self.event is None or self.event['event_id'] != event_id:
                return True
            if recovery:
                return self.phase is not Phase.RECOVERY_SENT or (
                    self.mock.released_event != event_id or self.mock.paused
                )
            if self.shutdown_requested.is_set() or self.feed.stop.is_set():
                return True
            if pause:
                return self.phase is not Phase.PAUSE_SENT
            return self.phase is not Phase.RESUME_SENT or self._release_blocked()

        permit = Permit(pause, event_id, self.deadline, self.clock, blocked)
        self.mock.permit = permit
        if pause:
            self.tracker.mark_request_dispatched()
        else:
            self.resume_permit = permit
            self._record_resume_execution()
        self.phase = Phase.RECOVERY_SENT if recovery else (
            Phase.PAUSE_SENT if pause else Phase.RESUME_SENT
        )
        self.event['final_state'] = self.phase.value
        try:
            self.future = self.client.call_async(SetBool.Request(data=pause))
        except Exception as exc:
            if not pause:
                self._record_resume_execution(ResumeOutcome.UNKNOWN)
            return f'{key} dispatch outcome unknown: {exc}'
        self._display()
        return None

    def _poll_response(self, now):
        if now >= self.deadline:
            if self.phase is Phase.RESUME_SENT:
                self._record_resume_execution(ResumeOutcome.UNKNOWN)
            self.fault('service response timed out; outcome unknown')
            return
        if not self.future.done():
            return
        recovery = self.phase is Phase.RECOVERY_SENT
        pause = recovery or self.phase is Phase.PAUSE_SENT
        key = 'recovery' if recovery else 'stop' if pause else 'resume'
        self.event[f'{key}_response_at'] = now
        future, self.future = self.future, None
        self.mock.permit = None
        try:
            response = future.result()
        except Exception as exc:
            if not pause:
                self._record_resume_execution(ResumeOutcome.UNKNOWN)
            self.fault(f'service response failed: {exc}')
            return
        if response is None or not response.success:
            if not pause:
                self._record_resume_execution(
                    ResumeOutcome.UNKNOWN if response is None else ResumeOutcome.REJECTED
                )
            if recovery and response is not None:
                self.event['recovery_accepted'] = False
            self.fault('service rejected: ' + (response.message if response else 'empty response'))
            return
        self.evidence_after_ns = time_ns()
        self.stop_source_ns = 0
        self.deadline = now + self.confirmation_timeout
        if pause:
            self.tracker.mark_service_accepted()
            if recovery:
                self.event['recovery_accepted'] = True
                self._update(Phase.RECOVERY_PENDING, self.recovery_reason)
            else:
                self._update(Phase.STOP_PENDING)
        else:
            if self.mock.released_event != self.event['event_id'] or self.mock.paused:
                self._record_resume_execution(ResumeOutcome.UNKNOWN)
                self.fault('resume response does not match the mock release')
                return
            self._record_resume_execution()
            self.release_at = None
            self._update(Phase.RESUME_PENDING)

    def observe_stop(self, message, info):
        # Bool has no header. DDS source time excludes queued samples from older phases.
        source = info['source_timestamp']
        age = (time_ns() - source) / 1e9
        if source <= max(self.evidence_after_ns, self.stop_source_ns) or not 0 <= age <= STOP_AGE:
            return
        self.stop_source_ns = source
        now = self.clock()
        observed = now - age
        if self.phase in {Phase.STOP_PENDING, Phase.STOPPED, Phase.RECOVERY_PENDING}:
            if self.phase is Phase.STOPPED and not self.tracker.confirmed:
                self.fault('stop evidence expired before this stop sample')
                return
            self.tracker.observe_stop_hold(message.data, observed_at=observed)
            if self.phase is Phase.STOPPED and not message.data:
                self.fault('stop hold released before authorized resume')
        elif self.phase is Phase.RESUME_PENDING:
            self.release_at = None if message.data else observed

    def observe_odom(self, message):
        stamp = _stamp_ns(message.header.stamp)
        age = (self.get_clock().now().nanoseconds - stamp) / 1e9
        if (
            stamp <= self.evidence_after_ns
            or not 0 <= age <= ODOM_AGE
        ):
            return
        now = self.clock()
        linear = _speed(message.twist.twist.linear)
        angular = _speed(message.twist.twist.angular)
        if self.phase in {Phase.STOP_PENDING, Phase.STOPPED, Phase.RECOVERY_PENDING}:
            if self.phase is Phase.STOPPED and not self.tracker.confirmed:
                self.fault('stop evidence expired before this odometry sample')
                return
            accepted = self.tracker.observe_odometry(linear, angular, observed_at=now - age,
                                                     source_timestamp_ns=stamp)
            if accepted and self.phase is Phase.STOPPED:
                issue = self.tracker.safety_issue(now=now)
                if issue:
                    self.fault(issue)
        elif (
            self.phase is Phase.RESUME_PENDING and self.release_at is not None
            and now - self.release_at <= STOP_AGE and now < self.deadline
            and stamp > self.stop_source_ns
            and self.mock.released_event == self.event['event_id']
            and not self.mock.paused and math.isfinite(linear) and linear > 0.03
        ):
            self._check_input(now)
            if self.phase is not Phase.RESUME_PENDING:
                return
            self.event['resume_confirmed_at'] = now
            self._record_resume_execution(ResumeOutcome.CONFIRMED)
            self.gate = ConsecutivePersonGate(3)
            self.resumed_at = now
            self._update(Phase.RESUMED)
            self.completed.append(self.event['event_id'])
            self.event = None
            self.resume_permit = None

    def _reset_gate(self):
        self.gate = ConsecutivePersonGate(3)
        self.absence = 0

    def _observation_break(self, reason):
        self._reset_gate()
        if self.phase in RESUMING:
            self.fault(reason)
        else:
            self._display()

    def _observe(self, result, now):
        result_seq, _, result = result
        packet, observation, _finished, _duration = result
        seq, captured, frame = packet
        if result_seq == self.last_result_seq:
            return
        if result_seq < self.last_result_seq:
            self._observation_break('out-of-order inference result')
            return
        if result_seq != self.last_result_seq + 1:
            self._observation_break('inference result gap')
            if self.phase in RECOVERING or self.phase is Phase.FAULT:
                return
        self.last_result_seq = result_seq
        if seq <= self.last_seq:
            self._observation_break('camera frame repeated or out of order')
            return
        self.last_seq = seq
        if not 0 <= now - captured <= FRAME_AGE:
            self._observation_break('stale inference frame')
            return
        if (
            self.last_capture is not None
            and not 0 < captured - self.last_capture <= OBSERVATION_GAP
        ):
            self._observation_break('capture timestamp gap or reversal')
            if self.phase in RECOVERING or self.phase is Phase.FAULT:
                return
        if self.last_capture is not None and captured <= self.last_capture:
            return
        self.last_capture = captured
        self.last_result_at = now
        if self.phase in {Phase.MONITORING, Phase.RESUMED}:
            if self.resumed_at is not None and captured <= self.resumed_at:
                return
            # No suppression interval after release. Results from before it are excluded.
            if self.gate.observe(observation.detected):
                self.event = dict.fromkeys((
                    'stop_requested_at', 'stop_response_at', 'stop_confirmed_at',
                    'completion_at', 'resume_requested_at', 'resume_response_at',
                    'resume_confirmed_at', 'resume_outcome', 'mock_resume_execution',
                    'recovery_requested_at', 'recovery_response_at',
                    'recovery_accepted', 'recovery_confirmed_at', 'reason',
                ))
                self.event.update(
                    event_id=uuid4().hex, detected_at=now, captured_at=captured,
                    sequence=seq, inference_sequence=result_seq,
                    confidence=observation.max_confidence,
                    count=observation.count, consecutive=self.gate.consecutive_frames,
                    required=self.gate.required_frames,
                    detected=True, boxes=[asdict(box) for box in observation.boxes],
                    final_state=self.phase.value,
                )
                error = self._dispatch(True, now)
                queued = self.journal.start(self.event, frame, observation.boxes)
                if error:
                    self.fault(error)
                elif not queued:
                    self.fault('evidence queue unavailable')
            else:
                self._display()
                if self.phase is Phase.RESUMED:
                    self.phase = Phase.MONITORING
        elif self.phase is Phase.STOPPED and captured > self.clear_after:
            self.absence = (
                0 if observation.detected or observation.count
                else min(ABSENCE_SAMPLES, self.absence + 1)
            )
        elif (
            self.phase in RESUMING
            and (observation.detected or observation.count)
        ):
            self.fault('person reappeared while resume outcome was pending')

    def _check_input(self, now):
        if self.feed.stop.is_set() or self.shutdown_requested.is_set():
            self.fault('trial canceled')
            return
        if self.feed.error:
            self.fault(self.feed.error)
            return
        raw = self.feed.raw.get()
        if raw is None or self.last_result_at is None:
            if now - self.created >= self.startup_timeout:
                self.fault('capture or inference startup timed out')
                return
        elif now - raw[1] > FRAME_AGE or now - self.last_result_at > 1.0:
            self.fault('camera or YOLO progress timed out')
            return
        latest = self.feed.analyzed.get()
        if latest is not None:
            if not 0 <= now - latest[2][0][1] <= FRAME_AGE:
                self._observation_break('latest inference is stale')
                return
            self._observe(latest, now)

    def step(self):
        closing = self.shutdown_requested.is_set()
        if closing and self.phase not in RESUMING | RECOVERING:
            self.mock.permit = None
            self.shutdown_settled.set()
            return
        if self.phase is Phase.FAULT:
            return
        now = self.clock()
        completion = self.feed.complete.get()
        completion_id = None
        if completion is not None and completion[0] > self.completion_seq:
            self.completion_seq = completion[0]
            completion_id = completion[2]
        if self.phase not in RECOVERING:
            self._check_input(now)
        if self.phase in {Phase.PAUSE_SENT, Phase.RESUME_SENT, Phase.RECOVERY_SENT}:
            self._poll_response(now)
        elif self.phase in {Phase.STOP_PENDING, Phase.RECOVERY_PENDING}:
            if now >= self.deadline:
                self.fault('stop confirmation timed out')
            elif self.tracker.confirmed:
                if self.phase is Phase.RECOVERY_PENDING:
                    self.event['recovery_confirmed_at'] = now
                    self._update(Phase.FAULT, self.recovery_reason + '; mock stop reconfirmed')
                else:
                    self.event['stop_confirmed_at'] = self.clear_after = now
                    self.stops_confirmed += 1
                    self.absence = 0
                    self._update(Phase.STOPPED)
        elif self.phase is Phase.STOPPED:
            issue = self.tracker.safety_issue(now=now)
            if issue:
                self.fault(issue)
                return
            if completion_id == self.event['event_id']:
                self._try_resume(now)
        elif self.phase is Phase.RESUME_PENDING and now >= self.deadline:
            self.fault('mock resume unconfirmed; no retry')

    def _release_blocked(self):
        now = self.clock()
        result = self.feed.analyzed.get()
        raw = self.feed.raw.get()
        return (
            not self.enable_resume or self.absence < ABSENCE_SAMPLES
            or result is None or raw is None
            or result[0] != self.last_result_seq
            or result[2][1].detected or result[2][1].count
            or not 0 <= now - result[2][0][1] <= FRAME_AGE
            or not 0 <= now - raw[1] <= FRAME_AGE
            or self.feed.error or self.feed.stop.is_set()
            or not self.tracker.confirmed or self.tracker.safety_issue(now=now)
            or self.mock.owned_event != self.event['event_id'] or not self.mock.paused
            or getattr(self.interaction, 'active', False)
            or not self.journal.evidence_saved(self.event['event_id'])
        )

    def _try_resume(self, now):
        if self._release_blocked():
            self.note = 'completion declined: check fresh clear view, stop hold and mock ownership'
            self._display()
            return
        self.event['completion_at'] = now
        error = self._dispatch(False, now)
        if error:
            self.fault(error)
        else:
            self.journal.update(self.event)
