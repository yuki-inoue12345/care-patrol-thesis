"""ROS state machine for the private, in-process live camera trial."""

from collections import deque
from dataclasses import asdict, dataclass, field
from enum import Enum
from functools import wraps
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
STOP_PERIOD = 0.05
CONTROL_PERIOD = 0.02
TRACE_LIMIT = 256


def traced(callback):
    """Keep callback intervals and data in a bounded, executor-owned history."""
    @wraps(callback)
    def wrapped(self, *args, **kwargs):
        started = monotonic()
        previous = self.trace_starts.get(callback.__name__)
        self.trace_starts[callback.__name__] = started
        row = {
            'callback': callback.__name__, 'started_monotonic_sec': started,
            'receive_wall_ns': time_ns(),
            'interval_sec': None if previous is None else started - previous,
        }
        self.trace.append(row)
        outer, self.trace_row = self.trace_row, row
        try:
            return callback(self, *args, **kwargs)
        finally:
            row['duration_sec'] = monotonic() - started
            self.trace_row = outer
    return wrapped


class Phase(str, Enum):
    MONITORING = 'monitoring'
    PAUSE_SENT = 'stop requested'
    STOP_PENDING = 'stop accepted / unconfirmed'
    STOPPED = 'stop confirmed / awaiting completion'
    RECONFIRMING = 'stop observations missing / reconfirming'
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
        self.trace = deque(maxlen=TRACE_LIMIT)
        self.trace_starts = {}
        self.trace_row = None
        self.stop = self.create_publisher(Bool, self.endpoints.stop, 10)
        self.odom = self.create_publisher(Odometry, self.endpoints.odom, 10)
        self.create_service(SetBool, self.endpoints.pause, self._handle)
        self.create_timer(STOP_PERIOD, self._publish)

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

    @traced
    def _publish(self):
        self.trace_row.update(paused=self.paused, event_id=self.owned_event,
                              stop_publish_wall_ns=time_ns())
        self.stop.publish(Bool(data=self.paused))
        message = Odometry()
        message.header.stamp.sec, message.header.stamp.nanosec = divmod(time_ns(), 10**9)
        self.trace_row['odom_header_ns'] = _stamp_ns(message.header.stamp)
        message.twist.twist.linear.x = 0.0 if self.paused else 0.2
        self.odom.publish(message)


def _stamp_ns(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def _speed(vector):
    return math.hypot(vector.x, vector.y, vector.z)


def _source_rejection(stamp, cutoff, previous, age, max_age):
    if stamp <= cutoff:
        return 'discarded: before service acceptance or missing timestamp'
    if stamp <= previous:
        return 'discarded: duplicate or out-of-order source timestamp'
    if age < 0:
        return 'discarded: source timestamp in future'
    if age > max_age:
        return 'discarded: source age expired'
    return None


class TrialControl(Node):
    """All state changes and mock service callbacks run on one ROS executor."""

    def __init__(self, mock, feed, journal, *, enable_resume=False,
                 interaction=None, clock=monotonic, response_timeout=2.0,
                 confirmation_timeout=3.0, startup_timeout=15.0):
        if type(mock) is not MockFollower:
            raise TypeError('trial requires its own in-process MockFollower')
        super().__init__('trial_guard', context=mock.context, use_global_arguments=False)
        self.mock = mock
        self.trace = mock.trace
        self.trace_starts = {}
        self.trace_row = None
        self.diagnostic_count = 0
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
        self.accepted_after_ns = 0
        self.stop_source_ns = 0
        self.odom_source_ns = 0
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
        self.create_timer(CONTROL_PERIOD, self.step)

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
        self._diagnostic('fault', reason)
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

    def _diagnostic(self, kind, reason):
        now = self.clock()
        last_stop, last_odom = (
            self.tracker.last_stop_observed_at, self.tracker.last_odometry_observed_at,
        )
        self.diagnostic_count += 1
        history = [dict(row) for row in self.trace]
        if self.trace_row is not None and history:
            history[-1]['elapsed_at_transition_sec'] = (
                monotonic() - self.trace_row['started_monotonic_sec']
            )
        self.journal.diagnostic(self.diagnostic_count, {
            'kind': kind, 'reason': reason, 'phase_before': self.phase.value,
            'wall_ns': time_ns(), 'monotonic_sec': now, 'event_id': (
                self.event['event_id'] if self.event else None
            ),
            'mock_paused': self.mock.paused, 'mock_owned_event': self.mock.owned_event,
            'stationary_count': self.tracker.stationary_count,
            'stop_hold_observed': self.tracker.stop_hold_observed,
            'stop_age_sec': None if last_stop is None else now - last_stop,
            'odom_age_sec': None if last_odom is None else now - last_odom,
            'stop_source_ns': self.stop_source_ns, 'odom_source_ns': self.odom_source_ns,
            'accepted_after_ns': self.accepted_after_ns,
            'evidence_after_ns': self.evidence_after_ns,
            'stop_period_sec': STOP_PERIOD, 'control_period_sec': CONTROL_PERIOD,
            'stop_max_age_sec': STOP_AGE, 'odom_max_age_sec': ODOM_AGE,
            'history': history,
        })

    def _mock_owns_stop(self):
        return self.mock.paused and self.mock.owned_event == self.event['event_id']

    def _check_hold(self, now):
        if not self._mock_owns_stop():
            self.fault('mock stop hold or ownership lost')
        elif self.phase is Phase.STOPPED and not self.tracker.confirmed:
            issue = self.tracker.safety_issue(now=now)
            if issue not in {
                None, 'stop hold observations stopped', 'odometry observations stopped',
            }:
                self.fault(issue)
                return
            reason = issue or 'stationary evidence count lost'
            self._diagnostic('observation_gap', reason)
            self.mock.permit = None
            self.absence = 0
            self.evidence_after_ns = time_ns()
            self.tracker.mark_service_accepted()
            self.deadline = now + self.confirmation_timeout
            self._update(Phase.RECONFIRMING, reason)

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
        self.accepted_after_ns = self.evidence_after_ns
        self.stop_source_ns = 0
        self.odom_source_ns = 0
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

    @traced
    def observe_stop(self, message, info):
        # Bool has no header. DDS source time excludes queued samples from older phases.
        source = info['source_timestamp']
        now = self.clock()
        age = (time_ns() - source) / 1e9
        self.trace_row.update(source_ns=source, dds_received_ns=info.get('received_timestamp'),
                              age_sec=age, active=message.data, phase=self.phase.value,
                              stationary_count=self.tracker.stationary_count)
        rejected = _source_rejection(
            source, self.accepted_after_ns, self.stop_source_ns, age, STOP_AGE,
        )
        if rejected:
            self.trace_row['decision'] = rejected
            return
        self.stop_source_ns = source
        observed = now - age
        if self.phase in {Phase.STOPPED, Phase.RECONFIRMING}:
            if not message.data:
                self.fault('observed stop=false during mock stop')
                return
            self._check_hold(now)
            if self.phase is Phase.FAULT:
                return
        if source <= self.evidence_after_ns:
            self.trace_row['decision'] = 'discarded: before reconfirmation'
            return
        if self.phase in {
            Phase.STOP_PENDING, Phase.STOPPED, Phase.RECOVERY_PENDING, Phase.RECONFIRMING,
        }:
            self.tracker.observe_stop_hold(message.data, observed_at=observed)
            self.trace_row['decision'] = 'recorded stop evidence'
        elif self.phase is Phase.RESUME_PENDING:
            self.release_at = None if message.data else observed

    @traced
    def observe_odom(self, message):
        stamp = _stamp_ns(message.header.stamp)
        now = self.clock()
        # Same-process mock writes this header from the system-clock epoch.
        age = (time_ns() - stamp) / 1e9
        self.trace_row.update(source_ns=stamp, age_sec=age, phase=self.phase.value,
                              stationary_count=self.tracker.stationary_count)
        rejected = _source_rejection(
            stamp, self.accepted_after_ns, self.odom_source_ns, age, ODOM_AGE,
        )
        if rejected:
            self.trace_row['decision'] = rejected
            return
        self.odom_source_ns = stamp
        linear = _speed(message.twist.twist.linear)
        angular = _speed(message.twist.twist.angular)
        self.trace_row.update(linear=linear, angular=angular)
        if self.phase in {Phase.STOPPED, Phase.RECONFIRMING}:
            if not (
                linear <= self.tracker.linear_threshold
                and angular <= self.tracker.angular_threshold
            ):
                self.fault('observed moving or invalid odometry during mock stop')
                return
            self._check_hold(now)
            if self.phase is Phase.FAULT:
                return
        if stamp <= self.evidence_after_ns:
            self.trace_row['decision'] = 'discarded: before reconfirmation'
            return
        if self.phase in {
            Phase.STOP_PENDING, Phase.STOPPED, Phase.RECOVERY_PENDING, Phase.RECONFIRMING,
        }:
            last_stop = self.tracker.last_stop_observed_at
            if last_stop is not None and now - age < last_stop:
                # An older stationary sample arriving after a newer /stop does not
                # refresh evidence or reset the count in the shared tracker.
                self.trace_row['decision'] = 'discarded: odometry precedes latest stop'
                return
            self.tracker.observe_odometry(linear, angular, observed_at=now - age,
                                          source_timestamp_ns=stamp)
            self.trace_row['decision'] = 'recorded odometry evidence'
            self.trace_row['stationary_count_after'] = self.tracker.stationary_count
        elif (
            self.phase is Phase.RESUME_PENDING and self.release_at is not None
            and now - self.release_at <= STOP_AGE and now < self.deadline
            and stamp > self.stop_source_ns
            and self.mock.released_event == self.event['event_id']
            and not self.mock.paused and math.isfinite(linear) and linear > 0.03
        ):
            self._check_input()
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

    def _check_input(self):
        if self.feed.stop.is_set() or self.shutdown_requested.is_set():
            self.fault('trial canceled')
            return
        if self.feed.error:
            self.fault(self.feed.error)
            return
        raw = self.feed.raw.get()
        latest = self.feed.analyzed.get()
        # Sample the decision time after reading the worker mailboxes.
        now = self.clock()
        if self.trace_row is not None:
            self.trace_row.update(
                raw_age_sec=None if raw is None else now - raw[1],
                inference_capture_age_sec=None if latest is None else now - latest[2][0][1],
                inference_progress_age_sec=None if self.last_result_at is None
                else now - self.last_result_at,
            )
        if raw is None or self.last_result_at is None:
            if now - self.created >= self.startup_timeout:
                self.fault('capture or inference startup timed out')
                return
        elif now - raw[1] > FRAME_AGE:
            self.fault('camera frame age expired')
            return
        if latest is not None:
            if not 0 <= now - latest[2][0][1] <= FRAME_AGE:
                self._observation_break('latest inference is stale')
            else:
                self._observe(latest, now)
        if (
            self.phase not in RECOVERING and self.last_result_at is not None
            and now - self.last_result_at > 1.0
        ):
            self.fault('fresh YOLO result progress timed out')

    @traced
    def step(self):
        self.trace_row.update(phase=self.phase.value,
                              stationary_count=self.tracker.stationary_count)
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
            if self.clear_after is not None and completion[1] > self.clear_after:
                completion_id = completion[2]
        if self.phase in {Phase.STOPPED, Phase.RECONFIRMING}:
            self._check_hold(now)
        if self.phase not in RECOVERING:
            if self.phase is not Phase.FAULT:
                self._check_input()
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
        elif self.phase is Phase.RECONFIRMING:
            if now >= self.deadline:
                self.fault('mock stop reconfirmation timed out: ' + self.note)
            elif self.tracker.confirmed:
                self.clear_after = now
                self.absence = 0
                self.event['stop_reconfirmed_at'] = now
                self._update(Phase.STOPPED, 'stop reconfirmed; press C after fresh clear frames')
        elif self.phase is Phase.STOPPED and completion_id == self.event['event_id']:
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
