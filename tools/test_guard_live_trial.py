"""Private ROS integration and failure injection for the mock live trial."""

from threading import Event, Thread
from time import monotonic, time_ns
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest
import rclpy
from nav_msgs.msg import Odometry
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from std_msgs.msg import Bool
from std_srvs.srv import SetBool

from care_patrol.person_preview import make_box
from care_patrol.person_stop_guard import DetectionObservation
from care_patrol_guard_live_trial import (
    EventJournal, Feed, Options, completed_evidence, render, run_trial,
)
from care_patrol_mock_cycle import MockFollower, Phase, TrialControl


FRAME = np.full((480, 640, 3), 40, np.uint8)
PERSON = DetectionObservation(True, 0.9, 1, (make_box((50, 50, 150, 350), 0.9, 640, 480),))
CLEAR = DetectionObservation(False)


class Rig:
    def __init__(self, mock, trial, feed, executor):
        self.mock, self.control, self.feed, self.executor = mock, trial, feed, executor
        self.observation = CLEAR
        self.analyze = True
        self.capture = True
        self.next_sample = 0

    def spin(self, seconds=2.0, until=None):
        deadline = monotonic() + seconds
        while monotonic() < deadline:
            if until is not None and until():
                return
            now = monotonic()
            if now >= self.next_sample:
                self.next_sample = now + 0.1
                if self.capture:
                    self.feed.raw.put(FRAME)
                if self.analyze:
                    self.feed.analyzed.put((self.feed.raw.get(), self.observation, now, 0.01))
            self.executor.spin_once(timeout_sec=0.01)
        if until is not None:
            assert until(), self.control.display

    def stop(self):
        self.observation = PERSON
        self.spin(until=lambda: self.control.phase is Phase.STOPPED)

    def approve(self, event_id=None):
        self.feed.complete.put(event_id or self.control.event['event_id'])

    def clear(self):
        self.observation = CLEAR
        self.spin(until=lambda: self.control.absence >= 3 and (
            self.control.journal.evidence_saved(self.control.event['event_id'])))


@pytest.fixture
def rig(tmp_path):
    import os
    assert os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE') == 'LOCALHOST'
    assert not os.environ.get('ROS_STATIC_PEERS')
    context = Context()
    rclpy.init(args=[], context=context, domain_id=173)
    feed = Feed()
    journal = EventJournal(tmp_path)
    mock = MockFollower(context)
    trial = TrialControl(mock, feed, journal, enable_resume=True,
                         response_timeout=0.3, confirmation_timeout=1.2)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(mock)
    executor.add_node(trial)
    try:
        yield Rig(mock, trial, feed, executor)
    finally:
        feed.stop.set()
        executor.shutdown(timeout_sec=1.0)
        trial.destroy_node()
        mock.destroy_node()
        context.shutdown()
        journal.close()


def test_two_cycles_live_frames_and_separate_evidence(rig):
    import json
    paths = []
    for _ in range(2):
        rig.stop()
        event_id = rig.control.event['event_id']
        before = rig.feed.raw.get()[0]
        rig.clear()
        seq, _, _, fresh = render(rig.feed, rig.control.display, monotonic(), before)
        assert fresh and seq > before
        if paths:
            rig.approve(paths[-1].name)
            rig.spin(0.15)
            assert rig.control.phase is Phase.STOPPED
        for _ in range(30):
            rig.approve()
        rig.spin(until=lambda: rig.control.phase in {Phase.RESUMED, Phase.MONITORING})
        paths.append(rig.control.journal.path / event_id)
    assert rig.mock.requests == [True, False, True, False]
    rig.control.journal.close()
    for path in paths:
        record = json.loads((path / 'stop_event.json').read_text())
        assert record['final_state'] == Phase.RESUMED.value
        assert record['stop_requested_at'] <= record['stop_response_at']
        assert record['stop_response_at'] <= record['stop_confirmed_at']
        assert record['completion_at'] <= record['resume_response_at']
        assert record['resume_response_at'] <= record['resume_confirmed_at']
        assert record['captured_at'] < record['detected_at']
        assert record['boxes'][0]['area_ratio'] > 0
        assert (path / 'stop_raw.jpg').is_file()
        assert (path / 'stop_annotated.jpg').is_file()
        print('CYCLE_MS', {
            'stop_request_to_response': 1e3 * (
                record['stop_response_at'] - record['stop_requested_at']),
            'stop_request_to_confirmation': 1e3 * (
                record['stop_confirmed_at'] - record['stop_requested_at']),
            'resume_request_to_response': 1e3 * (
                record['resume_response_at'] - record['resume_requested_at']),
            'resume_request_to_confirmation': 1e3 * (
                record['resume_confirmed_at'] - record['resume_requested_at']),
        })
    assert len(set(paths)) == 2


@pytest.mark.parametrize('condition', ['person', 'short_clear', 'audio', 'ownership', 'disabled'])
def test_completion_declined(rig, condition):
    rig.stop()
    if condition in {'audio', 'ownership', 'disabled'}:
        rig.clear()
    if condition == 'audio':
        rig.control.interaction = SimpleNamespace(active=True)
    elif condition == 'ownership':
        rig.mock.owned_event = 'another event'
    elif condition == 'disabled':
        rig.control.enable_resume = False
    elif condition == 'short_clear':
        rig.observation = CLEAR
    rig.approve()
    rig.spin(0.5)
    expected = Phase.FAULT if condition == 'ownership' else Phase.STOPPED
    assert rig.control.phase is expected
    assert rig.mock.requests == [True]
    assert rig.control.event['completion_at'] is None


@pytest.mark.parametrize('condition', ['capture', 'inference', 'read_error', 'yolo_error', 'quit'])
def test_monitor_loss_or_quit_clears_pending_completion(rig, condition):
    rig.stop()
    rig.clear()
    if condition == 'capture':
        rig.capture = False
        rig.spin(0.6, until=lambda: rig.control.phase is Phase.FAULT)
    elif condition == 'inference':
        rig.analyze = False
        rig.spin(1.2, until=lambda: rig.control.phase is Phase.FAULT)
    elif condition == 'quit':
        rig.feed.stop.set()
    else:
        rig.feed.error = condition
    rig.approve()
    rig.spin(seconds=3.0, until=lambda: rig.control.phase is Phase.FAULT)
    assert rig.mock.requests == [True]
    assert rig.mock.paused


@pytest.mark.parametrize('condition', ['released', 'no_odom', 'old_odom', 'no_stop'])
def test_lost_stop_evidence_cannot_release(rig, condition):
    rig.stop()
    if condition == 'released':
        rig.mock.paused = False
    else:
        def publish():
            if condition != 'no_stop':
                rig.mock.stop.publish(Bool(data=True))
            if condition == 'old_odom':
                message = Odometry()
                message.header.stamp.sec = 1
                rig.mock.odom.publish(message)
            if condition == 'no_stop':
                message = Odometry()
                message.header.stamp = rig.mock.get_clock().now().to_msg()
                rig.mock.odom.publish(message)
        for timer in list(rig.mock.timers):
            timer.cancel()
        rig.mock.create_timer(0.05, publish)
    rig.spin(seconds=3.0, until=lambda: rig.control.phase is Phase.FAULT)
    rig.approve()
    rig.spin(0.1)
    assert rig.mock.requests == [True]


@pytest.mark.parametrize('when', ['stop', 'resume'])
@pytest.mark.parametrize('reply', ['reject', 'timeout', 'late'])
def test_rejected_or_unknown_service_result_never_retries(rig, when, reply):
    if when == 'resume':
        rig.stop()
        rig.clear()
    original = rig.control.client.call_async
    if reply == 'reject':
        # Make the real private service reject the request at its handler.
        def send(request):
            original_future = original(request)
            rig.mock.permit = None
            return original_future
    else:
        pending = rclpy.task.Future()

        def send(request):
            original(request)
            return pending
    rig.control.client.call_async = send
    if when == 'resume':
        rig.approve()
    else:
        rig.observation = PERSON
    rig.spin(until=lambda: rig.control.phase is Phase.FAULT)
    if reply == 'late':
        pending.set_result(SetBool.Response(success=True))
    rig.approve('stale-event')
    rig.spin(0.1)
    assert rig.control.phase is Phase.FAULT
    expected = [True]
    if when == 'resume':
        expected = [True, False] if reply == 'reject' else [True, False, True]
    assert rig.mock.requests == expected
    if when == 'resume':
        assert rig.control.event['resume_outcome'] == (
            'rejected' if reply == 'reject' else 'unknown'
        )
        assert rig.mock.paused


def test_unconfirmed_stop(rig):
    rig.control.tracker.stationary_samples = 1000
    rig.observation = PERSON
    rig.spin(until=lambda: rig.control.phase is Phase.FAULT)
    assert rig.mock.requests == [True]
    assert rig.control.event['stop_confirmed_at'] is None


def test_successful_resume_response_without_moving_odometry_is_unconfirmed(rig):
    rig.stop()
    rig.clear()
    for timer in list(rig.mock.timers):
        timer.cancel()

    def stationary():
        rig.mock.stop.publish(Bool(data=rig.mock.paused))
        message = Odometry()
        message.header.stamp = rig.mock.get_clock().now().to_msg()
        rig.mock.odom.publish(message)

    rig.mock.create_timer(0.05, stationary)
    rig.approve()
    rig.spin(until=lambda: rig.control.phase is Phase.FAULT)
    assert rig.mock.requests == [True, False, True]
    assert rig.control.event['resume_confirmed_at'] is None
    assert rig.control.event['recovery_confirmed_at'] is not None


def test_duplicate_and_stale_frames_do_not_advance_gate(rig):
    rig.capture = rig.analyze = False
    rig.feed.raw.put(FRAME)
    packet = rig.feed.raw.get()
    for _ in range(5):
        rig.feed.analyzed.put((packet, PERSON, monotonic(), 0.01))
        rig.spin(0.03)
    rig.feed.analyzed.put(((2, monotonic() - 3, FRAME), PERSON, monotonic(), 0.01))
    rig.spin(0.1)
    assert rig.mock.requests == []
    assert rig.control.gate.consecutive_frames == 0
    assert not render(rig.feed, rig.control.display, monotonic() + 1, 1)[3]


def test_preview_does_not_paint_older_boxes_on_newer_frame():
    feed = Feed()
    feed.raw.put(FRAME)
    old = feed.raw.get()
    feed.raw.put(FRAME)
    feed.analyzed.put((old, PERSON, monotonic(), 0.01))
    status = (Phase.MONITORING, 1, '', None)
    seq, _, image, matched = render(feed, status, monotonic(), 2)
    assert seq == 2 and not matched
    assert (image[200, 50] == FRAME[200, 50]).all()


def test_failed_image_save_is_not_counted(rig, monkeypatch):
    def fail(*_):
        raise OSError('disk full')
    monkeypatch.setattr('care_patrol_guard_live_trial.write_jpeg', fail)
    rig.stop()
    rig.observation = CLEAR
    rig.spin(0.45)
    rig.approve()
    rig.spin(0.1)
    assert rig.mock.requests == [True]
    assert rig.control.journal.errors
    assert not rig.control.journal.saved
    record = rig.control.journal.path / rig.control.event['event_id'] / 'stop_event.json'
    assert 'disk full' in record.read_text()


def test_shutdown_between_resume_dispatch_and_handler_invalidates_permit(rig):
    rig.stop()
    rig.clear()
    original = rig.control.client.call_async

    def send(request):
        future = original(request)
        rig.feed.stop.set()
        return future

    rig.control.client.call_async = send
    rig.approve()
    rig.spin(until=lambda: rig.control.phase is Phase.FAULT)
    rig.spin(0.1)
    assert rig.mock.requests == [True, False]
    assert rig.mock.paused
    assert rig.control.event['resume_confirmed_at'] is None


def test_duplicate_evidence_id_cannot_replace_original(tmp_path):
    journal = EventJournal(tmp_path)
    event = {
        'event_id': 'test-event', 'count': 0, 'consecutive': 3, 'required': 3,
        'detected': True, 'final_state': Phase.PAUSE_SENT.value,
    }
    try:
        assert journal.start(event, FRAME, ())
        journal.queue.join()
        folder = journal.path / event['event_id']
        original = (folder / 'stop_raw.jpg').read_bytes()
        assert journal.start(event, 255 - FRAME, ())
    finally:
        journal.close()
    assert journal.errors
    assert (folder / 'stop_raw.jpg').read_bytes() == original


def test_capture_exception_still_closes_the_owner():
    feed = Feed()
    source = Mock()
    source.input_mode = 'video'
    source.read.side_effect = RuntimeError('unplugged')
    feed.capture(lambda: source)
    source.close.assert_called_once()
    assert 'unplugged' in feed.error


def test_hung_detector_does_not_publish_after_shutdown():
    feed = Feed()
    entered, release = Event(), Event()

    def predict(_):
        entered.set()
        release.wait(2)
        return CLEAR
    feed.raw.put(FRAME)
    worker = Thread(target=feed.predict, args=(SimpleNamespace(detect=predict),))
    worker.start()
    try:
        assert entered.wait(1)
        feed.stop.set()
    finally:
        release.set()
        worker.join(2)
    assert not worker.is_alive()
    assert feed.analyzed.get() is None


@pytest.mark.parametrize('condition', ['person', 'camera', 'inference', 'quit', 'transport'])
@pytest.mark.parametrize('stage', ['unprocessed', 'executed', 'accepted'])
def test_resume_interruption_resolves_mock_execution(rig, condition, stage):
    rig.stop()
    rig.clear()
    control = rig.control
    original = control.client.call_async
    resume_reply = rclpy.task.Future()

    def send(request):
        return original(request) if request.data else resume_reply

    control.client.call_async = send
    control._try_resume(monotonic())
    assert control.phase is Phase.RESUME_SENT
    if stage != 'unprocessed':
        response = rig.mock._handle(SetBool.Request(data=False), SetBool.Response())
        assert response.success and not rig.mock.paused
    if stage == 'accepted':
        resume_reply.set_result(response)
        control._poll_response(monotonic())
        assert control.phase is Phase.RESUME_PENDING

    if condition == 'person':
        rig.feed.raw.put(FRAME)
        rig.feed.analyzed.put((rig.feed.raw.get(), PERSON, monotonic(), 0.01))
    elif condition in {'camera', 'inference'}:
        rig.feed.error = condition + ' injected failure'
    elif condition == 'quit':
        control.shutdown_requested.set()
        rig.feed.stop.set()
    elif stage != 'accepted':
        resume_reply.set_exception(RuntimeError('injected response transport failure'))
    else:
        # Accepted resume with no subsequent release/motion observation.
        control.deadline = monotonic() - 0.01
    control.step()

    if stage == 'unprocessed':
        response = rig.mock._handle(SetBool.Request(data=False), SetBool.Response())
        assert not response.success
        assert rig.mock.paused
        assert control.event['mock_resume_execution'] == 'unprocessed'
        assert control.phase is Phase.FAULT
        assert control.event['recovery_requested_at'] is None
        assert rig.mock.requests == [True, False]
    else:
        assert control.phase is Phase.RECOVERY_SENT
        assert control.event['recovery_confirmed_at'] is None
        rig.spin(until=lambda: control.phase is Phase.FAULT)
        assert rig.mock.requests == [True, False, True]
        assert rig.mock.paused
        assert control.event['mock_resume_execution'] == 'executed'
        assert control.event['recovery_accepted'] is True
        assert control.event['recovery_confirmed_at'] is not None
    assert control.event['resume_confirmed_at'] is None


@pytest.mark.parametrize('condition', ['expired', 'new_event', 'new_result'])
def test_resume_permit_revalidated_inside_handler_before_control_tick(rig, condition):
    rig.stop()
    rig.clear()
    control = rig.control
    control.client.call_async = lambda _: rclpy.task.Future()
    control._try_resume(monotonic())
    permit = rig.mock.permit
    if condition == 'expired':
        permit.clock = lambda: permit.deadline
        control.clock = permit.clock
    elif condition == 'new_event':
        control.event['event_id'] = 'next event'
    else:
        # Even a clear result is unchecked until the controller consumes its sequence.
        rig.feed.raw.put(FRAME)
        rig.feed.analyzed.put((rig.feed.raw.get(), CLEAR, monotonic(), 0.01))
    response = rig.mock._handle(SetBool.Request(data=False), SetBool.Response())
    assert not response.success and rig.mock.paused
    assert permit.outcome.value == 'rejected'
    assert rig.mock.permit is None


def test_resume_dispatch_exception_keeps_outcome_unknown(rig):
    rig.stop()
    rig.clear()
    rig.control.client.call_async = Mock(side_effect=RuntimeError('dispatch interrupted'))
    rig.control._try_resume(monotonic())
    assert rig.control.phase is Phase.FAULT
    assert rig.control.event['resume_outcome'] == 'unknown'
    assert rig.control.event['mock_resume_execution'] == 'unprocessed'
    assert rig.mock.permit is None and rig.mock.paused
    assert rig.mock.requests == [True]


@pytest.mark.parametrize('recovery', ['reject', 'timeout', 'no_observations'])
def test_recovery_is_not_retried_or_called_confirmed(rig, recovery):
    rig.stop()
    rig.clear()
    control = rig.control
    original = control.client.call_async

    def send(request):
        if not request.data:
            return rclpy.task.Future()
        if recovery == 'reject':
            rig.mock.permit = None
        future = original(request)
        return rclpy.task.Future() if recovery == 'timeout' else future

    control.client.call_async = send
    control._try_resume(monotonic())
    response = rig.mock._handle(SetBool.Request(data=False), SetBool.Response())
    assert response.success
    if recovery == 'no_observations':
        for timer in list(rig.mock.timers):
            timer.cancel()
    rig.feed.error = 'camera disconnected'
    control.step()
    rig.spin(until=lambda: control.phase is Phase.FAULT)
    rig.spin(0.15)
    assert control.event['recovery_requested_at'] is not None
    assert control.event['recovery_confirmed_at'] is None
    assert control.event['recovery_accepted'] is {
        'reject': False, 'timeout': None, 'no_observations': True,
    }[recovery]
    assert rig.mock.requests == [True, False, True]


@pytest.mark.parametrize('during_stop', [True, False])
def test_overwritten_opposite_inference_breaks_consecutive_samples(rig, during_stop):
    if during_stop:
        rig.stop()
        rig.control.absence = 0
    rig.analyze = rig.capture = False
    control = rig.control
    matching, opposite = (CLEAR, PERSON) if during_stop else (PERSON, CLEAR)

    def publish(observation):
        rig.feed.raw.put(FRAME)
        rig.feed.analyzed.put((rig.feed.raw.get(), observation, monotonic(), 0.01))

    publish(matching)
    control.step()
    publish(opposite)  # overlaid in the mailbox before TrialControl sees it
    publish(matching)
    control.step()
    publish(matching)
    control.step()
    if during_stop:
        assert control.absence == 2
        rig.approve()
        control.step()
        assert rig.mock.requests == [True]
    else:
        assert control.gate.consecutive_frames == 2
        assert rig.mock.requests == []


def test_camera_subsampling_is_not_an_inference_gap(rig):
    rig.capture = rig.analyze = False
    for _ in range(3):
        for _ in range(4):
            rig.feed.raw.put(FRAME)
        rig.feed.analyzed.put((rig.feed.raw.get(), PERSON, monotonic(), 0.01))
        rig.control.step()
    assert rig.control.phase is Phase.PAUSE_SENT
    assert rig.control.last_result_seq == 3
    assert rig.control.last_seq == 12


def test_out_of_order_and_stale_inference_reset_absence(rig):
    rig.stop()
    rig.clear()
    rig.analyze = rig.capture = False
    control = rig.control
    latest = rig.feed.analyzed.get()
    control._observe((latest[0] - 1, latest[1], latest[2]), monotonic())
    assert control.absence == 0
    control.absence = 2
    rig.feed.analyzed.put(((latest[2][0][0] + 1, monotonic() - 0.7, FRAME),
                           CLEAR, monotonic(), 0.01))
    control.step()
    assert control.absence == 0


def test_observation_age_is_measured_from_source_not_receipt(rig):
    rig.stop()
    control = rig.control
    now = monotonic()
    control.evidence_after_ns = 0
    control.accepted_after_ns = 0
    control.stop_source_ns = 0
    control.odom_source_ns = 0
    tracker = control.tracker
    tracker.last_stop_observed_at = now - 0.4
    tracker.last_odometry_observed_at = now - 0.2
    tracker.last_odometry_source_stamp_ns = None
    control.observe_stop(Bool(data=True), {'source_timestamp': time_ns() - 300_000_000})
    assert now - tracker.last_stop_observed_at >= 0.28
    message = Odometry()
    stamp = time_ns() - 250_000_000
    message.header.stamp.sec, message.header.stamp.nanosec = divmod(stamp, 1_000_000_000)
    # The odometry was produced just after the delayed stop message.
    control.observe_odom(message)
    assert now - tracker.last_odometry_observed_at >= 0.23
    stop_at = tracker.last_stop_observed_at
    control.observe_stop(Bool(data=True), {'source_timestamp': control.stop_source_ns})
    assert tracker.last_stop_observed_at == stop_at


class SyntheticCapture:
    def __init__(self, scene):
        self.scene = scene
        self.closed = False

    def read(self):
        return True, self.scene[0]

    def close(self):
        self.closed = True


@pytest.mark.parametrize('quit_after_first', [False, True])
def test_required_two_cycles_with_capture_inference_ros_and_journal_threads(
    tmp_path, monkeypatch, quit_after_first,
):
    import json
    from care_patrol_guard_live_trial import render as actual_render

    person_frame = np.full_like(FRAME, 230)
    scene = [person_frame]
    source = SyntheticCapture(scene)
    detector = SimpleNamespace(detect=lambda frame: PERSON if frame[0, 0, 0] > 200 else CLEAR)
    stopped_at = None
    arrivals = 0
    event_id = None
    sent_key = False
    first_resumed = False

    def observed_render(feed, status, now, seq, previous_capture=None):
        nonlocal stopped_at, arrivals, event_id, sent_key, first_resumed
        phase, _, _, current_id = status
        if phase is Phase.STOPPED and current_id != event_id:
            arrivals += 1
            event_id = current_id
            stopped_at = now
            scene[0] = FRAME
            sent_key = False
        elif phase in {Phase.RESUMED, Phase.MONITORING} and arrivals == 1:
            first_resumed = True
            scene[0] = person_frame
        return actual_render(feed, status, now, seq, previous_capture)

    def key(_):
        nonlocal sent_key
        Event().wait(0.01)
        if quit_after_first and first_resumed:
            return ord('q')
        if stopped_at is not None and not sent_key and monotonic() - stopped_at > 0.95:
            sent_key = True
            return ord('c')
        return -1

    monkeypatch.setattr('care_patrol_guard_live_trial.render', observed_render)
    for name in ('namedWindow', 'resizeWindow', 'imshow', 'destroyAllWindows'):
        monkeypatch.setattr('care_patrol_guard_live_trial.cv2.' + name, lambda *args: None)
    monkeypatch.setattr('care_patrol_guard_live_trial.cv2.getWindowProperty', lambda *args: 1)
    monkeypatch.setattr('care_patrol_guard_live_trial.cv2.waitKey', key)
    output = tmp_path / 'two-cycles'
    assert run_trial(Options(10, False, True, 5, 2), lambda: source, detector, output,
                     domain=173, video_rate=30.0) == int(quit_after_first)
    summary = json.loads((output / 'summary.json').read_text())
    expected = 1 if quit_after_first else 2
    assert source.closed and summary['integration_passed'] is not quit_after_first
    assert summary['requests'] == [True, False] * expected
    assert summary['stops_confirmed'] == summary['resumes_confirmed'] == expected
    assert len(list(output.glob('events/*/*/stop_event.json'))) == expected


def test_missing_image_invalidates_completed_cycle(rig):
    rig.stop()
    rig.clear()
    rig.approve()
    rig.spin(until=lambda: bool(rig.control.completed))
    journal = rig.control.journal
    journal.close()
    assert completed_evidence(journal, rig.control.completed)
    (journal.path / rig.control.completed[0] / 'stop_raw.jpg').unlink()
    assert not completed_evidence(journal, rig.control.completed)


@pytest.mark.parametrize('required', [0, 2])
def test_zero_detections_only_passes_performance_mode(tmp_path, required):
    import json
    source = SyntheticCapture([FRAME])
    detector = SimpleNamespace(detect=lambda _: CLEAR)
    output = tmp_path / 'no-detections'
    assert run_trial(Options(0.5, True, True, 5, required), lambda: source, detector, output,
                     domain=173, video_rate=30.0) == bool(required)
    summary = json.loads((output / 'summary.json').read_text())
    assert summary['integration_passed'] is (False if required else None)
    assert summary['requests'] == []


def _replace_mock_timer(rig, publish):
    for timer in list(rig.mock.timers):
        timer.cancel()
    return rig.mock.create_timer(0.05, publish)


@pytest.mark.parametrize('missing', ['stop', 'odom', 'executor'])
def test_temporary_evidence_gap_reconfirms_and_consumes_old_approval(rig, missing):
    import json
    rig.stop()
    rig.clear()
    guard = rig.control
    clear_before = guard.clear_after
    if missing == 'executor':
        # No executor work for longer than the stop TTL. Independent camera data is fresh.
        Event().wait(0.55)
    else:
        def publish_partial():
            if missing == 'odom':
                rig.mock.stop.publish(Bool(data=True))
            else:
                odom = Odometry()
                odom.header.stamp = rig.mock.get_clock().now().to_msg()
                rig.mock.odom.publish(odom)

        timer = _replace_mock_timer(rig, publish_partial)
        rig.spin(until=lambda: guard.phase is Phase.RECONFIRMING)
        timer.cancel()
        rig.mock.create_timer(0.05, rig.mock._publish)
    rig.approve()
    rig.spin(until=lambda: guard.phase is Phase.STOPPED and guard.clear_after > clear_before)
    assert guard.stops_confirmed == 1
    rig.clear()
    assert rig.mock.requests == [True]
    rig.approve()
    rig.spin(until=lambda: len(guard.completed) == 1)
    assert rig.mock.requests == [True, False]
    guard.journal.close()
    snapshots = list(guard.journal.path.glob('diagnostic_*.json'))
    assert len(snapshots) == 1
    snapshot = json.loads(snapshots[0].read_text())
    assert snapshot['kind'] == 'observation_gap'
    assert snapshot['stop_period_sec'] == 0.05
    assert 0 < len(snapshot['history']) <= 256
    assert any(row['callback'] == 'observe_stop' and 'source_ns' in row
               for row in snapshot['history'])
    assert any(row['callback'] == 'observe_odom' and 'age_sec' in row
               for row in snapshot['history'])
    assert any(row['callback'] == 'step' and 'duration_sec' in row
               for row in snapshot['history'])


@pytest.mark.parametrize('adverse', ['false', 'motion', 'ownership'])
def test_adverse_evidence_during_reconfirmation_faults(rig, adverse):
    rig.stop()
    control = rig.control
    control.tracker.last_stop_observed_at = monotonic() - 0.55
    control.step()
    assert control.phase is Phase.RECONFIRMING
    if adverse == 'false':
        control.observe_stop(Bool(data=False), {'source_timestamp': time_ns()})
    elif adverse == 'motion':
        odom = Odometry()
        odom.header.stamp = rig.mock.get_clock().now().to_msg()
        odom.twist.twist.linear.x = 0.2
        control.observe_odom(odom)
    else:
        rig.mock.owned_event = None
        control.step()
    assert control.phase is Phase.FAULT
    assert rig.mock.requests == [True]
    assert control.diagnostic_count == 2


def test_reordered_stationary_sample_preserves_current_stop_evidence(rig):
    rig.stop()
    control = rig.control
    odom = Odometry()
    odom.header.stamp = rig.mock.get_clock().now().to_msg()
    previous = control.tracker.last_odometry_observed_at
    control.observe_stop(Bool(data=True), {'source_timestamp': time_ns()})
    control.observe_odom(odom)
    assert control.tracker.last_odometry_observed_at == previous
    assert control.tracker.confirmed
    assert control.trace[-1]['decision'] == 'discarded: odometry precedes latest stop'


def test_queued_pre_reconfirmation_samples_cannot_restore_stop(rig):
    rig.stop()
    control = rig.control
    control.tracker.last_stop_observed_at = monotonic() - 0.55
    control.step()
    assert control.phase is Phase.RECONFIRMING
    stopping = control.evidence_after_ns - 10
    control.observe_stop(Bool(data=True), {'source_timestamp': stopping})
    odom = Odometry()
    for offset in range(3):
        odom.header.stamp.sec, odom.header.stamp.nanosec = divmod(stopping + 1 + offset, 10**9)
        control.observe_odom(odom)
    rig.approve()
    control.step()
    assert control.phase is Phase.RECONFIRMING
    assert not control.tracker.confirmed
    assert rig.mock.requests == [True]


def test_preview_waits_for_fresh_analysis_to_catch_up_after_raw_fallback():
    feed = Feed()
    status = (Phase.STOPPED, 3, '', None)
    feed.raw.put(FRAME)
    old = feed.raw.get()
    feed.raw.put(FRAME)
    previous = feed.raw.get()
    feed.analyzed.put((old, PERSON, monotonic(), 0.01))
    feed.raw.put(FRAME)
    newer = feed.raw.get()
    seq, _, image, matched = render(feed, status, monotonic(), previous[0], previous[1])
    assert seq == previous[0] and image is None and not matched
    feed.analyzed.put((newer, PERSON, monotonic(), 0.01))
    seq, _, image, matched = render(feed, status, monotonic(), previous[0], previous[1])
    assert seq == newer[0] and matched
    assert not (image[200, 50] == FRAME[200, 50]).all()
    seq, _, image, matched = render(feed, status, monotonic() + 0.51, seq, newer[1])
    assert not matched and image is not None


def test_actual_yolo_and_window_restore_two_mock_cycles_under_executor_delay(
    tmp_path, monkeypatch,
):
    import json
    import os

    model = os.environ.get('CARE_PATROL_LOAD_MODEL')
    video = os.environ.get('CARE_PATROL_LOAD_VIDEO')
    if not model or not video:
        pytest.skip('local model, saved video and desktop required')

    import cv2
    import torch
    from care_patrol.person_stop_guard import YoloPersonDetector

    torch.set_num_threads(2)
    torch.set_num_interop_threads(1)
    cv2.setNumThreads(1)
    detector = YoloPersonDetector(model, 0.5, 640)
    capture = cv2.VideoCapture(video)
    frames = []
    try:
        for _ in range(12):
            ok, image = capture.read()
            assert ok
            frames.append(cv2.resize(image, (640, 480)))
    finally:
        capture.release()
    showing_person = Event()
    showing_person.set()

    class SavedFrames:
        index = 0
        closed = False

        def read(self):
            self.index += 1
            return True, frames[self.index % len(frames)] if showing_person.is_set() else FRAME

        def close(self):
            self.closed = True

    source = SavedFrames()
    original_init = TrialControl.__init__
    control = None
    injected = False

    def with_delay(self, *args, **kwargs):
        nonlocal control
        original_init(self, *args, **kwargs)
        control = self

        def inject():
            nonlocal injected
            if not injected and self.phase is Phase.STOPPED and self.stops_confirmed == 1:
                injected = True
                Event().wait(0.62)

        self.create_timer(0.04, inject)

    monkeypatch.setattr(TrialControl, '__init__', with_delay)
    native_wait = cv2.waitKey
    confirmed_at = None
    approved_at = None

    def operator(delay):
        nonlocal confirmed_at, approved_at
        key = native_wait(delay)
        if control.phase in {Phase.STOPPED, Phase.RECONFIRMING}:
            showing_person.clear()
        elif control.phase in {Phase.RESUMED, Phase.MONITORING} and control.completed:
            showing_person.set()
        if control.phase is Phase.STOPPED and control.clear_after != confirmed_at:
            confirmed_at = control.clear_after
        if (
            confirmed_at is not None and approved_at != confirmed_at
            and control.phase is Phase.STOPPED and control.absence >= 3
            and monotonic() - confirmed_at > 0.8
        ):
            approved_at = confirmed_at
            return ord('c')
        return key

    monkeypatch.setattr(cv2, 'waitKey', operator)
    output = tmp_path / 'real-yolo-window'
    assert run_trial(Options(35, False, True, 5, 2), lambda: source, detector, output,
                     domain=173, video_rate=30.0) == 0
    summary = json.loads((output / 'summary.json').read_text())
    assert injected and source.closed and summary['integration_passed']
    assert summary['requests'] == [True, False, True, False]
    diagnostics = list(output.glob('events/*/diagnostic_*.json'))
    records = [json.loads(path.read_text()) for path in diagnostics]
    assert any(record['kind'] == 'observation_gap' for record in records)
    timers = [row['interval_sec'] for record in records for row in record['history']
              if row['callback'] in {'_publish', 'step'} and row['interval_sec'] is not None]
    assert max(timers) >= 0.5
    print('EXECUTOR_STALL_TRACE', {'max_timer_gap_sec': max(timers), 'snapshots': len(records)})
