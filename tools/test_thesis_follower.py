"""Local integration of the Renya subclass with simulated Nav2 and Odometry."""

import json
import os
from pathlib import Path
from threading import Thread
from time import monotonic, sleep
from types import SimpleNamespace
from uuid import uuid4

from care_patrol.person_stop_guard import DetectionObservation, YoloPersonDetector
from care_patrol.thesis_follower import CarePatrolFollower
from care_patrol.thesis_protocol import decode, encode, isolated_args, STOP_AGE
from care_patrol_follower_camera import Camera
from care_patrol_follower_display import FollowerDisplay, WINDOW_SIZE
from care_patrol_guard_live_trial import EventJournal, Feed, render
from care_patrol_mock_nav2 import MockExecutor, MockNav2
import cv2
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
import numpy as np
import pytest
import rclpy
from rclpy.action import GoalResponse
from rclpy.executors import SingleThreadedExecutor
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool


class Trial:
    def __init__(self, waypoints, mode, loop, *, dynamic_map_tf=False,
                 ignore_terminal_map_change=False, **waypoint_options):
        self.namespace = '/care_patrol_trial_' + uuid4().hex[:12]
        rclpy.init(args=isolated_args(self.namespace, waypoints, mode, loop, **waypoint_options))
        self.nav = MockNav2(
            self.namespace, mode, dynamic_map_tf=dynamic_map_tf,
        )
        self.nav_executor = MockExecutor(num_threads=5)
        self.nav_executor.add_node(self.nav)
        self.nav_thread = Thread(target=self.nav_executor.spin_mock, args=(self.nav,), daemon=True)
        self.nav_thread.start()
        self.follower = CarePatrolFollower(
            self.namespace, ignore_terminal_map_change=ignore_terminal_map_change)
        self.driver = rclpy.create_node('test_camera', namespace=self.namespace,
                                        use_global_arguments=False)
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.follower)
        self.executor.add_node(self.driver)
        self.camera = uuid4().hex
        self.sequence = 0
        self.status = {}
        self.input = self.driver.create_publisher(String, 'person/input', 10)
        self.driver.create_subscription(String, 'person/status', self.receive, 10)
        self.manual = self.driver.create_client(SetBool, 'care_patrol_follower/set_paused')
        self._drain_result = None
        self.camera_nodes = []

    def receive(self, message):
        self.status = decode(message)
        status = self.status
        if (not self.camera_nodes and status.get('phase') in ('held', 'vision_wait')
                and status.get('event') and not status.get('area_ack')):
            self.send('arrival_ack', event=status['event'], session=status['area_session'])

    def tick(self, seconds=0.05):
        end = monotonic() + seconds
        while monotonic() < end:
            self.executor.spin_once(timeout_sec=0.01)

    def send(self, kind, **fields):
        self.input.publish(encode(
            kind=kind, generation=self.status['generation'], camera=self.camera,
            sent=monotonic(), **fields,
        ))

    def obs(self, present=False, *, age=0.0):
        self.sequence += 1
        self.send('observation', event=f'{self.camera}_{self.sequence}',
                  sequence=self.sequence, present=present, capture=monotonic() - age)
        self.tick()

    def wait(self, predicate, *, observe=False, timeout=4.0):
        end = monotonic() + timeout
        while not predicate() and monotonic() < end:
            if observe:
                self.obs()
            else:
                self.tick()
        assert predicate(), (self.status, self.nav.goals, self.nav.locks)

    def start(self):
        self.wait(lambda: bool(self.status), timeout=3.0)
        self.tick(0.2)
        assert self.nav.goals == []
        for _ in range(4):
            self.obs(True)
        assert self.nav.goals == []
        self.wait(lambda: self.status['phase'] == 'running' and self.nav.goals,
                  observe=True, timeout=8.0)

    def stop(self):
        self.nav.cancel_delay = 0.22
        canceled_before = self.nav.canceled_results
        for _ in range(3):
            self.obs(True)
        self.wait(lambda: self.status['phase'] == 'stopping', timeout=0.5)
        assert self.nav.canceled_results == canceled_before
        self.wait(lambda: self.status['phase'] == 'held', observe=True)
        assert self.nav.locked and self.nav.canceled_results == self.nav.cancels
        assert self.follower.person_search_waiting and self.follower.area_stage == 'search'
        assert self.follower.person_search_goal_index == self.follower.index
        return dict(self.status)

    def absence(self):
        self.wait(lambda: self.status['absent'] >= 3 and self.status.get('area_ack'), observe=True)

    def c(self, *, event=None, window=None, sequence=None, session=None):
        self.send('complete', event=self.status['event'] if event is None else event,
                  window=self.status['window'] if window is None else window,
                  sequence=self.sequence if sequence is None else sequence,
                  session=self.status.get('area_session') if session is None else session)
        self.tick()

    def hand(self, active):
        future = self.manual.call_async(SetBool.Request(data=active))
        self.wait(future.done)
        assert future.result().success

    def drain(self):
        if self._drain_result is None:
            self.executor.add_node(self.follower)
            self._drain_result = self.follower.release_stop(executor=self.executor)
        return self._drain_result

    def close(self):
        try:
            self.drain()
        finally:
            # Goal draining still uses the same live ROS context and executor.
            try:
                self.nav_executor.close_mock(self.nav, self.nav_thread)
            finally:
                self.executor.shutdown()
                for camera in self.camera_nodes:
                    camera.destroy_node()
                self.driver.destroy_node()
                self.follower.destroy_node()
                rclpy.try_shutdown()


@pytest.fixture
def trial_factory(monkeypatch, tmp_path):
    monkeypatch.setenv('ROS_DOMAIN_ID', '173')
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    monkeypatch.delenv('ROS_STATIC_PEERS', raising=False)
    monkeypatch.delenv('ROS_DISCOVERY_SERVER', raising=False)
    route = tmp_path / 'route.yaml'
    route.write_text('waypoints:\n'
                     '- {x: 4.0, y: 0.0, angle_radians: 0.0}\n'
                     '- {x: 8.0, y: 0.0, angle_radians: 0.0}\n'
                     '- {x: 12.0, y: 0.0, angle_radians: 0.0}\n')
    trials = []

    def create(mode='to_pose', loop=False, *, dynamic_map_tf=False, terminal_marker=False, **waypoint_options):
        if terminal_marker:
            route.write_text(route.read_text().replace(
                'x: 12.0, y: 0.0, angle_radians: 0.0}',
                'x: 12.0, y: 0.0, angle_radians: 0.0, change_map: same-floor-end}'))
        trial = Trial(route, mode, loop, dynamic_map_tf=dynamic_map_tf,
                      ignore_terminal_map_change=terminal_marker, **waypoint_options)
        trials.append(trial)
        return trial

    yield create
    for trial in trials:
        trial.close()


@pytest.mark.parametrize('mode', ['to_pose', 'through_poses'])
def test_two_cycles_same_unpassed_and_loop(trial_factory, mode):
    trial = trial_factory(mode, loop=True)
    trial.start()
    expected = trial.nav.goals[0]
    if mode == 'through_poses':
        assert expected == (4.0, 8.0, 12.0)
        trial.nav.remaining = 2
        trial.wait(lambda: trial.status['index'] == 2, observe=True)
        expected = (8.0, 12.0)
    previous = None
    for cycle in range(2):
        stopped = trial.stop()
        assert stopped['area_session'] == cycle + 1
        assert not previous or stopped['event'] != previous['event']
        trial.absence()
        if previous:
            trial.c(event=previous['event'], window=previous['window'])
            assert trial.status['phase'] == 'held'
        valid = dict(trial.status)
        trial.c()
        trial.wait(lambda: trial.status['phase'] == 'running')
        trial.c(event=valid['event'], window=valid['window'], sequence=valid['sequence'])
        assert trial.nav.goals == [(4.0, 8.0, 12.0) if mode == 'through_poses' else (4.0,)] + [
            expected,
        ] * (cycle + 1)
        previous = stopped
    assert trial.nav.locks == [True, False, True, False]
    expected_route = (expected, (4.0, 8.0, 12.0)) if mode == 'through_poses' else (
        (4.0,), (8.0,), (12.0,), (4.0,),
    )
    # Latest Renya splits the loop when its endpoint is nearby.
    # Verify the next section too, rather than accepting any goal.
    if mode == 'through_poses' and trial.follower.parent_version == 'd70f22d':
        expected_route = (
            expected,
            (4.0,),
            (8.0, 12.0),
            (4.0,),
        )
    for previous_goal, new_goal in zip(expected_route, expected_route[1:]):
        assert trial.nav.goals[-1] == previous_goal
        count = len(trial.nav.goals)
        trial.nav.arrive = True
        trial.wait(lambda: len(trial.nav.goals) > count, observe=True)
        assert trial.nav.goals[-1] == new_goal


def test_waypoint_arrival_races_detection(trial_factory):
    trial = trial_factory(loop=True)
    trial.start()
    trial.obs(True)
    trial.obs(True)
    trial.nav.arrive = True
    trial.wait(lambda: trial.nav.goals[-1] == (8.0,))
    trial.obs(True)
    trial.wait(lambda: trial.status['phase'] == 'held', observe=True)
    assert trial.status['index'] == 2
    trial.absence()
    trial.c()
    trial.wait(lambda: trial.status['phase'] == 'running')
    assert trial.nav.goals == [(4.0,), (8.0,), (8.0,)]


def test_manual_reason_and_replayed_completion(trial_factory):
    trial = trial_factory()
    trial.start()
    trial.stop()
    trial.absence()
    trial.hand(True)
    held = dict(trial.status)
    trial.c()
    assert trial.status['phase'] == 'held' and trial.nav.locked
    trial.hand(False)
    trial.c(window=held['window'])
    assert trial.status['phase'] == 'held' and trial.nav.locked
    trial.absence()
    trial.c()
    trial.wait(lambda: trial.status['phase'] == 'running')


@pytest.mark.parametrize('fault', [
    'cancel_rejected', 'goal_rejected', 'camera_fault', 'other_stop_publisher', 'odom_gap',
    'motion', 'camera_reboot',
])
def test_faults_retain_stop(trial_factory, fault):
    trial = trial_factory()
    trial.start()
    other_stop = None
    if fault == 'cancel_rejected':
        trial.nav.accept_cancel = False
        for _ in range(3):
            trial.obs(True)
    else:
        trial.stop()
        trial.absence()
        if fault == 'goal_rejected':
            trial.nav.accept_goal = False
            trial.c()
        elif fault == 'camera_fault':
            trial.send('fault', reason='camera read failed')
        elif fault == 'other_stop_publisher':
            other_stop = trial.driver.create_publisher(Bool, 'stop', 10)
        elif fault == 'odom_gap':
            trial.nav.odom_enabled = False
        elif fault == 'motion':
            trial.nav.motion = True
        else:
            trial.camera = uuid4().hex
            trial.obs()
    trial.wait(lambda: trial.status['phase'] == 'fault', observe=True, timeout=4.0)
    # A TF/scan timeout or unrelated camera failure cannot pass the injected
    # fault test merely because it happens to produce the same 'fault' phase.
    reason = trial.status['reason']
    expected = {
        'cancel_rejected': ('Nav2 cancellation or standstill unconfirmed',),
        'goal_rejected': ('goal was rejected by Nav2',),
        'camera_fault': ('camera stopped: camera read failed',),
        'other_stop_publisher': ('stop publisher ownership changed',
                                 'stop evidence or ownership lost'),
        'odom_gap': ('odometry observations stopped',
                     'stop/odometry evidence expired before this sample',
                     'stop hold released or observation continuity lost'),
        'motion': ('motion or loss of consecutive stationary odometry',
                   'robot motion was observed'),
        'camera_reboot': ('camera generation changed',),
    }
    assert any(reason.startswith(prefix) for prefix in expected[fault]), (fault, reason)
    if fault == 'cancel_rejected':
        assert trial.nav.cancels == 1
        assert any(r.cancel_attempted and not r.cancel_confirmed
                   for r in trial.follower.goal_records.values())
    trial.c()
    assert trial.nav.locked and trial.nav.locks == [True]
    if other_stop is not None:
        trial.driver.destroy_publisher(other_stop)


def test_stale_odom_does_not_confirm_stop(trial_factory):
    trial = trial_factory()
    trial.start()
    trial.nav.odom_enabled = False
    odom = trial.driver.create_publisher(Odometry, 'odom', 10)
    for _ in range(3):
        trial.obs(True)
    for _ in range(12):
        sample = Odometry()
        sample.header.stamp.sec = trial.driver.get_clock().now().to_msg().sec - 2
        odom.publish(sample)
        trial.obs()
    assert trial.status['phase'] == 'stopping'
    trial.wait(lambda: trial.status['phase'] == 'fault', observe=True)


def test_temporary_vision_outage_invalidates_completion(trial_factory):
    trial = trial_factory()
    trial.start()
    trial.stop()
    trial.absence()
    before = dict(trial.status)
    trial.tick(0.82)
    trial.obs(age=0.85)
    trial.wait(lambda: trial.status['phase'] == 'vision_wait')
    trial.c(window=before['window'])
    assert trial.status['phase'] == 'vision_wait' and trial.nav.locked
    trial.wait(lambda: trial.status['phase'] == 'held', observe=True)
    assert trial.status['absent'] == 0
    assert trial.status['stops_confirmed'] == 1
    assert trial.status['held_since'] == before['held_since']
    trial.absence()
    trial.c(window=before['window'])
    assert trial.status['phase'] == 'held'
    trial.absence()
    trial.c()
    trial.wait(lambda: trial.status['phase'] == 'running')


def test_vision_recovery_expires(trial_factory):
    trial = trial_factory()
    trial.start()
    trial.stop()
    trial.wait(lambda: trial.status['phase'] == 'vision_wait')
    trial.wait(lambda: trial.status['phase'] == 'fault')
    assert 'deadline' in trial.status['reason']
    assert trial.nav.locks == [True]


def test_person_during_resume_cancels_late_accepted_goal(trial_factory):
    trial = trial_factory()
    trial.start()
    trial.stop()
    trial.absence()
    trial.nav.goal_delay = 0.28
    trial.c()
    trial.wait(lambda: trial.status['phase'] == 'resuming',
               timeout=0.20)
    assert trial.follower.phase == 'resuming'
    assert trial.nav.locked
    trial.obs(True)
    trial.wait(lambda: trial.status['phase'] == 'fault')
    trial.wait(lambda: trial.nav.canceled_results == 2)
    assert trial.nav.locks == [True]


def test_shutdown_drains_goal_without_unlocking(trial_factory):
    trial = trial_factory()
    trial.start()
    before = len(trial.nav.goals)
    assert trial.drain()
    assert trial.nav.canceled_results == 1
    trial.wait(lambda: trial.nav.follower_drained)
    trial.tick(STOP_AGE + 0.1)
    assert not trial.nav.watchdog_latched.is_set()
    assert len(trial.nav.goals) == before
    assert trial.nav.locks == [True]


def test_shutdown_keeps_lock_when_owned_goal_has_no_terminal_result(trial_factory):
    trial = trial_factory()
    trial.start()
    trial.nav.accept_cancel = False
    assert not trial.drain()
    assert not trial.drain()
    assert trial.nav.cancels == 1
    assert trial.nav.canceled_results == 0
    assert trial.nav.locks == [True]
    assert not trial.nav.watchdog_latched.is_set()


def test_initial_heartbeat_gap_blocks_admission_without_latching(trial_factory):
    trial = trial_factory()
    trial.wait(lambda: trial.nav.heartbeat_at is not None)
    # Pause the Follower executor before the first Goal. Mock evidence keeps
    # running and must reject a stale heartbeat without latching the trial.
    sleep(STOP_AGE + 0.1)
    assert trial.nav._goal(NavigateToPose.Goal()) == GoalResponse.REJECT
    assert not trial.nav.watchdog_latched.is_set()
    assert not trial.nav.first_goal_admitted
    trial.nav.goals.clear()
    trial.start()
    assert trial.nav.first_goal_admitted


def test_mock_latches_stop_if_follower_goes_silent(trial_factory):
    trial = trial_factory()
    trial.start()
    trial.executor.remove_node(trial.follower)
    trial.wait(trial.nav.watchdog_latched.is_set, timeout=2.0)
    assert trial.nav.locked


@pytest.mark.parametrize('real_yolo', [
    False,
    pytest.param(True, marks=pytest.mark.skipif(
        not all(os.getenv(key) for key in (
            'CARE_FOLLOWER_YOLO', 'CARE_FOLLOWER_PERSON_IMAGE', 'DISPLAY',
        )),
        reason='real YOLO requires a local model, person image and display',
    )),
])
def test_camera_feed_and_evidence_three_cycles(trial_factory, tmp_path, real_yolo):
    trial = trial_factory(loop=True)
    feed = Feed()
    journal = EventJournal(tmp_path)
    frame_type = False
    blank = np.zeros((480, 640, 3), dtype=np.uint8)
    label = 'Isolated patrol test'
    if real_yolo:
        import torch
        torch.set_num_threads(2)
        model = Path(os.environ['CARE_FOLLOWER_YOLO'])
        detector = YoloPersonDetector(str(model), 0.5, 640)
        person = cv2.resize(cv2.imread(os.environ['CARE_FOLLOWER_PERSON_IMAGE']), (640, 480))
        overlay = FollowerDisplay()
        cv2.namedWindow(label, cv2.WINDOW_NORMAL | cv2.WINDOW_GUI_NORMAL)
        cv2.resizeWindow(label, *WINDOW_SIZE)
    else:
        person = np.full_like(blank, 200)

        class Detector:
            def detect(self, frame):
                present = bool(frame[0, 0, 0])
                return DetectionObservation(present, count=int(present))

        detector = Detector()

    class Source:
        def read(self):
            return True, person if frame_type else blank

        def close(self):
            pass

    camera = Camera(trial.namespace, feed, journal)
    trial.executor.add_node(camera)
    trial.camera_nodes.append(camera)
    capture = Thread(target=feed.capture, args=(Source, 30), daemon=True)
    predict = Thread(target=feed.predict, args=(detector,), daemon=True)
    start = monotonic()
    draw_at, seq, captured = start, 0, None
    displayed = matched = 0

    def drive(predicate, seconds=10):
        nonlocal draw_at, seq, captured, displayed, matched
        deadline = monotonic() + seconds
        while not predicate() and monotonic() < deadline:
            trial.tick(0.02)
            camera.step(started=start)
            assert not camera.failure, camera.failure
            if real_yolo and monotonic() >= draw_at:
                now = monotonic()
                draw_at = now + 0.2
                state = SimpleNamespace(value=trial.status.get('phase', 'waiting'))
                seq, captured, image, matching = render(
                    feed, (state, 0, '', ''), now, seq, captured, video_only=True,
                )
                if image is not None:
                    cv2.imshow(label, overlay.draw(image, captured, camera, now))
                    displayed += 1
                    matched += matching
                cv2.waitKey(1)
        assert predicate(), trial.status

    try:
        capture.start()
        predict.start()
        drive(lambda: trial.status.get('phase') == 'running')
        evidence = []
        for i in range(3):
            frame_type = True
            drive(lambda: trial.status['phase'] == 'held')
            event = trial.status['event']
            assert trial.nav.locked
            drive(lambda: camera.status.get('stops_confirmed') == i + 1)
            assert camera.status['resumes_confirmed'] == i
            assert not camera.summary('test')['trial_passed']
            assert camera.complete() == 'person_visible'
            frame_type = False
            drive(lambda: camera.status.get('absent', 0) >= 3 and camera.status.get('area_ack')
                  and journal.evidence_saved(event))
            for _ in range(4):
                camera.complete()
                trial.tick()
                if trial.status['phase'] == 'running':
                    break
            drive(lambda: trial.status['phase'] == 'running' and camera.record is None)
            evidence.append(event)
        assert len(set(evidence)) == 3
        assert trial.nav.locks == [True, False] * 3
        assert trial.nav.goals == [(4.0,)] * 4
        assert camera.summary('test')['trial_passed']
        assert camera.status['stops_confirmed'] == camera.status['resumes_confirmed'] == 3
    finally:
        trial.executor.remove_node(camera)
        feed.stop.set()
        capture.join(2)
        predict.join(2)
        journal.close()
        if real_yolo:
            cv2.destroyAllWindows()
    assert not journal.errors
    assert not capture.is_alive() and not predict.is_alive()
    for event in evidence:
        folder = journal.path / event
        assert (folder / 'stop_raw.jpg').stat().st_size > 0
        assert (folder / 'stop_annotated.jpg').stat().st_size > 0
        event_json = json.loads((folder / 'stop_event.json').read_text())
        assert event_json['final_state'] == 'resume_accepted'
        timing = event_json['timing']
        assert timing['event_id'] == event
        for observation in ('nav2_terminal', 'stationary_confirmed'):
            assert timing['stop_requested'] <= timing[observation] <= timing['resume_requested']
        assert timing['resume_requested'] <= timing['goal_accepted']
    if real_yolo:
        assert displayed > 0 and matched > 0
        print(f'GUI new renders={displayed} matched={matched}')


@pytest.mark.parametrize('missed_result', [False, True])
def test_completion_races_latest_mailbox(trial_factory, tmp_path, missed_result):
    trial = trial_factory()
    feed, journal = Feed(), EventJournal(tmp_path)
    camera = Camera(trial.namespace, feed, journal)
    trial.executor.add_node(camera)
    trial.camera_nodes.append(camera)
    blank = np.zeros((480, 640, 3), np.uint8)
    started = monotonic()

    def sample(present=False, send=True):
        feed.raw.put(blank)
        feed.analyzed.put((feed.raw.get(), DetectionObservation(present, count=int(present)),
                           monotonic(), 0.01))
        if send:
            camera.step(started=started)
            trial.tick(0.05)

    def wait_for_camera(predicate, *, present=False, timeout=8):
        deadline = monotonic() + timeout
        while not predicate() and monotonic() < deadline:
            if camera.generation:
                sample(present=present)
            else:
                trial.tick()
        assert predicate(), camera.status

    try:
        assert camera.complete() == 'status_wait'
        wait_for_camera(lambda: camera.status.get('phase') == 'running')
        for _ in range(3):
            sample(present=True)
        wait_for_camera(lambda: camera.status.get('phase') == 'held', present=True)
        assert camera.status['phase'] == 'held'
        assert camera.status['stops_confirmed'] == 1
        assert camera.complete() == 'person_visible'
        for _ in range(5):
            sample()
        wait_for_camera(lambda: camera.status.get('absent', 0) >= 3
                        and camera.status.get('area_ack'))
        assert camera.feedback.startswith('受付不可')
        assert camera.completion_blocker(feed.analyzed.get(), monotonic()) is None
        if missed_result:
            sample(present=True, send=False)
        sample(send=False)
        assert feed.analyzed.get()[0] > camera.last_seq
        assert camera.complete() == 'sent'
        assert camera.complete() == 'ack_wait'
        trial.wait(lambda: camera.pending is None)
        ack = camera.status['completion_ack']['result']
        if missed_result:
            assert ack == 'window_changed'
            assert camera.feedback.startswith('Follower受付不可')
            assert trial.nav.locks == [True]
            assert camera.status['resumes_confirmed'] == 0
        else:
            assert ack == 'accepted'
            trial.wait(lambda: camera.status['resumes_confirmed'] == 1)
            assert trial.nav.locks == [True, False]
        camera._send('operator_exit')
        trial.wait(lambda: camera.status['operator_ended'])
        assert camera.summary('operator_exit', True)['fault_reason'] is None
    finally:
        trial.executor.remove_node(camera)
        journal.close()


def test_overlay_redraws_status_with_frozen_video():
    pytest.importorskip('PIL')
    now = monotonic()
    frame = np.full((480, 640, 3), 100, np.uint8)
    camera = SimpleNamespace(
        status={'phase': 'held', 'stops_confirmed': 3, 'resumes_confirmed': 2,
                'held_since': now - 30, 'absent': 1, 'waypoint': 7},
        failure='', feed=Feed(), feedback='',
        completion_blocker=lambda latest, now: 'absence',
    )
    overlay = FollowerDisplay()
    before = overlay.draw(frame, None, camera, now)
    camera.status.update(absent=3, resumes_confirmed=3)
    camera.feedback = 'Cキー受付済み'
    after = overlay.draw(frame, None, camera, now + 1)
    assert before.shape == after.shape == (480, 640, 3)
    assert np.array_equal(before[:300], after[:300])
    assert not np.array_equal(before[350:], after[350:])
    assert np.all(frame == 100)


@pytest.mark.skipif(os.getenv('CARE_PATROL_RENYA_V4') != '1', reason='latest-parent trial only')
def test_latest_parent_waits_for_scan_then_faults_on_loss(trial_factory):
    trial = trial_factory()
    trial.nav.scan_enabled = False
    trial.wait(lambda: bool(trial.status))
    end = monotonic() + 3.0
    while monotonic() < end:
        trial.obs()
    assert trial.status['phase'] == 'waiting' and not trial.nav.goals
    trial.nav.scan_enabled = True
    trial.wait(lambda: trial.status['phase'] == 'running' and trial.nav.goals,
               observe=True, timeout=7.0)
    assert trial.status['parent_version'] == 'd70f22d'
    trial.nav.scan_enabled = False
    trial.wait(lambda: trial.status['phase'] == 'fault', observe=True, timeout=3.0)
    trial.wait(lambda: trial.nav.locked, timeout=2.0)
    assert 'TF/scan' in trial.status['reason']
    trial.nav.scan_enabled = True
    for _ in range(10):
        trial.obs()
    assert trial.nav.locked and trial.status['phase'] == 'fault'


@pytest.mark.skipif(os.getenv('CARE_PATROL_RENYA_V4') != '1', reason='latest-parent trial only')
def test_latest_parent_private_endpoints(trial_factory):
    trial = trial_factory()
    trial.start()
    ns = trial.namespace + '/'
    for endpoint, _ in (trial.follower.get_publisher_names_and_types_by_node(
            trial.follower.get_name(), trial.namespace)):
        assert endpoint.startswith(ns) or endpoint in ('/rosout', '/parameter_events'), endpoint
    for endpoint, _ in (trial.follower.get_subscriber_names_and_types_by_node(
            trial.follower.get_name(), trial.namespace)):
        assert endpoint.startswith(ns) or endpoint in ('/rosout', '/parameter_events'), endpoint
    for endpoint, _ in trial.follower.get_client_names_and_types_by_node(
            trial.follower.get_name(), trial.namespace):
        assert endpoint.startswith(ns), endpoint


@pytest.mark.skipif(os.getenv('CARE_PATROL_RENYA_V4') != '1', reason='latest-parent trial only')
def test_latest_parent_tf_loss_latches_stop(trial_factory):
    trial = trial_factory()
    trial.start()
    trial.nav.tf_enabled = False
    trial.wait(lambda: trial.status['phase'] == 'fault', observe=True, timeout=3.0)
    assert 'TF/scan guard not healthy:' in trial.status['reason']
    trial.wait(lambda: trial.nav.locked, timeout=2.0)
    trial.nav.tf_enabled = True
    for _ in range(12):
        trial.obs()
    assert trial.nav.locked and trial.status['phase'] == 'fault'
    assert False not in trial.nav.locks


@pytest.mark.skipif(os.getenv('CARE_PATROL_RENYA_V4') != '1', reason='latest-parent trial only')
def test_latest_parent_dynamic_map_tf_loss_latches_stop(trial_factory):
    trial = trial_factory(dynamic_map_tf=True)
    trial.start()
    key = ('map', trial.nav.prefix + '/odom')
    assert key not in trial.follower.static_tf_edges
    previous = trial.follower.tf_edges[key][0]
    trial.wait(lambda: trial.follower.tf_edges[key][0] > previous, observe=True)
    trial.nav.map_tf_enabled = False
    trial.wait(lambda: trial.status['phase'] == 'fault', observe=True, timeout=3.0)
    reason = trial.status['reason']
    assert reason.startswith('new parent TF/scan guard not healthy:')
    assert f'TF {key} is missing or not updating' in reason
    trial.wait(lambda: trial.nav.locked)
    assert trial.nav.locks == [True]


@pytest.mark.skipif(os.getenv('CARE_PATROL_RENYA_V4') != '1', reason='latest-parent trial only')
def test_latest_parent_blocks_goal_when_dynamic_map_tf_does_not_cover_now(trial_factory):
    trial = trial_factory(dynamic_map_tf=True)
    trial.nav.map_stamp_offset = -0.1
    trial.wait(lambda: bool(trial.status))
    deadline = monotonic() + trial.follower.tf_recovery_stable_sec + 0.25
    while monotonic() < deadline:
        trial.obs()
        assert trial.status['phase'] == 'waiting'
        assert not trial.nav.goals
    assert 'extrapolation into the future' in trial.follower.tf_readiness_reason
    trial.nav.map_stamp_offset = 1.0
    trial.wait(lambda: trial.status['phase'] == 'running' and trial.nav.first_goal_admitted,
               observe=True, timeout=8.0)


def test_single_floor_terminal_marker_loops_without_map_switch(trial_factory):
    trial = trial_factory(loop=True, terminal_marker=True)
    route = Path(trial.follower.get_parameter('waypoint_file').value)
    original = route.read_bytes()
    assert b'change_map: same-floor-end' in original
    assert len(trial.follower.waypoints) == 3
    assert not any(w.change_map for w in trial.follower.waypoints)
    trial.start()
    for next_goal in ((8.0,), (12.0,), (4.0,)):
        trial.nav.arrive = True
        trial.wait(lambda: trial.nav.goals[-1] == next_goal, observe=True)
    assert trial.follower.map_switch is None
    assert trial.status['phase'] == 'running'
    assert route.read_bytes() == original


@pytest.mark.parametrize('mode', ['to_pose', 'through_poses'])
def test_integration_selected_start_and_resume(trial_factory, mode):
    """Operator choices reach the existing parent; no hardware endpoints."""
    prefix = os.environ.get('ROBOTBASE_TF_PREFIX', 'robot')
    threshold = 1.0 if mode == 'to_pose' else 6.0
    trial = trial_factory(mode, loop=True, start_index=2, switch_distance=threshold,
                          base_frame=f'{prefix}/base_footprint')
    assert trial.follower.get_parameter('start_index').value == 2
    key = 'default_threshold' if mode == 'to_pose' else 'section_switch_distance'
    assert trial.follower.get_parameter(key).value == threshold
    assert trial.follower.get_parameter('base_frame').value == f'{prefix}/base_footprint'
    trial.start()
    expected = (8.0,) if mode == 'to_pose' else (8.0, 12.0)
    assert trial.nav.goals[0] == expected
    stopped = trial.stop()
    trial.absence()
    trial.c()
    trial.wait(lambda: trial.status['phase'] == 'running')
    assert trial.nav.goals == [expected, expected]
    assert trial.nav.locks == [True, False]
