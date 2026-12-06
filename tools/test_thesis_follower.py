"""Local integration of the Renya subclass with simulated Nav2 and Odometry."""

import json
import os
from pathlib import Path
from threading import Thread
from time import monotonic
from types import SimpleNamespace
from uuid import uuid4

from care_patrol.person_stop_guard import DetectionObservation, YoloPersonDetector
from care_patrol.thesis_follower import CarePatrolFollower
from care_patrol.thesis_protocol import decode, encode, isolated_args
from care_patrol_follower_camera import Camera
from care_patrol_follower_display import FollowerDisplay, WINDOW_SIZE
from care_patrol_guard_live_trial import EventJournal, Feed, render
from care_patrol_mock_nav2 import MockNav2
import cv2
from nav_msgs.msg import Odometry
import numpy as np
import pytest
import rclpy
from rclpy.executors import MultiThreadedExecutor, SingleThreadedExecutor
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool


class Trial:
    def __init__(self, waypoints, mode, loop):
        self.namespace = '/care_patrol_trial_' + uuid4().hex[:12]
        rclpy.init(args=isolated_args(self.namespace, waypoints, mode, loop))
        self.nav = MockNav2(self.namespace, mode)
        self.nav_executor = MultiThreadedExecutor(num_threads=5)
        self.nav_executor.add_node(self.nav)
        self.nav_thread = Thread(target=self.nav_executor.spin, daemon=True)
        self.nav_thread.start()
        self.follower = CarePatrolFollower(self.namespace)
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

    def receive(self, message):
        self.status = decode(message)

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
        self.wait(lambda: self.status['phase'] == 'running' and self.nav.goals, observe=True)

    def stop(self):
        self.nav.cancel_delay = 0.22
        canceled_before = self.nav.canceled_results
        for _ in range(3):
            self.obs(True)
        self.wait(lambda: self.status['phase'] == 'stopping', timeout=0.5)
        assert self.nav.canceled_results == canceled_before
        self.wait(lambda: self.status['phase'] == 'held', observe=True)
        assert self.nav.locked and self.nav.canceled_results == self.nav.cancels
        return dict(self.status)

    def absence(self):
        self.wait(lambda: self.status['absent'] >= 3, observe=True)

    def c(self, *, event=None, window=None, sequence=None):
        self.send('complete', event=self.status['event'] if event is None else event,
                  window=self.status['window'] if window is None else window,
                  sequence=self.sequence if sequence is None else sequence)
        self.tick()

    def hand(self, active):
        future = self.manual.call_async(SetBool.Request(data=active))
        self.wait(future.done)
        assert future.result().success

    def drain(self):
        self.executor.remove_node(self.follower)
        return self.follower.release_stop()

    def close(self):
        try:
            self.drain()
        finally:
            self.nav.closing.set()
            self.nav_executor.shutdown(timeout_sec=3.0)
            self.nav_thread.join(3)
            self.nav.server.destroy()
            self.nav.destroy_node()
            self.executor.remove_node(self.driver)
            self.driver.destroy_node()
            self.follower.destroy_node()
            self.executor.shutdown()
            rclpy.shutdown()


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

    def create(mode='to_pose', loop=False):
        trial = Trial(route, mode, loop)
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
    assert trial.status['phase'] == 'resuming'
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
    assert len(trial.nav.goals) == before
    assert trial.nav.locks == [True]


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
            drive(lambda: camera.status.get('absent', 0) >= 3 and journal.evidence_saved(event))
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
        camera.destroy_node()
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
    if real_yolo:
        assert displayed > 0 and matched > 0
        print(f'GUI new renders={displayed} matched={matched}')


@pytest.mark.parametrize('missed_result', [False, True])
def test_completion_races_latest_mailbox(trial_factory, tmp_path, missed_result):
    trial = trial_factory()
    feed, journal = Feed(), EventJournal(tmp_path)
    camera = Camera(trial.namespace, feed, journal)
    trial.executor.add_node(camera)
    blank = np.zeros((480, 640, 3), np.uint8)
    started = monotonic()

    def sample(present=False, send=True):
        feed.raw.put(blank)
        feed.analyzed.put((feed.raw.get(), DetectionObservation(present, count=int(present)),
                           monotonic(), 0.01))
        if send:
            camera.step(started=started)
            trial.tick(0.05)

    try:
        assert camera.complete() == 'status_wait'
        trial.wait(lambda: bool(camera.generation))
        for _ in range(4):
            sample()
        trial.wait(lambda: camera.status['phase'] == 'running')
        for _ in range(3):
            sample(present=True)
        while camera.status['phase'] == 'stopping':
            sample(present=True)
            assert monotonic() - started < 4
        assert camera.status['phase'] == 'held'
        assert camera.status['stops_confirmed'] == 1
        assert camera.complete() == 'person_visible'
        for _ in range(5):
            sample()
        assert camera.status['absent'] >= 3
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
        camera.destroy_node()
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
