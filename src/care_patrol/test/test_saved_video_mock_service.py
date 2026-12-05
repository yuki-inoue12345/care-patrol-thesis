import json
import os
from pathlib import Path
import tempfile
from time import monotonic, sleep
import unittest

from care_patrol.audio_interaction import (
    InteractionState,
    SingleInteractionSequence,
)
from care_patrol.person_stop_guard import (
    DetectionObservation,
    PersonStopGuard,
    StopState,
    YoloPersonDetector,
)
import cv2
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.executors import MultiThreadedExecutor, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from std_msgs.msg import Bool
from std_srvs.srv import SetBool


class AlwaysPersonDetector:

    def detect(self, _frame):
        return DetectionObservation(True, max_confidence=0.90, count=1)


class NeverPersonDetector:

    def detect(self, _frame):
        return DetectionObservation(False)


class FailingDetector:

    def detect(self, _frame):
        raise RuntimeError('mock first inference failure')


class ScriptedFrameSource:

    def __init__(self, reads):
        self.reads = list(reads)
        self.close_count = 0

    def read(self):
        if not self.reads:
            return False, None
        return self.reads.pop(0)

    def close(self):
        self.close_count += 1


class ImmediateTestPlayer:

    def __init__(self):
        self.start_count = 0
        self.poll_count = 0

    def start(self):
        self.start_count += 1

    def poll(self):
        self.poll_count += 1
        return True

    def close(self):
        pass


class ImmediateTestRecorder:

    def __init__(self, output_path):
        self.output_path = Path(output_path)
        self.start_count = 0
        self.poll_count = 0
        self.result_metadata = {'duration_sec': 10.0, 'data_bytes': 320000}

    def start(self):
        self.start_count += 1
        return self.output_path

    def poll(self):
        self.poll_count += 1
        return self.output_path

    def close(self):
        pass


class BlockingTestPlayer(ImmediateTestPlayer):

    def __init__(self):
        super().__init__()
        self.close_count = 0

    def poll(self):
        self.poll_count += 1
        return None

    def close(self):
        self.close_count += 1


class BlockingTestRecorder(ImmediateTestRecorder):

    def __init__(self, output_path):
        super().__init__(output_path)
        self.close_count = 0

    def poll(self):
        self.poll_count += 1
        return None

    def close(self):
        self.close_count += 1


class MockPauseService(Node):

    def __init__(
        self, service_name, stop_topic, odometry_topic, *, publish_confirmation=True
    ):
        super().__init__('mock_pause_service')
        self.requests = []
        self.publish_confirmation = publish_confirmation
        self.confirmation_publishes_remaining = 0
        self.odometry_stamp_override = None
        self.stop_publisher = self.create_publisher(Bool, stop_topic, 10)
        self.odometry_publisher = self.create_publisher(
            Odometry, odometry_topic, 10
        )
        self.service = self.create_service(SetBool, service_name, self._handle)
        self.confirmation_timer = self.create_timer(0.05, self._publish_confirmation)

    def _handle(self, request, response):
        self.requests.append(bool(request.data))
        response.success = True
        response.message = 'mock pause accepted'
        if self.publish_confirmation:
            self.confirmation_publishes_remaining = 4
        return response

    def publish_stale_confirmation(self):
        self.stop_publisher.publish(Bool(data=True))
        for _ in range(4):
            odometry = Odometry()
            odometry.header.stamp = self.get_clock().now().to_msg()
            self.odometry_publisher.publish(odometry)

    def publish_stop(self, active):
        self.stop_publisher.publish(Bool(data=active))

    def publish_odometry(self, linear_speed=0.0):
        odometry = Odometry()
        odometry.header.stamp = self.get_clock().now().to_msg()
        odometry.twist.twist.linear.x = linear_speed
        self.odometry_publisher.publish(odometry)

    def _publish_confirmation(self):
        if self.confirmation_publishes_remaining <= 0:
            return
        self.stop_publisher.publish(Bool(data=True))
        odometry = Odometry()
        if self.odometry_stamp_override is not None:
            odometry.header.stamp = self.odometry_stamp_override
        else:
            odometry.header.stamp = self.get_clock().now().to_msg()
        self.odometry_publisher.publish(odometry)
        self.confirmation_publishes_remaining -= 1


class SlowPauseService(Node):
    """Accept one request only after the guard's response deadline."""

    def __init__(self, service_name, delay_sec):
        super().__init__('slow_mock_pause_service')
        self.requests = []
        self.delay_sec = delay_sec
        self.service = self.create_service(SetBool, service_name, self._handle)

    def _handle(self, request, response):
        self.requests.append(bool(request.data))
        sleep(self.delay_sec)
        response.success = True
        response.message = 'late mock response; no physical stop'
        return response


class RejectingPauseService(Node):
    """Return a completed SetBool response with success=false."""

    def __init__(self, service_name):
        super().__init__('rejecting_mock_pause_service')
        self.requests = []
        self.service = self.create_service(SetBool, service_name, self._handle)

    def _handle(self, request, response):
        self.requests.append(bool(request.data))
        response.success = False
        response.message = 'mock rejection; no stop performed'
        return response


def make_saved_video(path):
    writer = cv2.VideoWriter(
        str(path), cv2.VideoWriter_fourcc(*'MJPG'), 10.0, (320, 240)
    )
    if not writer.isOpened():
        raise RuntimeError('test video writer could not be opened')
    for index in range(12):
        frame = np.full((240, 320, 3), 40 + index, dtype=np.uint8)
        writer.write(frame)
    writer.release()


class TestSavedVideoWithMockPauseService(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        if rclpy.ok():
            rclpy.shutdown()

    def _spin_until(self, executor, predicate, timeout=3.0):
        deadline = monotonic() + timeout
        while monotonic() < deadline and not predicate():
            executor.spin_once(timeout_sec=0.02)
        self.assertTrue(predicate())

    def test_ready_requires_frame_inference_and_pause_service_then_returns_false(self):
        with tempfile.TemporaryDirectory() as directory:
            video_path = Path(directory) / 'empty_input.avi'
            make_saved_video(video_path)
            service_name = '/care_patrol_test_ready/set_paused'
            mock = MockPauseService(
                service_name,
                '/care_patrol_test_ready/stop',
                '/care_patrol_test_ready/odom',
                publish_confirmation=False,
            )
            guard = PersonStopGuard(
                detector=NeverPersonDetector(),
                parameter_overrides=[
                    Parameter('input_mode', value='video'),
                    Parameter('video_path', value=str(video_path)),
                    Parameter('processing_rate_hz', value=20.0),
                    Parameter('pause_service', value=service_name),
                ],
            )
            executor = SingleThreadedExecutor()
            executor.add_node(mock)
            executor.add_node(guard)
            try:
                self.assertFalse(guard._ready)
                self._spin_until(executor, lambda: guard._ready)
                self.assertTrue(guard._first_frame_received)
                self.assertTrue(guard._first_inference_succeeded)
                self.assertTrue(guard._pause_client.service_is_ready())

                self._spin_until(
                    executor,
                    lambda: guard.state is StopState.INPUT_ENDED_NO_DETECTION,
                )
                self.assertFalse(guard._ready)
            finally:
                executor.remove_node(guard)
                executor.remove_node(mock)
                guard.destroy_node()
                mock.destroy_node()
                executor.shutdown()

    def test_camera_read_failure_never_becomes_ready(self):
        source = ScriptedFrameSource([(False, None)])
        guard = PersonStopGuard(
            detector=NeverPersonDetector(),
            frame_source=source,
            parameter_overrides=[
                Parameter('processing_rate_hz', value=50.0),
                Parameter(
                    'pause_service', value='/care_patrol_test_camera_failure/set_paused'
                ),
            ],
        )
        executor = SingleThreadedExecutor()
        executor.add_node(guard)
        try:
            self._spin_until(
                executor,
                lambda: guard.state is StopState.INPUT_ENDED_NO_DETECTION,
            )
            self.assertFalse(guard._ready)
            self.assertFalse(guard._first_frame_received)
        finally:
            executor.remove_node(guard)
            guard.destroy_node()
            guard.destroy_node()
            executor.shutdown()

    def test_first_yolo_inference_failure_never_becomes_ready(self):
        source = ScriptedFrameSource([(True, object())])
        service_name = '/care_patrol_test_inference_failure/set_paused'
        mock = RejectingPauseService(service_name)
        guard = PersonStopGuard(
            detector=FailingDetector(),
            frame_source=source,
            parameter_overrides=[
                Parameter('processing_rate_hz', value=50.0),
                Parameter('pause_service', value=service_name),
            ],
        )
        executor = SingleThreadedExecutor()
        executor.add_node(mock)
        executor.add_node(guard)
        try:
            self._spin_until(executor, lambda: guard.state is StopState.FAULT)
            self.assertFalse(guard._ready)
            self.assertTrue(guard._first_frame_received)
            self.assertFalse(guard._first_inference_succeeded)
        finally:
            executor.remove_node(guard)
            executor.remove_node(mock)
            guard.destroy_node()
            mock.destroy_node()
            executor.shutdown()

    def test_stop_hold_loss_during_prompt_aborts_audio(self):
        with tempfile.TemporaryDirectory() as directory:
            video_path = Path(directory) / 'person_input.avi'
            make_saved_video(video_path)
            service_name = '/care_patrol_test_prompt_stop_loss/set_paused'
            stop_topic = '/care_patrol_test_prompt_stop_loss/stop'
            odometry_topic = '/care_patrol_test_prompt_stop_loss/odom'
            mock = MockPauseService(service_name, stop_topic, odometry_topic)
            player = BlockingTestPlayer()
            recorder = ImmediateTestRecorder(Path(directory) / 'reply.wav')
            interaction = SingleInteractionSequence(
                player=player,
                recorder=recorder,
                person_check_mode='confirmed_test',
            )
            guard = PersonStopGuard(
                detector=AlwaysPersonDetector(),
                interaction=interaction,
                parameter_overrides=[
                    Parameter('input_mode', value='video'),
                    Parameter('video_path', value=str(video_path)),
                    Parameter('required_consecutive_frames', value=1),
                    Parameter('processing_rate_hz', value=20.0),
                    Parameter('pause_service', value=service_name),
                    Parameter('stop_confirmation_topic', value=stop_topic),
                    Parameter('odometry_topic', value=odometry_topic),
                    Parameter('stationary_samples', value=2),
                ],
            )
            executor = SingleThreadedExecutor()
            executor.add_node(mock)
            executor.add_node(guard)
            try:
                self._spin_until(
                    executor,
                    lambda: interaction.state is InteractionState.PROMPT_PLAYING,
                )
                mock.publish_stop(False)
                self._spin_until(
                    executor,
                    lambda: guard.state is StopState.SAFETY_VIOLATION,
                )
                self.assertEqual(interaction.state, InteractionState.SAFETY_ABORTED)
                self.assertEqual(player.close_count, 1)
                self.assertEqual(recorder.start_count, 0)
            finally:
                executor.remove_node(guard)
                executor.remove_node(mock)
                guard.destroy_node()
                mock.destroy_node()
                executor.shutdown()

    def test_stop_hold_loss_during_recording_aborts_audio(self):
        with tempfile.TemporaryDirectory() as directory:
            video_path = Path(directory) / 'person_input.avi'
            make_saved_video(video_path)
            service_name = '/care_patrol_test_record_stop_loss/set_paused'
            stop_topic = '/care_patrol_test_record_stop_loss/stop'
            odometry_topic = '/care_patrol_test_record_stop_loss/odom'
            mock = MockPauseService(service_name, stop_topic, odometry_topic)
            player = ImmediateTestPlayer()
            recorder = BlockingTestRecorder(Path(directory) / 'reply.wav')
            interaction = SingleInteractionSequence(
                player=player,
                recorder=recorder,
                person_check_mode='confirmed_test',
            )
            guard = PersonStopGuard(
                detector=AlwaysPersonDetector(),
                interaction=interaction,
                parameter_overrides=[
                    Parameter('input_mode', value='video'),
                    Parameter('video_path', value=str(video_path)),
                    Parameter('required_consecutive_frames', value=1),
                    Parameter('processing_rate_hz', value=20.0),
                    Parameter('pause_service', value=service_name),
                    Parameter('stop_confirmation_topic', value=stop_topic),
                    Parameter('odometry_topic', value=odometry_topic),
                    Parameter('stationary_samples', value=2),
                ],
            )
            executor = SingleThreadedExecutor()
            executor.add_node(mock)
            executor.add_node(guard)
            try:
                self._spin_until(
                    executor,
                    lambda: interaction.state is InteractionState.RECORDING,
                )
                mock.publish_stop(False)
                self._spin_until(
                    executor,
                    lambda: guard.state is StopState.SAFETY_VIOLATION,
                )
                self.assertEqual(interaction.state, InteractionState.SAFETY_ABORTED)
                self.assertEqual(recorder.close_count, 1)
            finally:
                executor.remove_node(guard)
                executor.remove_node(mock)
                guard.destroy_node()
                mock.destroy_node()
                executor.shutdown()

    def test_robot_motion_during_prompt_aborts_audio(self):
        with tempfile.TemporaryDirectory() as directory:
            video_path = Path(directory) / 'person_input.avi'
            make_saved_video(video_path)
            service_name = '/care_patrol_test_prompt_motion/set_paused'
            stop_topic = '/care_patrol_test_prompt_motion/stop'
            odometry_topic = '/care_patrol_test_prompt_motion/odom'
            mock = MockPauseService(service_name, stop_topic, odometry_topic)
            player = BlockingTestPlayer()
            recorder = ImmediateTestRecorder(Path(directory) / 'reply.wav')
            interaction = SingleInteractionSequence(
                player=player,
                recorder=recorder,
                person_check_mode='confirmed_test',
            )
            guard = PersonStopGuard(
                detector=AlwaysPersonDetector(),
                interaction=interaction,
                parameter_overrides=[
                    Parameter('input_mode', value='video'),
                    Parameter('video_path', value=str(video_path)),
                    Parameter('required_consecutive_frames', value=1),
                    Parameter('processing_rate_hz', value=20.0),
                    Parameter('pause_service', value=service_name),
                    Parameter('stop_confirmation_topic', value=stop_topic),
                    Parameter('odometry_topic', value=odometry_topic),
                    Parameter('stationary_samples', value=2),
                ],
            )
            executor = SingleThreadedExecutor()
            executor.add_node(mock)
            executor.add_node(guard)
            try:
                self._spin_until(
                    executor,
                    lambda: interaction.state is InteractionState.PROMPT_PLAYING,
                )
                mock.publish_odometry(linear_speed=0.2)
                self._spin_until(
                    executor,
                    lambda: guard.state is StopState.SAFETY_VIOLATION,
                )
                self.assertEqual(interaction.state, InteractionState.SAFETY_ABORTED)
                self.assertEqual(recorder.start_count, 0)
            finally:
                executor.remove_node(guard)
                executor.remove_node(mock)
                guard.destroy_node()
                mock.destroy_node()
                executor.shutdown()

    def test_odometry_loss_after_confirmation_aborts_audio(self):
        with tempfile.TemporaryDirectory() as directory:
            video_path = Path(directory) / 'person_input.avi'
            make_saved_video(video_path)
            service_name = '/care_patrol_test_odom_loss/set_paused'
            stop_topic = '/care_patrol_test_odom_loss/stop'
            odometry_topic = '/care_patrol_test_odom_loss/odom'
            mock = MockPauseService(service_name, stop_topic, odometry_topic)
            player = BlockingTestPlayer()
            recorder = ImmediateTestRecorder(Path(directory) / 'reply.wav')
            interaction = SingleInteractionSequence(
                player=player,
                recorder=recorder,
                person_check_mode='confirmed_test',
            )
            guard = PersonStopGuard(
                detector=AlwaysPersonDetector(),
                interaction=interaction,
                parameter_overrides=[
                    Parameter('input_mode', value='video'),
                    Parameter('video_path', value=str(video_path)),
                    Parameter('required_consecutive_frames', value=1),
                    Parameter('processing_rate_hz', value=20.0),
                    Parameter('pause_service', value=service_name),
                    Parameter('stop_confirmation_topic', value=stop_topic),
                    Parameter('odometry_topic', value=odometry_topic),
                    Parameter('stationary_samples', value=2),
                    Parameter('stop_observation_timeout_sec', value=0.3),
                    Parameter('max_odometry_age_sec', value=0.2),
                ],
            )
            executor = SingleThreadedExecutor()
            executor.add_node(mock)
            executor.add_node(guard)
            try:
                self._spin_until(
                    executor,
                    lambda: interaction.state is InteractionState.PROMPT_PLAYING,
                )
                mock.confirmation_publishes_remaining = 0
                deadline = monotonic() + 1.0
                while (
                    monotonic() < deadline
                    and guard.state is not StopState.SAFETY_VIOLATION
                ):
                    mock.publish_stop(True)
                    executor.spin_once(timeout_sec=0.05)
                self.assertEqual(guard.state, StopState.SAFETY_VIOLATION)
                self.assertEqual(interaction.state, InteractionState.SAFETY_ABORTED)
            finally:
                executor.remove_node(guard)
                executor.remove_node(mock)
                guard.destroy_node()
                mock.destroy_node()
                executor.shutdown()

    def test_no_person_never_stops_prompts_or_records(self):
        with tempfile.TemporaryDirectory() as directory:
            video_path = Path(directory) / 'empty_input.avi'
            make_saved_video(video_path)
            player = ImmediateTestPlayer()
            recorder = ImmediateTestRecorder(Path(directory) / 'reply.wav')
            interaction = SingleInteractionSequence(
                player=player,
                recorder=recorder,
                person_check_mode='confirmed_test',
            )
            guard = PersonStopGuard(
                detector=NeverPersonDetector(),
                interaction=interaction,
                parameter_overrides=[
                    Parameter('input_mode', value='video'),
                    Parameter('video_path', value=str(video_path)),
                    Parameter('processing_rate_hz', value=50.0),
                    Parameter(
                        'pause_service',
                        value='/care_patrol_test_no_person/set_paused',
                    ),
                ],
            )
            executor = SingleThreadedExecutor()
            executor.add_node(guard)
            try:
                deadline = monotonic() + 3.0
                while (
                    monotonic() < deadline
                    and guard.state is not StopState.INPUT_ENDED_NO_DETECTION
                ):
                    executor.spin_once(timeout_sec=0.05)

                self.assertEqual(
                    guard.state, StopState.INPUT_ENDED_NO_DETECTION
                )
                self.assertFalse(guard._confirmation.request_dispatched)
                self.assertEqual(
                    interaction.state, InteractionState.WAITING_FOR_STOP
                )
                self.assertEqual(player.start_count, 0)
                self.assertEqual(recorder.start_count, 0)
            finally:
                executor.remove_node(guard)
                guard.destroy_node()
                executor.shutdown()

    def test_one_pause_request_then_confirmed_stop(self):
        integration_video = os.environ.get('CARE_PATROL_TEST_VIDEO', '')
        integration_model = os.environ.get('CARE_PATROL_TEST_MODEL', '')
        with tempfile.TemporaryDirectory() as directory:
            if integration_video and integration_model:
                video_path = Path(integration_video)
                detector = YoloPersonDetector(integration_model, 0.35, 640)
                timeout = 30.0
            else:
                video_path = Path(directory) / 'person_input.avi'
                make_saved_video(video_path)
                detector = AlwaysPersonDetector()
                timeout = 10.0

            preview_path = Path(directory) / 'preview'
            service_name = '/care_patrol_test/set_paused'
            stop_topic = '/care_patrol_test/stop'
            odometry_topic = '/care_patrol_test/odom'
            mock = MockPauseService(service_name, stop_topic, odometry_topic)
            guard = PersonStopGuard(
                detector=detector,
                parameter_overrides=[
                    Parameter('input_mode', value='video'),
                    Parameter('preview_directory', value=str(preview_path)),
                    Parameter('video_path', value=str(video_path)),
                    Parameter('required_consecutive_frames', value=3),
                    Parameter('processing_rate_hz', value=20.0),
                    Parameter('pause_service', value=service_name),
                    Parameter('stop_confirmation_topic', value=stop_topic),
                    Parameter('odometry_topic', value=odometry_topic),
                    Parameter('service_wait_timeout_sec', value=3.0),
                    Parameter('service_response_timeout_sec', value=3.0),
                    Parameter('stop_confirmation_timeout_sec', value=3.0),
                    Parameter('stationary_samples', value=3),
                ],
            )
            executor = SingleThreadedExecutor()
            executor.add_node(mock)
            executor.add_node(guard)
            try:
                deadline = monotonic() + timeout
                while monotonic() < deadline and guard.state is not StopState.STOP_CONFIRMED:
                    executor.spin_once(timeout_sec=0.05)

                self.assertEqual(guard.state, StopState.STOP_CONFIRMED)
                self.assertEqual(mock.requests, [True])
                self.assertEqual(
                    guard.interaction_state,
                    InteractionState.PERSON_CHECK_REQUIRED,
                )

                duplicate_check_deadline = monotonic() + 0.5
                while monotonic() < duplicate_check_deadline:
                    executor.spin_once(timeout_sec=0.05)
                self.assertEqual(mock.requests, [True])
                self.assertEqual(
                    guard.interaction_state,
                    InteractionState.PERSON_CHECK_REQUIRED,
                )
                self.assertEqual(guard.state, StopState.STOP_CONFIRMED)
            finally:
                executor.remove_node(guard)
                executor.remove_node(mock)
                guard.destroy_node()
                mock.destroy_node()
                executor.shutdown()
            event = json.loads((preview_path / 'stop_event.json').read_text())
            self.assertTrue(event['triggered'])
            self.assertEqual(event['consecutive'], 3)
            self.assertTrue((preview_path / 'stop_raw.jpg').is_file())
            self.assertTrue((preview_path / 'stop_annotated.jpg').is_file())
            if integration_video and integration_model:
                self.assertTrue(event['boxes'])

    def test_prompt_and_recording_start_only_after_stop_confirmation(self):
        with tempfile.TemporaryDirectory() as directory:
            video_path = Path(directory) / 'person_input.avi'
            make_saved_video(video_path)
            service_name = '/care_patrol_test_sequence/set_paused'
            stop_topic = '/care_patrol_test_sequence/stop'
            odometry_topic = '/care_patrol_test_sequence/odom'
            mock = MockPauseService(
                service_name,
                stop_topic,
                odometry_topic,
                publish_confirmation=False,
            )
            player = ImmediateTestPlayer()
            recorder = ImmediateTestRecorder(Path(directory) / 'reply.wav')
            interaction = SingleInteractionSequence(
                player=player,
                recorder=recorder,
                person_check_mode='confirmed_test',
            )
            guard = PersonStopGuard(
                detector=AlwaysPersonDetector(),
                interaction=interaction,
                parameter_overrides=[
                    Parameter('input_mode', value='video'),
                    Parameter('video_path', value=str(video_path)),
                    Parameter('required_consecutive_frames', value=1),
                    Parameter('processing_rate_hz', value=20.0),
                    Parameter('pause_service', value=service_name),
                    Parameter('stop_confirmation_topic', value=stop_topic),
                    Parameter('odometry_topic', value=odometry_topic),
                    Parameter('stationary_samples', value=3),
                ],
            )
            executor = SingleThreadedExecutor()
            executor.add_node(mock)
            executor.add_node(guard)
            try:
                deadline = monotonic() + 3.0
                while (
                    monotonic() < deadline
                    and guard.state is not StopState.REQUEST_ACCEPTED_UNCONFIRMED
                ):
                    executor.spin_once(timeout_sec=0.05)
                self.assertEqual(
                    guard.state, StopState.REQUEST_ACCEPTED_UNCONFIRMED
                )
                self.assertEqual(player.start_count, 0)
                self.assertEqual(recorder.start_count, 0)

                mock.confirmation_publishes_remaining = 4
                deadline = monotonic() + 3.0
                while (
                    monotonic() < deadline
                    and interaction.state is not InteractionState.COMPLETED
                ):
                    executor.spin_once(timeout_sec=0.05)

                self.assertEqual(guard.state, StopState.STOP_CONFIRMED)
                self.assertEqual(interaction.state, InteractionState.COMPLETED)
                self.assertEqual(mock.requests, [True])
                self.assertEqual(player.start_count, 1)
                self.assertEqual(recorder.start_count, 1)
                self.assertEqual(guard.recording_path, recorder.output_path)

                duplicate_check_deadline = monotonic() + 0.3
                while monotonic() < duplicate_check_deadline:
                    executor.spin_once(timeout_sec=0.05)
                self.assertEqual(player.start_count, 1)
                self.assertEqual(recorder.start_count, 1)
                self.assertEqual(mock.requests, [True])
            finally:
                executor.remove_node(guard)
                executor.remove_node(mock)
                guard.destroy_node()
                mock.destroy_node()
                executor.shutdown()

    def test_service_acceptance_stays_unconfirmed_without_observations(self):
        with tempfile.TemporaryDirectory() as directory:
            video_path = Path(directory) / 'person_input.avi'
            make_saved_video(video_path)
            service_name = '/care_patrol_test_unconfirmed/set_paused'
            stop_topic = '/care_patrol_test_unconfirmed/stop'
            odometry_topic = '/care_patrol_test_unconfirmed/odom'
            mock = MockPauseService(
                service_name,
                stop_topic,
                odometry_topic,
                publish_confirmation=False,
            )
            guard = PersonStopGuard(
                detector=AlwaysPersonDetector(),
                parameter_overrides=[
                    Parameter('input_mode', value='video'),
                    Parameter('video_path', value=str(video_path)),
                    Parameter('required_consecutive_frames', value=2),
                    Parameter('processing_rate_hz', value=20.0),
                    Parameter('pause_service', value=service_name),
                    Parameter('stop_confirmation_topic', value=stop_topic),
                    Parameter('odometry_topic', value=odometry_topic),
                    Parameter('stop_confirmation_timeout_sec', value=0.2),
                ],
            )
            executor = SingleThreadedExecutor()
            executor.add_node(mock)
            executor.add_node(guard)
            try:
                # These messages precede the successful service response and
                # must not be reused as evidence for the new stop request.
                mock.publish_stale_confirmation()
                deadline = monotonic() + 3.0
                while (
                    monotonic() < deadline
                    and guard.state is not StopState.REQUEST_ACCEPTED_UNCONFIRMED
                ):
                    executor.spin_once(timeout_sec=0.05)
                self.assertEqual(
                    guard.state, StopState.REQUEST_ACCEPTED_UNCONFIRMED
                )

                timeout_deadline = monotonic() + 0.5
                while monotonic() < timeout_deadline:
                    executor.spin_once(timeout_sec=0.05)
                self.assertEqual(
                    guard.state, StopState.REQUEST_ACCEPTED_UNCONFIRMED
                )
                self.assertEqual(mock.requests, [True])
                self.assertEqual(
                    guard.interaction_state,
                    InteractionState.WAITING_FOR_STOP,
                )
            finally:
                executor.remove_node(guard)
                executor.remove_node(mock)
                guard.destroy_node()
                mock.destroy_node()
                executor.shutdown()

    def test_old_timestamped_odometry_is_not_stop_evidence(self):
        with tempfile.TemporaryDirectory() as directory:
            video_path = Path(directory) / 'person_input.avi'
            make_saved_video(video_path)
            service_name = '/care_patrol_test_stale_odom/set_paused'
            stop_topic = '/care_patrol_test_stale_odom/stop'
            odometry_topic = '/care_patrol_test_stale_odom/odom'
            mock = MockPauseService(
                service_name,
                stop_topic,
                odometry_topic,
                publish_confirmation=False,
            )
            guard = PersonStopGuard(
                detector=AlwaysPersonDetector(),
                parameter_overrides=[
                    Parameter('input_mode', value='video'),
                    Parameter('video_path', value=str(video_path)),
                    Parameter('required_consecutive_frames', value=1),
                    Parameter('processing_rate_hz', value=20.0),
                    Parameter('pause_service', value=service_name),
                    Parameter('stop_confirmation_topic', value=stop_topic),
                    Parameter('odometry_topic', value=odometry_topic),
                    Parameter('stationary_samples', value=3),
                    Parameter('max_odometry_age_sec', value=0.5),
                ],
            )
            executor = SingleThreadedExecutor()
            executor.add_node(mock)
            executor.add_node(guard)
            try:
                deadline = monotonic() + 3.0
                while (
                    monotonic() < deadline
                    and guard.state is not StopState.REQUEST_ACCEPTED_UNCONFIRMED
                ):
                    executor.spin_once(timeout_sec=0.05)
                self.assertEqual(
                    guard.state, StopState.REQUEST_ACCEPTED_UNCONFIRMED
                )

                old_stamp = Odometry().header.stamp
                old_stamp.sec = 1
                mock.odometry_stamp_override = old_stamp
                mock.confirmation_publishes_remaining = 4
                deadline = monotonic() + 0.5
                while monotonic() < deadline:
                    executor.spin_once(timeout_sec=0.05)

                self.assertTrue(guard._confirmation.stop_hold_observed)
                self.assertEqual(guard._confirmation.stationary_count, 0)
                self.assertEqual(
                    guard.state, StopState.REQUEST_ACCEPTED_UNCONFIRMED
                )
                self.assertEqual(
                    guard.interaction_state,
                    InteractionState.WAITING_FOR_STOP,
                )
            finally:
                executor.remove_node(guard)
                executor.remove_node(mock)
                guard.destroy_node()
                mock.destroy_node()
                executor.shutdown()

    def test_zero_odometry_stamp_requires_explicit_mock_compatibility(self):
        rejected = PersonStopGuard(
            detector=NeverPersonDetector(),
            frame_source=ScriptedFrameSource([(True, object())]),
            parameter_overrides=[
                Parameter(
                    'pause_service', value='/care_patrol_test_zero_stamp/rejected'
                ),
            ],
        )
        accepted = PersonStopGuard(
            detector=NeverPersonDetector(),
            frame_source=ScriptedFrameSource([(True, object())]),
            parameter_overrides=[
                Parameter(
                    'pause_service', value='/care_patrol_test_zero_stamp/accepted'
                ),
                Parameter('allow_zero_odometry_stamp', value=True),
            ],
        )
        try:
            for guard in (rejected, accepted):
                guard._confirmation.mark_request_dispatched()
                guard._confirmation.mark_service_accepted()
                guard._confirmation.observe_stop_hold(True)
                for _ in range(3):
                    guard._on_odometry(Odometry())

            self.assertEqual(rejected._confirmation.stationary_count, 0)
            self.assertEqual(accepted._confirmation.stationary_count, 3)
        finally:
            rejected.destroy_node()
            accepted.destroy_node()

    def test_missing_service_is_not_reported_as_success(self):
        with tempfile.TemporaryDirectory() as directory:
            video_path = Path(directory) / 'person_input.avi'
            make_saved_video(video_path)
            guard = PersonStopGuard(
                detector=AlwaysPersonDetector(),
                parameter_overrides=[
                    Parameter('input_mode', value='video'),
                    Parameter('video_path', value=str(video_path)),
                    Parameter('required_consecutive_frames', value=1),
                    Parameter('processing_rate_hz', value=20.0),
                    Parameter(
                        'pause_service',
                        value='/care_patrol_test_missing/set_paused',
                    ),
                    Parameter('service_wait_timeout_sec', value=0.2),
                ],
            )
            executor = SingleThreadedExecutor()
            executor.add_node(guard)
            try:
                deadline = monotonic() + 1.0
                while (
                    monotonic() < deadline
                    and guard.state is not StopState.SERVICE_UNAVAILABLE
                ):
                    executor.spin_once(timeout_sec=0.05)
                self.assertEqual(guard.state, StopState.SERVICE_UNAVAILABLE)
                self.assertFalse(guard._ready)
                self.assertFalse(guard._confirmation.request_dispatched)
                self.assertFalse(guard._confirmation.service_accepted)
                self.assertEqual(
                    guard.interaction_state,
                    InteractionState.WAITING_FOR_STOP,
                )
            finally:
                executor.remove_node(guard)
                guard.destroy_node()
                executor.shutdown()

    def test_explicit_service_rejection_is_not_retried_or_confirmed(self):
        with tempfile.TemporaryDirectory() as directory:
            video_path = Path(directory) / 'person_input.avi'
            make_saved_video(video_path)
            service_name = '/care_patrol_test_rejected/set_paused'
            mock = RejectingPauseService(service_name)
            guard = PersonStopGuard(
                detector=AlwaysPersonDetector(),
                parameter_overrides=[
                    Parameter('input_mode', value='video'),
                    Parameter('video_path', value=str(video_path)),
                    Parameter('required_consecutive_frames', value=1),
                    Parameter('processing_rate_hz', value=20.0),
                    Parameter('pause_service', value=service_name),
                    Parameter('service_wait_timeout_sec', value=0.5),
                    Parameter('service_response_timeout_sec', value=0.5),
                ],
            )
            executor = SingleThreadedExecutor()
            executor.add_node(mock)
            executor.add_node(guard)
            try:
                deadline = monotonic() + 2.0
                while (
                    monotonic() < deadline
                    and guard.state is not StopState.REQUEST_REJECTED
                ):
                    executor.spin_once(timeout_sec=0.05)
                self.assertEqual(guard.state, StopState.REQUEST_REJECTED)
                self.assertFalse(guard._ready)
                self.assertEqual(mock.requests, [True])
                self.assertFalse(guard._confirmation.service_accepted)
                self.assertEqual(
                    guard.interaction_state,
                    InteractionState.WAITING_FOR_STOP,
                )

                duplicate_check_deadline = monotonic() + 0.3
                while monotonic() < duplicate_check_deadline:
                    executor.spin_once(timeout_sec=0.05)
                self.assertEqual(mock.requests, [True])
                self.assertNotEqual(guard.state, StopState.STOP_CONFIRMED)
            finally:
                executor.remove_node(guard)
                executor.remove_node(mock)
                guard.destroy_node()
                mock.destroy_node()
                executor.shutdown()

    def test_late_service_response_is_not_retried_or_reported_as_success(self):
        with tempfile.TemporaryDirectory() as directory:
            video_path = Path(directory) / 'person_input.avi'
            make_saved_video(video_path)
            service_name = '/care_patrol_test_slow/set_paused'
            mock = SlowPauseService(service_name, delay_sec=0.5)
            guard = PersonStopGuard(
                detector=AlwaysPersonDetector(),
                parameter_overrides=[
                    Parameter('input_mode', value='video'),
                    Parameter('video_path', value=str(video_path)),
                    Parameter('required_consecutive_frames', value=1),
                    Parameter('processing_rate_hz', value=20.0),
                    Parameter('pause_service', value=service_name),
                    Parameter('service_wait_timeout_sec', value=0.5),
                    Parameter('service_response_timeout_sec', value=0.15),
                ],
            )
            executor = MultiThreadedExecutor(num_threads=3)
            executor.add_node(mock)
            executor.add_node(guard)
            try:
                deadline = monotonic() + 1.0
                while monotonic() < deadline:
                    executor.spin_once(timeout_sec=0.05)
                self.assertEqual(
                    guard.state, StopState.REQUEST_OUTCOME_UNKNOWN
                )
                self.assertEqual(mock.requests, [True])
                self.assertTrue(guard._confirmation.request_dispatched)
                self.assertFalse(guard._confirmation.service_accepted)
                self.assertEqual(
                    guard.interaction_state,
                    InteractionState.WAITING_FOR_STOP,
                )
            finally:
                executor.remove_node(guard)
                executor.remove_node(mock)
                guard.destroy_node()
                mock.destroy_node()
                executor.shutdown()


if __name__ == '__main__':
    unittest.main()
