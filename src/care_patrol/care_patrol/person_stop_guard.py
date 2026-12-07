"""Detect people with YOLO and request the existing waypoint follower to pause.

The node deliberately owns neither Nav2 nor motor-stop logic.  It sends one
``SetBool(data=True)`` request and then observes the existing stop-hold signal
and odometry.  It never sends a resume request.
"""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
import fcntl
import hashlib
import math
import os
from pathlib import Path
from threading import Event, RLock
from time import monotonic
from typing import Any, Optional, Sequence

from care_patrol.audio_interaction import (
    ArecordWavRecorder,
    CvlcAudioPlayer,
    InteractionState,
    SingleInteractionSequence,
)
from care_patrol.person_preview import (
    make_box,
    PersonBox,
    PreviewWriter,
)
import cv2
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import (
    DurabilityPolicy,
    qos_profile_sensor_data,
    QoSProfile,
    ReliabilityPolicy,
)
from std_msgs.msg import Bool
from std_srvs.srv import SetBool


class StopState(str, Enum):
    """Externally meaningful states of a latched stop request."""

    MONITORING = 'monitoring'
    WAITING_FOR_SERVICE = 'waiting_for_service'
    REQUEST_SENT = 'request_sent'
    REQUEST_ACCEPTED_UNCONFIRMED = 'request_accepted_unconfirmed'
    STOP_CONFIRMED = 'stop_confirmed'
    SERVICE_UNAVAILABLE = 'service_unavailable'
    REQUEST_REJECTED = 'request_rejected'
    REQUEST_OUTCOME_UNKNOWN = 'request_outcome_unknown'
    INPUT_ENDED_NO_DETECTION = 'input_ended_no_detection'
    SAFETY_VIOLATION = 'safety_violation'
    FAULT = 'fault'


@dataclass(frozen=True)
class DetectionObservation:
    """Person detections from one frame."""

    detected: bool
    max_confidence: float = 0.0
    count: int = 0
    boxes: tuple[PersonBox, ...] = ()


@dataclass(frozen=True)
class GuardReadinessSnapshot:
    """Direct, current readiness used by the in-process thesis launcher."""

    generation: int
    ready: bool
    state: StopState


class ConsecutivePersonGate:
    """Latch after a configurable number of consecutive positive frames."""

    def __init__(self, required_frames: int) -> None:
        if required_frames < 1:
            raise ValueError('required_frames must be at least 1')
        self.required_frames = int(required_frames)
        self.consecutive_frames = 0
        self.latched = False

    def observe(self, detected: bool) -> bool:
        if self.latched:
            return False
        self.consecutive_frames = self.consecutive_frames + 1 if detected else 0
        if self.consecutive_frames >= self.required_frames:
            self.latched = True
            return True
        return False


class StopConfirmationTracker:
    """Keep service acceptance separate from evidence that the robot stopped."""

    def __init__(
        self,
        *,
        require_odometry: bool,
        stationary_samples: int,
        linear_threshold: float,
        angular_threshold: float,
        stop_observation_timeout_sec: float,
        odometry_observation_timeout_sec: float,
        clock: Any = monotonic,
    ) -> None:
        if stationary_samples < 1:
            raise ValueError('stationary_samples must be at least 1')
        if linear_threshold < 0.0 or angular_threshold < 0.0:
            raise ValueError('stationary thresholds must be non-negative')
        if stop_observation_timeout_sec <= 0.0:
            raise ValueError('stop observation timeout must be positive')
        if odometry_observation_timeout_sec <= 0.0:
            raise ValueError('odometry observation timeout must be positive')
        self.require_odometry = bool(require_odometry)
        self.stationary_samples = int(stationary_samples)
        self.linear_threshold = float(linear_threshold)
        self.angular_threshold = float(angular_threshold)
        self.stop_observation_timeout_sec = float(stop_observation_timeout_sec)
        self.odometry_observation_timeout_sec = float(
            odometry_observation_timeout_sec
        )
        self._clock = clock
        self.request_dispatched = False
        self.service_accepted = False
        self.stop_hold_observed = False
        self.stationary_count = 0
        self.last_stop_observed_at: Optional[float] = None
        self.last_odometry_observed_at: Optional[float] = None
        self.last_odometry_stationary = False
        self.last_odometry_source_stamp_ns: Optional[int] = None
        self._stop_history: list[float] = []

    def _reset_observations(self) -> None:
        self.stop_hold_observed = False
        self.stationary_count = 0
        self.last_stop_observed_at = None
        self.last_odometry_observed_at = None
        self.last_odometry_stationary = False
        self.last_odometry_source_stamp_ns = None
        self._stop_history.clear()

    def mark_request_dispatched(self) -> None:
        self.request_dispatched = True
        self.service_accepted = False
        self._reset_observations()

    def mark_service_accepted(self) -> None:
        # Evidence received before the successful response is not evidence of
        # this request.  Reset defensively even though the ROS subscriptions
        # are also created only after acceptance.
        self.service_accepted = True
        self._reset_observations()

    def observe_stop_hold(
        self, active: bool, *, observed_at: Optional[float] = None
    ) -> None:
        if not self.service_accepted:
            return
        now = self._clock() if observed_at is None else float(observed_at)
        previous_is_fresh = (
            self.last_stop_observed_at is not None
            and now - self.last_stop_observed_at
            <= self.stop_observation_timeout_sec
        )
        if not active or not self.stop_hold_observed or not previous_is_fresh:
            self.stationary_count = 0
            self.last_odometry_observed_at = None
            self.last_odometry_stationary = False
            self._stop_history.clear()
        if active:
            self._stop_history.append(now)
            self._stop_history = self._stop_history[-128:]
        self.stop_hold_observed = bool(active)
        self.last_stop_observed_at = now

    def observe_odometry(
        self,
        linear_speed: float,
        angular_speed: float,
        *,
        observed_at: Optional[float] = None,
        source_timestamp_ns: Optional[int] = None,
        stop_checked_at: Optional[float] = None,
    ) -> bool:
        if not self.service_accepted:
            return False
        now = self._clock() if observed_at is None else float(observed_at)
        source_stamp = (
            None if source_timestamp_ns is None else int(source_timestamp_ns)
        )
        if source_stamp is not None:
            if source_stamp <= 0:
                raise ValueError('source_timestamp_ns must be positive when supplied')
            if (
                self.last_odometry_source_stamp_ns is not None
                and source_stamp <= self.last_odometry_source_stamp_ns
            ):
                return False
        receipt_gap = (
            None
            if self.last_odometry_observed_at is None
            else now - self.last_odometry_observed_at
        )
        source_gap = (
            None
            if source_stamp is None or self.last_odometry_source_stamp_ns is None
            else (
                source_stamp - self.last_odometry_source_stamp_ns
            ) / 1_000_000_000.0
        )
        if (
            receipt_gap is not None
            and (
                receipt_gap < 0.0
                or receipt_gap > self.odometry_observation_timeout_sec
            )
        ) or (
            source_gap is not None
            and source_gap > self.odometry_observation_timeout_sec
        ):
            self.stationary_count = 0
        stationary = (
            abs(float(linear_speed)) <= self.linear_threshold
            and abs(float(angular_speed)) <= self.angular_threshold
        )
        self.last_odometry_observed_at = now
        self.last_odometry_stationary = stationary
        if source_stamp is not None:
            self.last_odometry_source_stamp_ns = source_stamp
        stop_fresh = self._stop_is_fresh(now)
        if stop_checked_at is not None:
            # Independent DDS streams may arrive out of source-time order.
            # Require both a preceding true stop sample in this hold
            # epoch and a still-fresh stop observation at receipt.
            stop_fresh = (
                0.0 <= stop_checked_at - now <= self.odometry_observation_timeout_sec
                and self._stop_is_fresh(stop_checked_at)
                and any(0.0 <= now - t <= self.stop_observation_timeout_sec
                        for t in self._stop_history)
            )
        self.stationary_count = (
            self.stationary_count + 1
            if stationary and stop_fresh
            else 0
        )
        return True

    def _stop_is_fresh(self, now: float) -> bool:
        return (
            self.stop_hold_observed
            and self.last_stop_observed_at is not None
            and 0.0 <= now - self.last_stop_observed_at
            <= self.stop_observation_timeout_sec
        )

    def _odometry_is_fresh(self, now: float) -> bool:
        return (
            self.last_odometry_observed_at is not None
            and 0.0 <= now - self.last_odometry_observed_at
            <= self.odometry_observation_timeout_sec
        )

    def safety_issue(self, *, now: Optional[float] = None) -> Optional[str]:
        checked_at = self._clock() if now is None else float(now)
        if not self.stop_hold_observed:
            return 'stop hold was released'
        if not self._stop_is_fresh(checked_at):
            return 'stop hold observations stopped'
        if not self.require_odometry:
            return None
        if not self._odometry_is_fresh(checked_at):
            return 'odometry observations stopped'
        if not self.last_odometry_stationary:
            return 'robot motion was observed'
        return None

    @property
    def confirmed(self) -> bool:
        now = self._clock()
        odometry_ok = (
            not self.require_odometry
            or (
                self.stationary_count >= self.stationary_samples
                and self._odometry_is_fresh(now)
                and self.last_odometry_stationary
            )
        )
        return self.service_accepted and self._stop_is_fresh(now) and odometry_ok


class YoloPersonDetector:
    """Minimal Camera V7-derived YOLO person-class detector."""

    def __init__(self, model_path: str, confidence: float, image_size: int) -> None:
        try:
            from ultralytics import YOLO
        except ImportError as exc:
            raise RuntimeError(
                'ultralytics is required for YOLO inference; install requirements.txt '
                'in the Python environment used to run this node'
            ) from exc
        self._model = YOLO(model_path)
        self._confidence = float(confidence)
        self._image_size = int(image_size)

    def detect(self, frame: Any) -> DetectionObservation:
        results = self._model.predict(
            frame,
            classes=[0],
            conf=self._confidence,
            imgsz=self._image_size,
            verbose=False,
        )
        if not results or results[0].boxes is None or len(results[0].boxes) == 0:
            return DetectionObservation(False)
        boxes = results[0].boxes
        confidences = [float(value) for value in boxes.conf.detach().cpu().tolist()]
        classes = boxes.cls.detach().cpu().tolist()
        person_indices = [
            i for i, (class_id, confidence) in enumerate(zip(classes, confidences))
            if int(class_id) == 0 and confidence >= self._confidence
        ]
        if not person_indices:
            return DetectionObservation(False)
        # Geometry is optional evidence; absence must not suppress detection.
        person_boxes = []
        try:
            height, width = frame.shape[:2]
            coords = boxes.xyxy.detach().cpu().tolist()
            for i in person_indices:
                box = make_box(coords[i], confidences[i], width, height)
                if box is not None:
                    person_boxes.append(box)
        except (AttributeError, TypeError, ValueError, IndexError, RuntimeError):
            person_boxes = []
        return DetectionObservation(
            True,
            max_confidence=max(confidences[i] for i in person_indices),
            count=len(person_indices),
            boxes=tuple(person_boxes),
        )


class CameraOwnershipError(RuntimeError):
    """Raised before opening a camera when exclusive ownership is not safe."""


class AdvisoryCameraLock:
    """Keep one cooperating process as the direct owner of a camera device."""

    def __init__(self, source: str, lock_path: str = '') -> None:
        digest = hashlib.sha256(source.encode('utf-8')).hexdigest()[:12]
        self.path = Path(lock_path or f'/tmp/care_patrol_camera_{digest}.lock')
        self.source = source
        self._handle: Optional[Any] = None

    def acquire(self) -> None:
        self._handle = self.path.open('a+', encoding='utf-8')
        try:
            fcntl.flock(self._handle.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            self._handle.close()
            self._handle = None
            raise CameraOwnershipError(
                f'camera ownership lock is already held: {self.path}'
            ) from exc
        self._handle.seek(0)
        self._handle.truncate()
        self._handle.write(f'pid={os.getpid()} source={self.source}\n')
        self._handle.flush()

    def release(self) -> None:
        if self._handle is None:
            return
        try:
            fcntl.flock(self._handle.fileno(), fcntl.LOCK_UN)
        finally:
            self._handle.close()
            self._handle = None


def camera_v7_processes() -> Sequence[str]:
    """Best-effort detection of Camera V7 processes that may own the C920."""
    matches = []
    own_pid = os.getpid()
    patterns = (
        'daikoudai_v7.py',
        'person_search_vlm_milestone2_v7.py',
        'camera_all_in_one.py',
    )
    for entry in Path('/proc').iterdir():
        if not entry.name.isdigit() or int(entry.name) == own_pid:
            continue
        try:
            command = (entry / 'cmdline').read_bytes().replace(b'\0', b' ').decode(
                'utf-8', errors='replace'
            )
        except (OSError, PermissionError):
            continue
        if any(pattern in command for pattern in patterns):
            matches.append(command.strip())
    return matches


class OpenCvFrameSource:
    """One OpenCV capture owner for either a saved video or direct camera."""

    def __init__(
        self,
        *,
        input_mode: str,
        video_path: str,
        camera_device: str,
        allow_direct_camera: bool,
        refuse_if_camera_v7_running: bool,
        camera_lock_path: str,
        camera_width: int,
        camera_height: int,
        camera_fps: float = 0.0,
    ) -> None:
        self.input_mode = input_mode
        self.camera_device = camera_device
        self._lock: Optional[AdvisoryCameraLock] = None
        self._capture: Optional[cv2.VideoCapture] = None

        if input_mode == 'video':
            if not video_path:
                raise ValueError('video_path is required when input_mode=video')
            path = Path(video_path).expanduser()
            if not path.is_file():
                raise FileNotFoundError(f'video input does not exist: {path}')
            source: Any = str(path)
            api = cv2.CAP_ANY
        elif input_mode == 'camera':
            if not allow_direct_camera:
                raise CameraOwnershipError(
                    'direct camera open is disabled; set allow_direct_camera=true only '
                    'after confirming Camera V7 is stopped'
                )
            running = camera_v7_processes() if refuse_if_camera_v7_running else []
            if running:
                raise CameraOwnershipError(
                    'Camera V7 process detected; refusing a second C920 open: '
                    + running[0]
                )
            if not camera_device:
                raise ValueError('camera_device is required when input_mode=camera')
            self._lock = AdvisoryCameraLock(camera_device, camera_lock_path)
            self._lock.acquire()
            source = int(camera_device) if camera_device.isdigit() else camera_device
            api = cv2.CAP_V4L2
        else:
            raise ValueError('input_mode must be "video" or "camera"')

        self._capture = cv2.VideoCapture(source, api)
        if input_mode == 'camera':
            if camera_width > 0:
                self._capture.set(cv2.CAP_PROP_FRAME_WIDTH, camera_width)
            if camera_height > 0:
                self._capture.set(cv2.CAP_PROP_FRAME_HEIGHT, camera_height)
            if camera_fps > 0.0:
                self._capture.set(cv2.CAP_PROP_FPS, camera_fps)
        if not self._capture.isOpened():
            self.close()
            raise RuntimeError(f'failed to open {input_mode} input: {source}')

    def read(self) -> tuple[bool, Any]:
        if self._capture is None:
            return False, None
        return self._capture.read()

    def close(self) -> None:
        if self._capture is not None:
            self._capture.release()
            self._capture = None
        if self._lock is not None:
            self._lock.release()
            self._lock = None


class PersonStopGuard(Node):
    """ROS 2 node that latches one person-triggered pause request."""

    def __init__(
        self,
        *,
        detector: Optional[Any] = None,
        frame_source: Optional[Any] = None,
        interaction: Optional[Any] = None,
        parameter_overrides: Optional[Sequence[Parameter]] = None,
    ) -> None:
        super().__init__(
            'person_stop_guard',
            parameter_overrides=list(parameter_overrides or []),
        )
        self._declare_parameters()
        self._load_parameters()
        self._status_lock = RLock()
        self._frame_in_progress = False
        self._input_closed = False
        self._frame_idle = Event()
        self._frame_idle.set()
        self._monitor_started_at: Optional[float] = None
        self._last_frame_at: Optional[float] = None
        self._last_inference_at: Optional[float] = None
        self.state = StopState.MONITORING
        self._request_future: Optional[Any] = None
        self._request_sent_at: Optional[float] = None
        self._person_confirmed_at: Optional[float] = None
        self._confirmation_timeout_warned = False
        self._zero_stamp_warned = False
        self._first_frame_received = False
        self._first_inference_succeeded = False
        self._readiness_service_wait_started_at: Optional[float] = None
        self._frame_source = frame_source
        self._processing_timer = None
        self._interaction = interaction
        self._ready = False
        self._ready_published = False
        self._readiness_generation = 0
        self._destroy_started = False
        self._preview = None
        self._preview_sequence = 0

        self._gate = ConsecutivePersonGate(self.required_consecutive_frames)
        self._confirmation = StopConfirmationTracker(
            require_odometry=self.require_odometry_confirmation,
            stationary_samples=self.stationary_samples,
            linear_threshold=self.stationary_linear_threshold,
            angular_threshold=self.stationary_angular_threshold,
            stop_observation_timeout_sec=self.stop_observation_timeout_sec,
            odometry_observation_timeout_sec=self.max_odometry_age_sec,
        )

        self._pause_client = self.create_client(SetBool, self.pause_service)
        self._stop_subscription = None
        self._odometry_subscription = None
        ready_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._ready_publisher = self.create_publisher(
            Bool, self.readiness_topic, ready_qos
        )
        self._publish_ready(False)

        try:
            self._detector = detector or YoloPersonDetector(
                self.yolo_model, self.confidence, self.yolo_image_size
            )
            self._frame_source = self._frame_source or OpenCvFrameSource(
                input_mode=self.input_mode,
                video_path=self.video_path,
                camera_device=self.camera_device,
                allow_direct_camera=self.allow_direct_camera,
                refuse_if_camera_v7_running=self.refuse_if_camera_v7_running,
                camera_lock_path=self.camera_lock_path,
                camera_width=self.camera_width,
                camera_height=self.camera_height,
                camera_fps=self.camera_fps,
            )
            if self._interaction is None:
                prompt_path = self._resolve_prompt_audio_path()
                player = CvlcAudioPlayer(
                    command=self.audio_player_command,
                    audio_path=prompt_path,
                    volume_percent=self.playback_volume_percent,
                    timeout_margin_sec=self.playback_timeout_margin_sec,
                )
                recorder = ArecordWavRecorder(
                    command=self.recording_command,
                    device=self.recording_device,
                    output_directory=self.recording_output_directory,
                    duration_sec=self.recording_duration_sec,
                    sample_rate=self.recording_sample_rate,
                    channels=self.recording_channels,
                    minimum_data_bytes=self.recording_minimum_data_bytes,
                    timeout_margin_sec=self.recording_timeout_margin_sec,
                )
                if self.person_check_mode == 'confirmed_test':
                    player.preflight()
                    recorder.preflight()
                self._interaction = SingleInteractionSequence(
                    player=player,
                    recorder=recorder,
                    person_check_mode=self.person_check_mode,
                    transition_callback=self._on_interaction_transition,
                )
        except Exception as exc:
            self.state = StopState.FAULT
            if self._frame_source is not None:
                try:
                    self._frame_source.close()
                except Exception as close_exc:
                    self.get_logger().error(
                        'camera cleanup after initialization failure also failed: '
                        f'{type(close_exc).__name__}: {close_exc}'
                    )
            self._publish_ready(False)
            self.get_logger().error(f'initialization failed: {type(exc).__name__}: {exc}')
            try:
                super().destroy_node()
            except Exception as destroy_exc:
                self.get_logger().error(
                    'ROS node cleanup after initialization failure also failed: '
                    f'{type(destroy_exc).__name__}: {destroy_exc}'
                )
            raise

        if self.preview_directory:
            try:
                self._preview = PreviewWriter(self.preview_directory)
            except Exception as exc:
                self.get_logger().error(f'preview unavailable; stop logic unchanged: {exc}')
        self._monitor_started_at = monotonic()
        self._processing_timer = self.create_timer(
            1.0 / self.processing_rate_hz, self._process_frame
        )
        self._status_timer = self.create_timer(0.1, self._check_timeouts)
        self.get_logger().info(
            f'warming up {self.input_mode} input; confidence={self.confidence:.3f}, '
            f'consecutive_frames={self.required_consecutive_frames}; '
            f'readiness_topic={self.readiness_topic}; '
            'ready remains false until one frame and YOLO inference succeed and the '
            'pause service is discoverable; external launch must still gate Follower start'
        )
        if self.person_check_mode == 'confirmed_test':
            self.get_logger().warning(
                'person_check_mode=confirmed_test is explicit test-only bypass; '
                'no production staff classifier has been implemented'
            )
            self.get_logger().info(
                f'configured prompt_text={self.prompt_text!r}; '
                f'prompt_audio_path={self._resolve_prompt_audio_path()}; '
                'runtime speech synthesis is disabled, so text and WAV must be '
                'updated together'
            )

    def _declare_parameters(self) -> None:
        defaults = (
            ('input_mode', 'video'),
            ('video_path', ''),
            ('camera_device', '/dev/video0'),
            ('allow_direct_camera', False),
            ('refuse_if_camera_v7_running', True),
            ('camera_lock_path', '/tmp/care_patrol_c920.lock'),
            ('camera_width', 640),
            ('camera_height', 480),
            ('camera_fps', 30.0),
            ('yolo_model', 'yolo11n.pt'),
            ('confidence', 0.5),
            ('preview_directory', ''),
            ('yolo_image_size', 640),
            ('required_consecutive_frames', 3),
            ('processing_rate_hz', 5.0),
            ('monitoring_timeout_sec', 2.0),
            ('monitoring_startup_timeout_sec', 10.0),
            ('pause_service', '/koko_waypoint_follower/set_paused'),
            ('service_wait_timeout_sec', 5.0),
            ('service_response_timeout_sec', 5.0),
            ('stop_confirmation_timeout_sec', 10.0),
            ('stop_observation_timeout_sec', 0.5),
            ('stop_confirmation_topic', '/stop'),
            ('odometry_topic', '/odom'),
            ('require_odometry_confirmation', True),
            ('stationary_samples', 3),
            ('stationary_linear_threshold', 0.03),
            ('stationary_angular_threshold', 0.05),
            ('max_odometry_age_sec', 1.0),
            ('allow_zero_odometry_stamp', False),
            ('readiness_topic', '/care_patrol/person_stop_guard/ready'),
            ('person_check_mode', 'disabled'),
            ('prompt_text', 'どうされたんですか？'),
            ('prompt_audio_path', ''),
            ('audio_player_command', '/usr/bin/cvlc'),
            ('playback_volume_percent', 100),
            ('playback_timeout_margin_sec', 3.0),
            ('recording_command', '/usr/bin/arecord'),
            ('recording_device', 'default'),
            ('recording_output_directory', '~/care_patrol_recordings'),
            ('recording_duration_sec', 10.0),
            ('recording_timeout_margin_sec', 2.0),
            ('recording_sample_rate', 16000),
            ('recording_channels', 1),
            ('recording_minimum_data_bytes', 16000),
        )
        for name, default in defaults:
            self.declare_parameter(name, default)

    def _load_parameters(self) -> None:
        for name in (
            'input_mode', 'video_path', 'camera_device', 'camera_lock_path',
            'yolo_model', 'pause_service', 'stop_confirmation_topic',
            'odometry_topic', 'readiness_topic', 'person_check_mode',
            'prompt_text', 'prompt_audio_path', 'audio_player_command',
            'recording_command', 'recording_device',
            'recording_output_directory', 'preview_directory',
        ):
            setattr(self, name, str(self.get_parameter(name).value))
        for name in (
            'allow_direct_camera', 'refuse_if_camera_v7_running',
            'require_odometry_confirmation',
            'allow_zero_odometry_stamp',
        ):
            setattr(self, name, bool(self.get_parameter(name).value))
        for name in (
            'camera_width', 'camera_height', 'yolo_image_size',
            'required_consecutive_frames', 'stationary_samples',
            'playback_volume_percent', 'recording_sample_rate',
            'recording_channels', 'recording_minimum_data_bytes',
        ):
            setattr(self, name, int(self.get_parameter(name).value))
        for name in (
            'confidence', 'processing_rate_hz', 'service_wait_timeout_sec',
            'monitoring_timeout_sec', 'monitoring_startup_timeout_sec',
            'service_response_timeout_sec', 'stop_confirmation_timeout_sec',
            'stop_observation_timeout_sec',
            'stationary_linear_threshold', 'stationary_angular_threshold',
            'camera_fps', 'max_odometry_age_sec', 'recording_duration_sec',
            'playback_timeout_margin_sec', 'recording_timeout_margin_sec',
        ):
            setattr(self, name, float(self.get_parameter(name).value))
        if not 0.0 < self.confidence <= 1.0:
            raise ValueError('confidence must be in (0.0, 1.0]')
        if self.processing_rate_hz <= 0.0:
            raise ValueError('processing_rate_hz must be positive')
        if not math.isfinite(self.monitoring_timeout_sec) or (
            self.monitoring_timeout_sec <= 1.0 / self.processing_rate_hz
        ):
            raise ValueError('monitoring timeout must exceed the processing period')
        if (
            not math.isfinite(self.monitoring_startup_timeout_sec)
            or self.monitoring_startup_timeout_sec <= 0.0
        ):
            raise ValueError('monitoring startup timeout must be finite and positive')
        if self.service_wait_timeout_sec <= 0.0:
            raise ValueError('service_wait_timeout_sec must be positive')
        if self.service_response_timeout_sec <= 0.0:
            raise ValueError('service_response_timeout_sec must be positive')
        if self.stop_confirmation_timeout_sec <= 0.0:
            raise ValueError('stop_confirmation_timeout_sec must be positive')
        if self.stop_observation_timeout_sec <= 0.0:
            raise ValueError('stop_observation_timeout_sec must be positive')
        if self.camera_fps <= 0.0:
            raise ValueError('camera_fps must be positive')
        if self.max_odometry_age_sec <= 0.0:
            raise ValueError('max_odometry_age_sec must be positive')
        if self.playback_timeout_margin_sec <= 0.0:
            raise ValueError('playback_timeout_margin_sec must be positive')
        if self.recording_timeout_margin_sec <= 0.0:
            raise ValueError('recording_timeout_margin_sec must be positive')
        if self.person_check_mode not in {'disabled', 'confirmed_test'}:
            raise ValueError(
                'person_check_mode must be "disabled" or "confirmed_test"'
            )

    def _resolve_prompt_audio_path(self) -> str:
        if self.prompt_audio_path:
            return str(Path(self.prompt_audio_path).expanduser())
        source_path = (
            Path(__file__).resolve().parents[1]
            / 'sounds'
            / 'dousaretandesuka_zundamon.wav'
        )
        try:
            from ament_index_python.packages import get_package_share_directory

            installed_path = (
                Path(get_package_share_directory('care_patrol'))
                / 'sounds'
                / 'dousaretandesuka_zundamon.wav'
            )
            if installed_path.is_file():
                return str(installed_path)
        except Exception:
            pass
        return str(source_path)

    def _publish_ready(self, ready: bool) -> None:
        with self._status_lock:
            value = bool(ready)
            if self._ready == value and getattr(self, '_ready_published', False):
                return
            self._ready = value
            self._ready_published = True
            self._readiness_generation += 1
            publisher = getattr(self, '_ready_publisher', None)
            if publisher is not None:
                publisher.publish(Bool(data=self._ready))

    def _expire_monitoring_locked(self, now: float) -> bool:
        """Latch a stale monitor without touching the potentially hung camera."""
        if self.state is not StopState.MONITORING:
            return True
        if self._monitor_started_at is None:
            return False
        if self._last_inference_at is None:
            expired = (
                now - self._monitor_started_at >= self.monitoring_startup_timeout_sec
            )
        else:
            expired = (
                now - self._last_inference_at >= self.monitoring_timeout_sec
                or self._last_frame_at is None
                or now - self._last_frame_at >= self.monitoring_timeout_sec
            )
        if expired:
            self._set_state(
                StopState.FAULT,
                'camera/YOLO monitoring progress timed out; no automatic restart',
                error=True,
            )
        return expired

    def readiness_snapshot(self) -> GuardReadinessSnapshot:
        """Return current in-process status; topic history is not consulted."""
        with self._status_lock:
            self._expire_monitoring_locked(monotonic())
            return GuardReadinessSnapshot(
                generation=self._readiness_generation,
                ready=self._ready,
                state=self.state,
            )

    def execute_if_ready(
        self, expected_generation: int, callback: Any
    ) -> bool:
        """Atomically revalidate readiness at the Follower.start commit point."""
        with self._status_lock:
            snapshot = self.readiness_snapshot()
            if (
                snapshot.generation != expected_generation
                or not snapshot.ready
                or self._frame_in_progress
                or self._destroy_started
                or snapshot.state is not StopState.MONITORING
            ):
                return False
            callback()
            return True

    def _update_readiness(self) -> bool:
        ready = (
            self.state is StopState.MONITORING
            and self._first_frame_received
            and self._first_inference_succeeded
            and self._pause_client.service_is_ready()
            and self._processing_timer is not None
            and not self._processing_timer.is_canceled()
        )
        was_ready = self._ready
        self._publish_ready(ready)
        if ready and not was_ready:
            self.get_logger().info(
                'monitoring ready: camera frame and YOLO inference succeeded and '
                f'pause service {self.pause_service} is discoverable'
            )
        return ready

    @property
    def interaction_state(self) -> InteractionState:
        return self._interaction.state

    @property
    def recording_path(self) -> Optional[Path]:
        return self._interaction.recording_path

    def _on_interaction_transition(
        self, state: InteractionState, message: str, error: bool
    ) -> None:
        text = f'interaction_state={state.value}: {message}'
        if error:
            self.get_logger().error(text)
        elif state in {
            InteractionState.PERSON_CHECK_REQUIRED,
            InteractionState.PROMPT_PLAYING,
            InteractionState.RECORDING,
        }:
            self.get_logger().warning(text)
        else:
            self.get_logger().info(text)

    def _process_frame(self) -> None:
        # The camera and detector may block indefinitely. Never hold the status
        # lock across their calls. The launcher can expire the monitor meanwhile.
        with self._status_lock:
            if (
                self._destroy_started or self._frame_in_progress
                or self._expire_monitoring_locked(monotonic())
            ):
                return
            self._frame_in_progress = True
            self._frame_idle.clear()
        try:
            try:
                ok, frame = self._frame_source.read()
                with self._status_lock:
                    if self._destroy_started or self._expire_monitoring_locked(monotonic()):
                        return
                    if not ok or frame is None:
                        self._set_state(
                            StopState.INPUT_ENDED_NO_DETECTION,
                            'input ended before the configured person condition was met',
                        )
                        return
                    self._last_frame_at = monotonic()
                    self._first_frame_received = True
                observation = self._detector.detect(frame)
            except Exception as exc:
                with self._status_lock:
                    if self.state is StopState.MONITORING and not self._destroy_started:
                        self._set_state(
                            StopState.FAULT,
                            f'camera/YOLO failed: {type(exc).__name__}: {exc}',
                            error=True,
                        )
                return
            with self._status_lock:
                # A late result must not revive an expired monitor or send a
                # competing person pause after the launcher has taken over.
                now = monotonic()
                if self._destroy_started or self._expire_monitoring_locked(now):
                    return
                self._last_inference_at = now
                if not self._first_inference_succeeded:
                    self._readiness_service_wait_started_at = now
                self._first_inference_succeeded = True
                if not self._update_readiness():
                    return
                triggered = self._gate.observe(observation.detected)
                if triggered:
                    self._person_confirmed_at = now
                    self.get_logger().warning(
                        f'person condition met: confidence={observation.max_confidence:.3f}, '
                        f'count={observation.count}; requesting pause once'
                    )
                    self._set_state(StopState.WAITING_FOR_SERVICE, 'person stop latched')
                    self._try_dispatch_pause()
                self._preview_sequence += 1
                meta = {
                    'sequence': self._preview_sequence,
                    'monotonic_sec': now,
                    'detected': observation.detected,
                    'count': observation.count,
                    'confidence': observation.max_confidence,
                    'consecutive': self._gate.consecutive_frames,
                    'required': self._gate.required_frames,
                    'state': self.state.value,
                    'triggered': triggered,
                }
            # No image I/O or encoding under the status lock or before dispatch.
            if self._preview is not None:
                try:
                    self._preview.submit(frame, observation, meta, event=triggered)
                except Exception as exc:
                    self.get_logger().error(f'preview submit failed: {exc}')
        finally:
            # Closing camera input can also block; it must not own the status lock.
            try:
                if self.state is not StopState.MONITORING or self._destroy_started:
                    self._cancel_processing_timer()
                    self._close_input()
            finally:
                with self._status_lock:
                    self._frame_in_progress = False
                    self._frame_idle.set()

    def _try_dispatch_pause(self) -> None:
        if self._request_future is not None or self._confirmation.request_dispatched:
            return
        if not self._pause_client.service_is_ready():
            return
        request = SetBool.Request()
        request.data = True
        self._confirmation.mark_request_dispatched()
        self._request_sent_at = monotonic()
        self._set_state(StopState.REQUEST_SENT, 'dispatching pause request with data=True')
        try:
            self._request_future = self._pause_client.call_async(request)
            self._request_future.add_done_callback(self._on_pause_response)
        except Exception as exc:
            self._set_state(
                StopState.REQUEST_OUTCOME_UNKNOWN,
                f'pause dispatch failed; request will not be resent: {exc}',
                error=True,
            )

    def _on_pause_response(self, future: Any) -> None:
        if self.state is not StopState.REQUEST_SENT:
            return
        try:
            response = future.result()
        except Exception as exc:
            self._set_state(
                StopState.REQUEST_OUTCOME_UNKNOWN,
                f'pause response failed; request will not be resent: {exc}',
                error=True,
            )
            return
        if response is None or not response.success:
            message = '' if response is None else response.message
            self._set_state(
                StopState.REQUEST_REJECTED,
                f'pause request rejected: {message}',
                error=True,
            )
            return
        self._confirmation.mark_service_accepted()
        self._start_confirmation_observers()
        self._set_state(
            StopState.REQUEST_ACCEPTED_UNCONFIRMED,
            f'pause accepted but physical stop is not yet confirmed: {response.message}',
        )
        self._update_confirmation_state()

    def _start_confirmation_observers(self) -> None:
        """Subscribe after acceptance so volatile QoS excludes old samples."""
        if self._stop_subscription is None:
            stop_qos = QoSProfile(
                depth=10,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.VOLATILE,
            )
            self._stop_subscription = self.create_subscription(
                Bool,
                self.stop_confirmation_topic,
                self._on_stop_hold,
                stop_qos,
            )
        if self.require_odometry_confirmation and self._odometry_subscription is None:
            self._odometry_subscription = self.create_subscription(
                Odometry,
                self.odometry_topic,
                self._on_odometry,
                qos_profile_sensor_data,
            )

    def _on_stop_hold(self, message: Bool) -> None:
        self._confirmation.observe_stop_hold(bool(message.data))
        self._update_confirmation_state()
        self._monitor_interaction_safety(monotonic())

    def _on_odometry(self, message: Odometry) -> None:
        stamp = message.header.stamp
        stamp_nanoseconds = stamp.sec * 1_000_000_000 + stamp.nanosec
        if stamp_nanoseconds:
            age_sec = (
                self.get_clock().now().nanoseconds - stamp_nanoseconds
            ) / 1_000_000_000.0
            if age_sec < -0.5 or age_sec > self.max_odometry_age_sec:
                self.get_logger().warning(
                    f'ignoring stale/future odometry sample: age={age_sec:.3f} sec'
                )
                return
        elif not self.allow_zero_odometry_stamp:
            if not self._zero_stamp_warned:
                self._zero_stamp_warned = True
                self.get_logger().warning(
                    'ignoring zero-stamped odometry; enable '
                    'allow_zero_odometry_stamp only for an isolated mock publisher'
                )
            return
        elif not self._zero_stamp_warned:
            self._zero_stamp_warned = True
            self.get_logger().warning(
                'accepting zero-stamped odometry in explicit mock compatibility mode; '
                'do not use this setting for physical operation'
            )
        linear = message.twist.twist.linear
        angular = message.twist.twist.angular
        linear_speed = math.sqrt(linear.x ** 2 + linear.y ** 2 + linear.z ** 2)
        angular_speed = math.sqrt(angular.x ** 2 + angular.y ** 2 + angular.z ** 2)
        accepted = self._confirmation.observe_odometry(
            linear_speed,
            angular_speed,
            source_timestamp_ns=(stamp_nanoseconds or None),
        )
        if not accepted:
            self.get_logger().warning(
                'ignoring duplicate or out-of-order odometry header timestamp'
            )
            return
        self._update_confirmation_state()
        self._monitor_interaction_safety(monotonic())

    def _update_confirmation_state(self) -> None:
        if (
            self.state is StopState.REQUEST_ACCEPTED_UNCONFIRMED
            and self._confirmation.confirmed
        ):
            self._set_state(
                StopState.STOP_CONFIRMED,
                'stop hold and stationary odometry observed; automatic resume is disabled',
            )
            self._interaction.confirm_stop()

    def _monitor_interaction_safety(self, now: float) -> None:
        if self.state is not StopState.STOP_CONFIRMED:
            return
        issue = self._confirmation.safety_issue(now=now)
        if issue is None:
            return
        if getattr(self._interaction, 'active', False):
            self._interaction.abort(issue)
        self._set_state(
            StopState.SAFETY_VIOLATION,
            f'stop safety lost: {issue}; automatic resume is disabled',
            error=True,
        )

    def _check_timeouts(self) -> None:
        with self._status_lock:
            self._check_timeouts_locked()
            close_input = (
                self.state is not StopState.MONITORING
                and not self._frame_in_progress and not self._input_closed
            )
        if close_input:
            self._stop_input()

    def _check_timeouts_locked(self) -> None:
        now = monotonic()
        if self.state is StopState.MONITORING:
            if self._expire_monitoring_locked(now):
                return
            self._update_readiness()
            if (
                self._first_inference_succeeded
                and self._readiness_service_wait_started_at is not None
                and not self._pause_client.service_is_ready()
                and now - self._readiness_service_wait_started_at
                >= self.service_wait_timeout_sec
            ):
                self._set_state(
                    StopState.SERVICE_UNAVAILABLE,
                    'monitoring readiness failed because the pause service did not '
                    'become discoverable',
                    error=True,
                )
        elif self.state is StopState.WAITING_FOR_SERVICE:
            self._try_dispatch_pause()
            if (
                self._person_confirmed_at is not None
                and now - self._person_confirmed_at >= self.service_wait_timeout_sec
            ):
                self._set_state(
                    StopState.SERVICE_UNAVAILABLE,
                    'pause service did not become available; no request was sent',
                    error=True,
                )
        elif (
            self.state is StopState.REQUEST_SENT
            and self._request_sent_at is not None
            and now - self._request_sent_at >= self.service_response_timeout_sec
        ):
            self._set_state(
                StopState.REQUEST_OUTCOME_UNKNOWN,
                'pause response timed out; request will not be resent',
                error=True,
            )
        elif (
            self.state is StopState.REQUEST_ACCEPTED_UNCONFIRMED
            and self._request_sent_at is not None
            and not self._confirmation_timeout_warned
            and now - self._request_sent_at >= self.stop_confirmation_timeout_sec
        ):
            self._confirmation_timeout_warned = True
            missing = []
            if not self._confirmation.stop_hold_observed:
                missing.append(self.stop_confirmation_topic)
            if (
                self.require_odometry_confirmation
                and self._confirmation.stationary_count < self.stationary_samples
            ):
                missing.append(f'stationary {self.odometry_topic}')
            self.get_logger().error(
                'pause was accepted, but stop remains UNCONFIRMED; missing: '
                + ', '.join(missing)
            )
        if (
            self.input_mode == 'camera'
            and self.state is StopState.MONITORING
            and self.refuse_if_camera_v7_running
            and camera_v7_processes()
        ):
            self._set_state(
                StopState.FAULT,
                'Camera V7 started while direct C920 ownership was active; camera released',
                error=True,
            )
        self._monitor_interaction_safety(now)
        self._interaction.poll()

    def _set_state(self, state: StopState, message: str, *, error: bool = False) -> None:
        if (
            self.state is StopState.STOP_CONFIRMED
            and state is not StopState.SAFETY_VIOLATION
        ):
            return
        self.state = state
        if state is not StopState.MONITORING:
            self._publish_ready(False)
        text = f'state={state.value}: {message}'
        if error:
            self.get_logger().error(text)
        elif state in {
            StopState.REQUEST_ACCEPTED_UNCONFIRMED,
            StopState.STOP_CONFIRMED,
        }:
            self.get_logger().warning(text)
        else:
            self.get_logger().info(text)

    def _stop_input(self) -> None:
        self._cancel_processing_timer()
        with self._status_lock:
            if self._frame_in_progress:
                return
        self._close_input()

    def _cancel_processing_timer(self) -> None:
        if self._processing_timer is not None:
            try:
                self._processing_timer.cancel()
            except Exception as exc:
                self.get_logger().error(
                    f'processing timer cleanup failed: {type(exc).__name__}: {exc}'
                )

    def _close_input(self) -> None:
        with self._status_lock:
            if self._input_closed:
                return
            self._input_closed = True
        if self._frame_source is not None:
            try:
                self._frame_source.close()
            except Exception as exc:
                self.get_logger().error(
                    f'camera cleanup failed: {type(exc).__name__}: {exc}'
                )

    def destroy_node(self) -> bool:
        with self._status_lock:
            if self._destroy_started:
                return True
            self._destroy_started = True
            try:
                self._publish_ready(False)
            except Exception as exc:
                self.get_logger().error(
                    f'readiness cleanup failed: {type(exc).__name__}: {exc}'
                )
        self._cancel_processing_timer()
        if not self._frame_idle.wait(timeout=self.monitoring_timeout_sec):
            # No concurrent release/destroy while a native camera/YOLO call owns it.
            raise RuntimeError('frame processing has not exited; physical safety handoff required')
        self._close_input()
        if self._preview is not None:
            self._preview.close()
        if self._interaction is not None:
            try:
                self._interaction.close()
            except Exception as exc:
                self.get_logger().error(
                    f'audio cleanup failed: {type(exc).__name__}: {exc}'
                )
        try:
            self._publish_ready(False)
        except Exception as exc:
            self.get_logger().error(
                f'readiness cleanup failed: {type(exc).__name__}: {exc}'
            )
        return super().destroy_node()


def main(args: Optional[Sequence[str]] = None) -> int:
    rclpy.init(args=args)
    node: Optional[PersonStopGuard] = None
    executor: Optional[MultiThreadedExecutor] = None
    try:
        node = PersonStopGuard()
        executor = MultiThreadedExecutor(num_threads=2)
        executor.add_node(node)
        executor.spin()
        return 0
    except KeyboardInterrupt:
        return 0
    except Exception as exc:
        if node is not None:
            node.get_logger().fatal(f'person_stop_guard terminated: {exc}')
        else:
            print(f'person_stop_guard initialization failed: {exc}')
        return 1
    finally:
        try:
            if executor is not None:
                executor.shutdown()
        finally:
            try:
                if node is not None:
                    node.destroy_node()
            finally:
                if rclpy.ok():
                    rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
