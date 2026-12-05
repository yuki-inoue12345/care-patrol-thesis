"""Stationary integration trial. Private mock ROS endpoints only."""

import argparse
import json
import os
from pathlib import Path
from threading import Event, Thread
from time import monotonic

import cv2

from care_patrol_single_view_trial import Latest, overlay, rate


class GuardInput:
    """Read distinct recent frames without owning the physical camera."""

    def __init__(self, raw, stop):
        self.raw = raw
        self.stop = stop
        self.last = 0
        self.stamp = 0.
        self.closed = False

    def read(self):
        deadline = monotonic() + .8

        while (
            not self.closed
            and not self.stop.is_set()
            and monotonic() < deadline
        ):
            item = self.raw.newer(self.last, self.stop)

            if item is None:
                continue

            self.last, self.stamp, frame = item

            if monotonic() - self.stamp <= .5:
                return True, frame.copy()

        return False, None

    def close(self):
        # Guard may latch and close its input.
        # Physical camera stays owned by capture worker.
        self.closed = True


class ObservedDetector:

    def __init__(self, detector, source, analyzed, timings):
        self.detector = detector
        self.source = source
        self.analyzed = analyzed
        self.timings = timings

    def detect(self, frame):
        result = self.detector.detect(frame)

        self.timings.append(monotonic())

        self.analyzed.put((
            self.source.last,
            self.source.stamp,
            result,
        ))

        return result


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--camera', required=True)
    parser.add_argument('--model', required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--seconds', type=float, default=60.)
    args = parser.parse_args()

    if os.environ.get('ROS_DOMAIN_ID') != '171':
        parser.error('Mock trial requires ROS_DOMAIN_ID=171')

    os.umask(0o077)
    args.output.mkdir(parents=True, exist_ok=False)

    cv2.setNumThreads(1)

    import torch

    torch.set_num_threads(2)
    torch.set_num_interop_threads(1)

    import rclpy
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.executors import MultiThreadedExecutor
    from nav_msgs.msg import Odometry
    from std_msgs.msg import Bool
    from std_srvs.srv import SetBool

    from care_patrol.person_stop_guard import (
        OpenCvFrameSource,
        PersonStopGuard,
        YoloPersonDetector,
        StopState,
    )

    namespace = f'/care_patrol_mock_{os.getpid()}'
    service_name = namespace + '/pause'
    stop_topic = namespace + '/stop'
    odom_topic = namespace + '/odom'

    class MockFollower(Node):

        def __init__(self):
            super().__init__('preview_mock_follower')
            self.requests = []
            self.paused = False

            self.stop_pub = self.create_publisher(
                Bool, stop_topic, 10
            )
            self.odom_pub = self.create_publisher(
                Odometry, odom_topic, 10
            )
            self.service = self.create_service(
                SetBool, service_name, self.handle
            )
            self.timer = self.create_timer(.1, self.publish)

        def handle(self, request, response):
            self.requests.append(bool(request.data))

            # Resume is deliberately not enabled in this trial.
            if request.data:
                self.paused = True
                response.success = True
                response.message = 'MOCK ONLY: pause accepted'
            else:
                response.success = False
                response.message = 'Resume disabled'

            return response

        def publish(self):
            if not self.paused:
                return

            self.stop_pub.publish(Bool(data=True))

            msg = Odometry()
            msg.header.stamp = self.get_clock().now().to_msg()
            self.odom_pub.publish(msg)

    raw = Latest()
    analyzed = Latest()
    stop = Event()

    capture_times = []
    inference_times = []
    display_times = []
    errors = []

    def capture():
        source = None

        try:
            source = OpenCvFrameSource(
                input_mode='camera',
                video_path='',
                camera_device=args.camera,
                allow_direct_camera=True,
                refuse_if_camera_v7_running=True,
                camera_lock_path='/tmp/care_patrol_c920.lock',
                camera_width=640,
                camera_height=480,
                camera_fps=30.,
            )

            while not stop.is_set():
                ok, frame = source.read()

                if not ok or frame is None:
                    raise RuntimeError('Camera read failed')

                raw.put(frame)
                capture_times.append(monotonic())

        except Exception as exc:
            errors.append(f'capture: {exc}')
            stop.set()

        finally:
            if source is not None:
                source.close()

    rclpy.init(args=[])

    worker = Thread(target=capture, daemon=True)
    worker.start()

    mock = None
    guard = None
    executor = None
    spin = None
    confirmed = False
    post_stop_frames = 0

    name = 'CARE PATROL - MOCK INTEGRATION'

    try:
        if raw.newer(0, stop) is None:
            deadline = monotonic() + 5.

            while raw.get() is None:
                if stop.is_set() or monotonic() >= deadline:
                    raise RuntimeError('Camera startup failed')
                stop.wait(.05)

        source = GuardInput(raw, stop)

        detector = ObservedDetector(
            YoloPersonDetector(args.model, .5, 640),
            source,
            analyzed,
            inference_times,
        )

        mock = MockFollower()

        params = {
            'input_mode': 'camera',
            'camera_device': args.camera,
            'allow_direct_camera': True,
            'yolo_model': args.model,
            'confidence': .5,
            'required_consecutive_frames': 3,
            'processing_rate_hz': 5.,
            'pause_service': service_name,
            'stop_confirmation_topic': stop_topic,
            'odometry_topic': odom_topic,
            'readiness_topic': namespace + '/ready',
            'require_odometry_confirmation': True,
            'person_check_mode': 'disabled',
            'preview_directory': str(args.output / 'evidence'),
        }

        guard = PersonStopGuard(
            detector=detector,
            frame_source=source,
            parameter_overrides=[
                Parameter(k, value=v)
                for k, v in params.items()
            ],
        )

        executor = MultiThreadedExecutor(num_threads=2)
        executor.add_node(mock)
        executor.add_node(guard)

        spin = Thread(target=executor.spin, daemon=True)
        spin.start()

        cv2.namedWindow(name, cv2.WINDOW_NORMAL)
        cv2.resizeWindow(name, 1280, 960)

        first = monotonic()
        next_display = first
        last_displayed = 0

        while not stop.is_set():
            now = monotonic()

            if now - first >= args.seconds:
                break

            if now >= next_display:
                next_display = now + .2

                item = raw.get()
                result = analyzed.get()

                snapshot = guard.readiness_snapshot()
                state = snapshot.state

                if state is StopState.STOP_CONFIRMED:
                    confirmed = True

                if item is not None:
                    seq, stamp, frame = item

                    with guard._status_lock:
                        consecutive = guard._gate.consecutive_frames

                    observation = None

                    if result is not None:
                        observation = (*result[2], consecutive)

                    image, _ = overlay(
                        frame, stamp, observation, now, .5,
                        rate(capture_times[-60:]),
                        rate(inference_times[-60:]),
                        rate(display_times[-60:]),
                    )

                    cv2.putText(
                        image,
                        f'MOCK: {state.value}',
                        (6, 53),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        .55, (0, 200, 255), 1,
                        cv2.LINE_AA,
                    )

                    cv2.imshow(name, image)

                    if seq != last_displayed:
                        display_times.append(monotonic())
                        last_displayed = seq

                        if confirmed:
                            post_stop_frames += 1

            if cv2.waitKey(10) & 0xff in (ord('q'), 27):
                break

    except KeyboardInterrupt:
        pass

    except Exception as exc:
        errors.append(str(exc))

    finally:
        stop.set()

        if executor is not None:
            executor.shutdown()

        if spin is not None:
            spin.join(timeout=5.)

        if guard is not None:
            guard.destroy_node()

        if mock is not None:
            requests = mock.requests[:]
            mock.destroy_node()
        else:
            requests = []

        worker.join(timeout=5.)

        if worker.is_alive():
            errors.append('Camera worker did not exit')

        cv2.destroyAllWindows()

        if rclpy.ok():
            rclpy.shutdown()

    evidence = args.output / 'evidence'

    summary = {
        'mock_only': True,
        'capture_fps': rate(capture_times),
        'inference_fps': rate(inference_times),
        'display_fps': rate(display_times),
        'requests': requests,
        'stop_confirmed': confirmed,
        'post_stop_live_frames': post_stop_frames,
        'evidence_saved': all(
            (evidence / name).is_file()
            for name in (
                'stop_raw.jpg',
                'stop_annotated.jpg',
                'stop_event.json',
            )
        ),
        'errors': errors,
    }

    (args.output / 'result.json').write_text(
        json.dumps(summary, indent=2)
    )

    print('INTEGRATION_RESULT=' + json.dumps(summary))

    passed = (
        not errors
        and requests == [True]
        and confirmed
        and post_stop_frames >= 5
        and summary['evidence_saved']
    )

    return 0 if passed else 1


if __name__ == '__main__':
    raise SystemExit(main())
