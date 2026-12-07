"""Single-window private mock trial with continuous capture and inference."""

import argparse
from collections import deque
from dataclasses import dataclass
import json
import math
import os
from pathlib import Path
from queue import Empty, Full, Queue
import resource
from threading import Event, Lock, Thread
from time import monotonic, process_time
from uuid import uuid4

from care_patrol.person_preview import atomic_bytes, draw_preview, write_jpeg
from care_patrol.person_stop_guard import (
    camera_v7_processes, OpenCvFrameSource, YoloPersonDetector,
)
from care_patrol_mock_cycle import FRAME_AGE, MockFollower, Phase, TrialControl
from care_patrol_single_view_trial import Latest, rate, stats
import cv2
import numpy as np


class Feed:
    """Two bounded latest-value mailboxes, each with a single writer."""

    def __init__(self):
        self.raw = Latest()
        self.analyzed = Latest()
        self.stop = Event()
        self.complete = Latest()
        self.error = None
        self.capture_times = deque(maxlen=36000)
        self.inference = deque(maxlen=6000)

    def capture(self, open_source, video_rate=None):
        source = None
        try:
            source = open_source()
            due = monotonic()
            next_owner_check = due + 0.5
            while not self.stop.is_set():
                if (
                    getattr(source, 'input_mode', None) == 'camera'
                    and monotonic() >= next_owner_check
                ):
                    next_owner_check = monotonic() + 0.5
                    if camera_v7_processes():
                        self.error = 'Camera V7 ownership conflict'
                        return
                ok, frame = source.read()
                if not ok or frame is None:
                    if not self.stop.is_set():
                        self.error = 'camera/video read failed or input ended'
                    return
                if self.stop.is_set():
                    return
                self.raw.put(frame)
                self.capture_times.append(monotonic())
                if video_rate is not None:
                    due = max(due + 1 / video_rate, monotonic())
                    self.stop.wait(max(0.0, due - monotonic()))
        except Exception as exc:
            self.error = f'capture: {type(exc).__name__}: {exc}'
        finally:
            if source is not None:
                try:
                    source.close()
                except Exception as exc:
                    self.error = f'capture cleanup failed: {exc}'

    def predict(self, detector):
        seq = 0
        try:
            while not self.stop.is_set():
                packet = self.raw.newer(seq, self.stop)
                if packet is None:
                    continue
                seq, captured, frame = packet
                started = monotonic()
                if started - captured > FRAME_AGE:
                    self.stop.wait(0.02)
                    continue
                observation = detector.detect(frame.copy())
                finished = monotonic()
                self.inference.append((finished, (finished - started) * 1e3,
                                       (started - captured) * 1e3))
                if not self.stop.is_set():
                    # Latest's outer sequence counts inference publications.
                    # The nested packet sequence counts camera frames instead.
                    self.analyzed.put((packet, observation, finished, finished - started))
                self.stop.wait(max(0.0, 0.2 - (monotonic() - started)))
        except Exception as exc:
            self.error = f'YOLO: {type(exc).__name__}: {exc}'


class EventJournal:
    """Encode evidence and update per-event JSON off the ROS control thread."""

    def __init__(self, directory):
        self.session_id = uuid4().hex
        self.path = Path(directory) / self.session_id
        self.path.mkdir(mode=0o700, parents=True, exist_ok=False)
        self.queue = Queue(maxsize=32)
        self.errors = deque(maxlen=32)
        self.saved = deque(maxlen=256)
        self.status_lock = Lock()
        self.closing = Event()
        self.worker = Thread(target=self._write, name='event-journal', daemon=True)
        self.worker.start()

    def evidence_saved(self, event_id):
        with self.status_lock:
            return not self.errors and event_id in self.saved

    def _error(self, message):
        with self.status_lock:
            self.errors.append(message)

    def _submit(self, event, evidence=None):
        try:
            self.queue.put_nowait((dict(event), evidence))
        except Full:
            self._error(f"{event['event_id']}: journal backlog full")
            return False
        return True

    def start(self, event, frame, boxes):
        # Feed frames are immutable after publication. Decoder and renderer use copies.
        return self._submit(event, (frame, boxes))

    def update(self, event):
        return self._submit(event)

    def diagnostic(self, number, snapshot):
        try:
            self.queue.put_nowait((None, (number, snapshot)))
        except Full:
            self._error('diagnostic dropped: journal backlog full')

    def _write(self):
        while not self.closing.is_set() or not self.queue.empty():
            try:
                event, evidence = self.queue.get(timeout=0.05)
            except Empty:
                continue
            if event is None:
                number, snapshot = evidence
                try:
                    atomic_bytes(self.path / f'diagnostic_{number:04d}.json',
                                 json.dumps(snapshot, indent=2).encode())
                except Exception as exc:
                    self._error(f'diagnostic write failed: {exc}')
                finally:
                    self.queue.task_done()
                continue
            event_id = event['event_id']
            folder = self.path / event_id
            metadata_path = folder / 'stop_event.json'
            event.update(session_id=self.session_id, clock='monotonic_seconds')
            try:
                if evidence is not None:
                    folder.mkdir(mode=0o700, exist_ok=False)
                    event.update(raw_image=None, annotated_image=None, evidence_error=None)
                    frame, boxes = evidence
                    try:
                        write_jpeg(folder / 'stop_raw.jpg', frame)
                        event['raw_image'] = 'stop_raw.jpg'
                        annotated = draw_preview(frame, {**event, 'state': event['final_state']},
                                                 boxes)
                        write_jpeg(folder / 'stop_annotated.jpg', annotated)
                        event['annotated_image'] = 'stop_annotated.jpg'
                    except Exception as exc:
                        event['evidence_error'] = str(exc)
                        self._error(f'{event_id}: {exc}')
                elif metadata_path.is_file():
                    event = {**json.loads(metadata_path.read_text()), **event}
                else:
                    raise RuntimeError('missing original event record')
                atomic_bytes(metadata_path, json.dumps(event, indent=2).encode())
                if evidence is not None and event['evidence_error'] is None:
                    with self.status_lock:
                        self.saved.append(event_id)
            except Exception as exc:
                self._error(f'{event_id}: {exc}')
            finally:
                self.queue.task_done()

    def close(self):
        self.closing.set()
        self.worker.join(timeout=2.0)
        if self.worker.is_alive():
            self._error('event writer did not finish')


def render(feed, status, now, last_seq, previous_capture=None, *, label='MOCK', video_only=False):
    """Draw boxes on their source image only and never roll the preview backward."""
    raw = feed.raw.get()
    result = feed.analyzed.get()
    phase, consecutive, note, _event_id = status
    fresh_input = raw is not None and 0 <= now - raw[1] <= FRAME_AGE and not feed.error
    packet = raw if fresh_input else None
    observation = None
    if result is not None and fresh_input and phase is not Phase.FAULT:
        observed_packet, detected, _end, _duration = result[2]
        if 0 <= now - observed_packet[1] <= FRAME_AGE:
            if observed_packet[0] >= last_seq:
                packet, observation = observed_packet, detected
            elif previous_capture is not None and now - previous_capture <= FRAME_AGE:
                # A raw fallback got ahead of inference. Give inference time
                # to catch up instead of advancing the raw cursor each tick.
                return last_seq, previous_capture, None, False
    if packet is None:
        seq, captured, image = last_seq, None, np.zeros((480, 640, 3), np.uint8)
    else:
        seq, captured, image = packet
    meta = {
        'count': observation.count if observation else '-',
        'consecutive': consecutive, 'required': 3,
        'detected': observation.detected if observation else '-',
        'state': f'{label} | {phase.value}',
    }
    image = draw_preview(image, None if video_only else meta,
                         observation.boxes if observation else ())
    if video_only:
        return seq, captured, image, observation is not None
    text = 'CAMERA UNAVAILABLE / STALE'
    if captured is not None:
        source = 'YOLO: matching frame' if observation is not None else 'RAW: no matching frame'
        text = f'LIVE | {source} | image age {(now - captured) * 1000:.0f} ms'
    cv2.putText(image, text, (6, image.shape[0] - 30), cv2.FONT_HERSHEY_SIMPLEX,
                0.47, (0, 210, 255), 1, cv2.LINE_AA)
    cv2.putText(image, (note or 'C completion and safety check | Q / Esc quit')[:95],
                (6, image.shape[0] - 10), cv2.FONT_HERSHEY_SIMPLEX,
                0.39, (0, 210, 255), 1, cv2.LINE_AA)
    return seq, captured, image, observation is not None


@dataclass(frozen=True)
class Options:
    seconds: float
    headless: bool
    enable_mock_resume: bool
    display_hz: int
    require_cycles: int = 0


def completed_evidence(journal, event_ids):
    if len(set(event_ids)) != len(event_ids):
        return False
    for event_id in event_ids:
        folder = journal.path / event_id
        try:
            record = json.loads((folder / 'stop_event.json').read_text())
            if (
                record['event_id'] != event_id
                or record['session_id'] != journal.session_id
                or record['final_state'] != Phase.RESUMED.value
                or record['resume_outcome'] != 'confirmed'
                or record['stop_confirmed_at'] is None or record['resume_confirmed_at'] is None
                or record['evidence_error'] is not None
                or not journal.evidence_saved(event_id)
                or not all(
                    record[key] == filename and (folder / filename).stat().st_size > 0
                    for key, filename in (
                        ('raw_image', 'stop_raw.jpg'), ('annotated_image', 'stop_annotated.jpg'),
                    )
                )
            ):
                return False
        except (OSError, KeyError, TypeError, ValueError):
            return False
    return True


def run_trial(options, open_source, detector, output, *, video_rate=None, domain=171):
    import rclpy
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.signals import SignalHandlerOptions

    # Caller must use the explicit localhost experiment domain. CLI ROS overrides
    # are disabled for all nodes. Never accept a service/topic name from CLI/YAML.
    if (
        domain not in (171, 173) or os.environ.get('ROS_DOMAIN_ID') != str(domain)
        or os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE') != 'LOCALHOST'
        or os.environ.get('ROS_STATIC_PEERS')
        or os.environ.get('ROS_DISCOVERY_SERVER')
    ):
        raise RuntimeError(f'requires trial domain {domain}, LOCALHOST discovery and no peers')
    if options.require_cycles < 0 or (options.require_cycles and not options.enable_mock_resume):
        raise ValueError('required cycles must be positive and require explicit mock resume')
    output = Path(output)
    output.mkdir(mode=0o700, parents=True, exist_ok=False)
    feed = Feed()
    journal = EventJournal(output / 'events')
    context = Context()
    executor = mock = control = None
    workers = []
    errors = []
    display = []
    drawn = 0
    exit_reason = 'duration elapsed'
    start = monotonic()
    cpu_start = process_time()
    name = 'Care Patrol | private mock trial'

    def spin():
        try:
            executor.spin()
        except Exception as exc:
            feed.error = f'ROS executor failed: {exc}'

    window_open = False
    try:
        rclpy.init(args=[], context=context, domain_id=domain,
                   signal_handler_options=SignalHandlerOptions.NO)
        mock = MockFollower(context)
        control = TrialControl(mock, feed, journal, enable_resume=options.enable_mock_resume)
        executor = SingleThreadedExecutor(context=context)
        executor.add_node(mock)
        executor.add_node(control)
        if not options.headless:
            cv2.namedWindow(name, cv2.WINDOW_NORMAL)
            window_open = True
            cv2.resizeWindow(name, 1280, 960)
        for target, arguments in (
            (feed.capture, (open_source, video_rate)),
            (feed.predict, (detector,)),
            (spin, ()),
        ):
            worker = Thread(target=target, args=arguments, daemon=True)
            worker.start()
            workers.append(worker)
        last_seq = 0
        previous_capture = None
        last_c = float('-inf')
        due = monotonic()
        while monotonic() - start < options.seconds:
            if options.require_cycles and len(control.completed) >= options.require_cycles:
                exit_reason = 'required cycles reached'
                break
            now = monotonic()
            if now >= due:
                due = now + 1.0 / options.display_hz
                seq, captured, image, matched = render(
                    feed, control.display, now, last_seq, previous_capture,
                )
                if image is not None:
                    if not options.headless:
                        cv2.imshow(name, image)
                    if captured is not None and seq > last_seq:
                        completed = monotonic()
                        display.append((completed, (completed - captured) * 1e3, matched))
                        last_seq = seq
                    previous_capture = captured
                    drawn += 1
            if options.headless:
                feed.stop.wait(0.01)
            else:
                key = cv2.waitKey(10) & 0xff
                if key in (ord('q'), 27) or cv2.getWindowProperty(name, cv2.WND_PROP_VISIBLE) < 1:
                    exit_reason = 'operator closed preview'
                    break
                if key == ord('c'):
                    status = control.display
                    pressed_at = monotonic()
                    if pressed_at - last_c > 0.65 and status[0] is Phase.STOPPED:
                        feed.complete.put(status[3])
                    last_c = pressed_at
    except KeyboardInterrupt:
        exit_reason = 'keyboard interrupt'
    except Exception as exc:
        errors.append(f'{type(exc).__name__}: {exc}')
    finally:
        if control is not None:
            control.shutdown_requested.set()
        feed.stop.set()
        if control is not None and len(workers) == 3:
            if not control.shutdown_settled.wait(
                timeout=control.response_timeout + control.confirmation_timeout + 0.5
            ):
                errors.append('ROS shutdown could not settle; mock stop unconfirmed')
        if executor is not None:
            executor.shutdown(timeout_sec=2.0)
        for worker in workers:
            worker.join(timeout=2.0)
            if worker.is_alive():
                errors.append(f'worker did not exit: {worker.name}')
        if control is not None:
            if control.event is not None and control.phase is not Phase.FAULT:
                control.mock.permit = None
                control.event['reason'] = 'trial ended before cycle completion'
                journal.update(control.event)
            control.destroy_node()
        if mock is not None:
            mock.destroy_node()
        if context.ok():
            context.shutdown()
        journal.close()
        if window_open:
            cv2.destroyAllWindows()

    elapsed = monotonic() - start
    inference = list(feed.inference)
    steady = inference[1:]
    requests = mock.requests if mock is not None else []
    stopped = control.stops_confirmed if control is not None else 0
    cycles = control.completed if control is not None else []
    errors += ([feed.error] if feed.error else []) + list(journal.errors)
    fault = control.note if control is not None and control.phase is Phase.FAULT else None
    required = options.require_cycles
    passed = None
    if required:
        passed = (
            exit_reason == 'required cycles reached'
            and stopped == len(cycles) == required
            and requests == [True, False] * required
            and completed_evidence(journal, cycles) and not errors and not fault
        )
    result = {
        'mock_only': True, 'video_source': video_rate is not None,
        'exit_reason': exit_reason, 'required_cycles': required, 'integration_passed': passed,
        'stops_confirmed': stopped, 'resumes_confirmed': len(cycles),
        'headless': options.headless, 'elapsed_sec': elapsed,
        'capture_fps': rate(list(feed.capture_times)),
        'inference_fps_steady': rate([item[0] for item in steady]),
        'first_inference_ms': inference[0][1] if inference else None,
        'steady_inference_samples': len(steady),
        'inference_ms_steady': stats([item[1] for item in steady]),
        'input_age_ms_steady': stats([item[2] for item in steady]),
        'rendered_unique_frames_fps': rate([item[0] for item in display]),
        'display_fps': None if options.headless else rate([item[0] for item in display]),
        'render_or_imshow_age_ms': stats([item[1] for item in display]),
        'matching_inference_pct': 100 * sum(item[2] for item in display) / len(display)
        if display else None,
        'draw_calls': drawn, 'cpu_cores': (process_time() - cpu_start) / elapsed,
        'unique_render_samples': len(display),
        'peak_rss_kib': resource.getrusage(resource.RUSAGE_SELF).ru_maxrss,
        'requests': requests,
        'saved_event_count': len(journal.saved),
        'state': control.phase.value if control is not None else None,
        'diagnostic_count': control.diagnostic_count if control is not None else 0,
        'fault': fault, 'errors': errors,
    }
    atomic_bytes(output / 'summary.json', json.dumps(result, indent=2).encode())
    print(json.dumps(result, indent=2), flush=True)
    return 1 if errors or fault or passed is False else 0


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    inputs = parser.add_mutually_exclusive_group(required=True)
    inputs.add_argument('--camera')
    inputs.add_argument('--video', type=Path)
    parser.add_argument('--model', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--seconds', type=float, default=60.0)
    parser.add_argument('--headless', action='store_true')
    parser.add_argument('--enable-mock-resume', action='store_true')
    parser.add_argument('--require-cycles', type=int, default=0)
    parser.add_argument('--display-hz', type=int, choices=range(1, 6), default=5)
    args = parser.parse_args()
    if args.require_cycles < 0 or (args.require_cycles and not args.enable_mock_resume):
        parser.error('--require-cycles requires --enable-mock-resume and a positive count')
    if not math.isfinite(args.seconds) or not 0 < args.seconds <= 600:
        parser.error('seconds must be in (0, 600]')
    if not args.model.is_file() or (args.video and not args.video.is_file()):
        parser.error('provide local model and video files')
    if args.output.resolve().is_relative_to(Path(__file__).resolve().parents[1]):
        parser.error('save trial evidence outside the repository')
    os.umask(0o077)
    cv2.setNumThreads(1)
    import torch
    torch.set_num_threads(2)
    torch.set_num_interop_threads(1)
    detector = YoloPersonDetector(str(args.model), 0.5, 640)

    def open_source():
        return OpenCvFrameSource(
            input_mode='video' if args.video else 'camera',
            video_path=str(args.video or ''), camera_device=args.camera or '',
            allow_direct_camera=bool(args.camera), refuse_if_camera_v7_running=True,
            camera_lock_path='/tmp/care_patrol_c920.lock', camera_width=640,
            camera_height=480, camera_fps=30.0,
        )

    options = Options(args.seconds, args.headless, args.enable_mock_resume,
                      args.display_hz, args.require_cycles)
    return run_trial(options, open_source, detector, args.output,
                     video_rate=30.0 if args.video else None)


if __name__ == '__main__':
    raise SystemExit(main())
