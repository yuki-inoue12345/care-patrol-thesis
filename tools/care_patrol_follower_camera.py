"""Camera and supervisor UI for the isolated, Renya-based Follower."""

import argparse
from collections import deque
import os
from pathlib import Path
from threading import Thread
from time import monotonic
from types import SimpleNamespace
from uuid import uuid4

from care_patrol.person_stop_guard import OpenCvFrameSource, YoloPersonDetector
from care_patrol.thesis_protocol import decode, encode, FRAME_AGE, fresh, require_isolated, SAMPLES
from care_patrol_guard_live_trial import EventJournal, Feed, render
import cv2
import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class Camera(Node):
    """Publish bounded vision observations and scoped supervisor completion."""

    def __init__(self, namespace, feed, journal):
        require_isolated(namespace)
        super().__init__('patrol_camera', namespace=namespace, use_global_arguments=False)
        self.feed = feed
        self.journal = journal
        self.camera = uuid4().hex
        self.status = {}
        self.status_at = monotonic()
        self.generation = None
        self.last_seq = 0
        self.candidates = deque(maxlen=4)
        self.record = None
        self.failure = ''
        self.input = self.create_publisher(String, 'person/input', 10)
        self.create_subscription(String, 'person/status', self._status, 10)

    def _status(self, message):
        status = decode(message)
        generation = status.get('generation')
        if not generation or not fresh(status.get('sent'), FRAME_AGE):
            return
        if self.generation is not None and self.generation != generation:
            self.failure = 'Follower restarted; restart the isolated trial'
            return
        self.generation = generation
        self.status_at = monotonic()
        self.status = status
        event = status['event']
        if self.record is not None and self.record['event_id'] != event:
            final_state = 'resume_accepted' if status['phase'] == 'running' else status['phase']
            self.journal.update({**self.record, 'final_state': final_state})
            self.record = None
        if event and self.record is None:
            candidate = next((item for item in self.candidates if item[0] == event), None)
            if candidate is None:
                self.fail('matching detection frame for the event is unavailable')
                return
            _, image, observation, capture = candidate
            self.record = {
                'event_id': event, 'final_state': status['phase'],
                'follower_generation': self.generation, 'waypoint_index': status['index'],
                'detection_capture_monotonic': capture, 'detected': True,
                'count': observation.count, 'consecutive': SAMPLES, 'required': SAMPLES,
            }
            if not self.journal.start(self.record, image, observation.boxes):
                self.fail('could not enqueue evidence')
        elif self.record is not None and self.record['final_state'] != status['phase']:
            self.record['final_state'] = status['phase']
            self.journal.update(self.record)

    def _send(self, kind, **fields):
        if self.generation:
            self.input.publish(encode(
                kind=kind, generation=self.generation, camera=self.camera,
                sent=monotonic(), **fields,
            ))

    def fail(self, reason):
        self.failure = self.failure or reason
        self._send('fault', reason=self.failure)

    def step(self, *, started):
        now = monotonic()
        raw = self.feed.raw.get()
        if self.feed.error or self.journal.errors:
            self.fail(self.feed.error or f'evidence writer failed: {self.journal.errors[-1]}')
        elif self.generation and now - self.status_at > 1.0:
            self.fail('Follower status timed out')
        elif now - started > 3.0 and (raw is None or not fresh(raw[1], 1.0, now)):
            self.fail('camera frame progress timed out')
        if self.failure or self.generation is None:
            return
        result = self.feed.analyzed.get()
        if result is None or result[0] == self.last_seq:
            return
        seq, _, (packet, observation, _, _) = result
        self.last_seq = seq
        _, capture, image = packet
        event = f'{self.camera}_{seq}'
        detected = bool(observation.detected or observation.count)
        if detected and fresh(capture, FRAME_AGE, now):
            self.candidates.append((event, image, observation, capture))
        self._send('observation', event=event, sequence=seq, present=detected, capture=capture)

    def complete(self):
        """Forward C once for the exact window and observation shown by Follower."""
        event = self.status.get('event')
        latest = self.feed.analyzed.get()
        if (
            self.failure or not event or self.status.get('phase') != 'held'
            or self.status.get('absent', 0) < SAMPLES or latest is None
            or latest[0] != self.last_seq or latest[2][1].detected or latest[2][1].count
            or not fresh(latest[2][0][1], FRAME_AGE)
            or not self.journal.evidence_saved(event)
        ):
            return
        self._send(
            'complete', event=event, window=self.status['window'],
            sequence=self.last_seq,
        )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--namespace', required=True)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument('--camera')
    source.add_argument('--video', type=Path)
    parser.add_argument('--model', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--headless', action='store_true')
    args = parser.parse_args()
    require_isolated(args.namespace)
    if not args.model.is_file() or (args.video and not args.video.is_file()):
        parser.error('provide local model and video files')
    if args.output.resolve().is_relative_to(Path(__file__).resolve().parents[1]):
        parser.error('choose an evidence directory outside the repository')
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

    feed, journal = Feed(), EventJournal(args.output)
    camera = None
    workers = []
    failed = False
    started = next_draw = monotonic()
    seq, captured = 0, None
    label = 'Care Patrol | isolated Nav2 trial'
    try:
        rclpy.init(args=[])
        camera = Camera(args.namespace, feed, journal)
        workers = [
            Thread(target=feed.capture, args=(open_source, 30.0 if args.video else None),
                   daemon=True),
            Thread(target=feed.predict, args=(detector,), daemon=True),
        ]
        for worker in workers:
            worker.start()
        if not args.headless:
            cv2.namedWindow(label, cv2.WINDOW_NORMAL)
        while rclpy.ok():
            rclpy.spin_once(camera, timeout_sec=0.02)
            camera.step(started=started)
            now = monotonic()
            if camera.failure or camera.status.get('phase') == 'fault':
                failed = True
                camera.get_logger().error(camera.failure or camera.status['reason'])
                break
            if not args.headless and now >= next_draw:
                next_draw = now + 0.2
                status = camera.status
                display = (SimpleNamespace(value=status.get('phase', 'waiting')),
                           status.get('absent', 0), status.get('reason', ''), status.get('event'))
                new_seq, new_capture, image, _ = render(
                    feed, display, now, seq, captured, label='ISOLATED',
                )
                if image is not None:
                    if new_seq != seq or new_capture is None and captured is not None:
                        cv2.imshow(label, image)
                    seq, captured = new_seq, new_capture
                key = cv2.waitKey(1) & 0xff
                if key in (ord('c'), ord('C')):
                    camera.complete()
                elif key in (ord('q'), ord('Q'), 27) or cv2.getWindowProperty(
                    label, cv2.WND_PROP_VISIBLE,
                ) < 1:
                    break
    except KeyboardInterrupt:
        pass
    finally:
        if camera is not None:
            if rclpy.ok():
                camera.fail('camera or supervisor UI exited')
            camera.destroy_node()
        rclpy.try_shutdown()
        feed.stop.set()
        for worker in workers:
            if worker.ident is not None:
                worker.join(timeout=2)
                failed |= worker.is_alive()
        journal.close()
        if not args.headless:
            cv2.destroyAllWindows()
    return 2 if failed or journal.errors else 0


if __name__ == '__main__':
    raise SystemExit(main())
