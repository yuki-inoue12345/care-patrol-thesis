"""Camera and supervisor UI for the isolated, Renya-based Follower."""

import argparse
from collections import deque
import json
import os
import select
from pathlib import Path
import sys
from threading import Thread
from time import monotonic
from types import SimpleNamespace
from uuid import uuid4

from care_patrol.person_preview import atomic_bytes
from care_patrol.person_stop_guard import OpenCvFrameSource, YoloPersonDetector
from care_patrol.thesis_protocol import (
    decode, encode, FRAME_AGE, fresh, require_isolated, require_supervised, SAMPLES,
)
from care_patrol_follower_display import describe, FollowerDisplay, TARGET_CYCLES, WINDOW_SIZE
from care_patrol_guard_live_trial import EventJournal, Feed, render
import cv2
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String


class Camera(Node):
    """Publish bounded vision observations and scoped supervisor completion."""

    def __init__(self, namespace, feed, journal, *, supervised=False):
        self.supervised = supervised
        self.real_audit = False
        if supervised:
            require_supervised(namespace)
            from care_patrol.thesis_follower import SUPERVISED_RELEASE_REVIEWED
            if not SUPERVISED_RELEASE_REVIEWED:
                raise RuntimeError('real deployment review not completed; no hardware node created')
        else:
            require_isolated(namespace)
        super().__init__('patrol_camera', namespace=namespace, use_global_arguments=False)
        self.corridor = None
        self.feed = feed
        self.journal = journal
        self.camera = uuid4().hex
        self.status = {}
        self.status_at = monotonic()
        self.generation = None
        self.last_seq = 0
        self.candidates = deque(maxlen=4)
        self.clear_frames = deque(maxlen=4)
        self.pause_client = self.pause_pending = None
        self.manual_used = False
        self.record = None
        self.failure = ''
        self.pending = None
        self.feedback = ''
        self.input = self.create_publisher(String, 'person/input', 10)
        self.create_subscription(String, 'person/status', self._status, 10)

    def _status(self, message):
        status = decode(message)
        generation = status.get('generation')
        if (not generation or not fresh(status.get('sent'), FRAME_AGE)
                or status.get('trial_mode') != ('supervised' if self.supervised else 'mock')):
            return
        if self.generation is not None and self.generation != generation:
            self.failure = 'Follower restarted; restart the isolated trial'
            return
        self.generation = generation
        self.status_at = monotonic()
        self.status = status
        ack = status.get('completion_ack')
        if self.pending and ack and ack['attempt'] == self.pending[0]:
            result = ack['result']
            self.pending = None
            self.feedback = describe(result)
            if result != 'accepted':
                self.feedback = 'Follower受付不可  ' + self.feedback
            self.get_logger().info(f'completion result: {result}')
        event = status['event']
        timing = status.get('timing', {})
        phase = 'operator_ended' if status.get('operator_ended') else status['phase']
        if self.record is not None:
            next_state = 'resume_accepted' if phase == 'running' else phase
            updated = {**self.record, 'final_state': next_state}
            if timing.get('event_id') == self.record['event_id']:
                updated['timing'] = timing
            if updated != self.record:
                self.journal.update(updated)
            self.record = updated if self.record['event_id'] == event else None
        if event and self.record is None:
            manual = event.startswith('manual_')
            if manual:
                self.manual_used = True
            frames = self.clear_frames if manual else self.candidates
            candidate = next((item for item in frames if item[0] == event), None)
            if candidate is None:
                self.fail('matching detection frame for the event is unavailable')
                return
            _, image, observation, capture = candidate
            self.record = {
                'event_id': event, 'final_state': phase,
                'follower_generation': self.generation, 'waypoint_index': status['index'],
                'detection_capture_monotonic': capture, 'detected': not manual,
                'source': 'manual' if manual else 'person',
                'count': observation.count, 'consecutive': 1 if getattr(self, 'corridor', None) else SAMPLES,
                'required': 1 if getattr(self, 'corridor', None) else SAMPLES,
            }
            if timing.get('event_id') == event:
                self.record['timing'] = timing
            if not self.journal.start(self.record, image, observation.boxes):
                self.fail('could not enqueue evidence')

    def _send(self, kind, **fields):
        if self.input is not None and self.generation:
            self.input.publish(encode(
                kind=kind, generation=self.generation, camera=self.camera,
                sent=monotonic(), **fields,
            ))

    def fail(self, reason):
        if getattr(self, 'corridor', None):
            self.corridor.audio.cancel.set()
        self.failure = self.failure or reason
        self._send('fault', reason=self.failure)

    def step(self, *, started):
        now = monotonic()
        if self.pending and now >= self.pending[1]:
            self.pending = None
            self.feedback = describe('ack_timeout')
        raw = self.feed.raw.get()
        if self.feed.error or self.journal.errors:
            self.fail(self.feed.error or f'evidence writer failed: {self.journal.errors[-1]}')
        elif self.generation and now - self.status_at > 1.0:
            self.fail('Follower status timed out')
        elif now - started > 3.0 and (raw is None or not fresh(raw[1], 1.0, now)):
            self.fail('camera frame progress timed out')
        if self.failure or self.generation is None:
            return
        # Native person_area ACK is scoped to this exact new session. Wait
        # until the matching event evidence is written, then repeat harmlessly
        # until Follower confirms receipt. No legacy Camera A/B Bool traffic.
        status = self.status
        if (status.get('phase') in ('held', 'vision_wait') and status.get('event')
                and not status.get('area_ack') and type(status.get('area_session')) is int
                and self.journal.evidence_saved(status['event'])):
            self._send('arrival_ack', event=status['event'], session=status['area_session'])
        result = self.feed.analyzed.get()
        if result is not None and result[0] > self.last_seq:
            self._publish_observation(result, now)
        if getattr(self, 'corridor', None):
            self.corridor.tick(status, monotonic())
            if self.corridor.pending_resume_request() and not self.pending:
                self.complete()

    def _publish_observation(self, result, now):
        seq, _, (packet, observation, _, _) = result
        self.last_seq = seq
        _, capture, image = packet
        event = f'{self.camera}_{seq}'
        detected = bool(observation.detected or observation.count)
        if detected and fresh(capture, FRAME_AGE, now):
            self.candidates.append((event, image, observation, capture))
        elif not detected and fresh(capture, FRAME_AGE, now) and self.status.get('manual_hold'):
            self.clear_frames.append(('manual_' + event, image, observation, capture))
        extra = {}
        if getattr(self, 'corridor', None):
            extra['corridor'] = self.corridor.observe(event, capture, image, observation, now, self.status)
        self._send('observation', event=event, sequence=seq, present=detected, capture=capture, **extra)

    def completion_blocker(self, latest, now):
        if getattr(self, 'corridor', None) and self.corridor.audio.resume_blocked():
            return 'fault'
        if self.real_audit:
            return 'independent_stop_unverified'
        status = self.status
        if self.failure or status.get('phase') == 'fault':
            return 'fault'
        if not fresh(status.get('sent'), FRAME_AGE, now):
            return 'status_wait'
        if self.pending:
            return 'ack_wait'
        if status['phase'] != 'held':
            return status['phase']
        if not status['event'] or not status['window']:
            return 'no_event'
        if status.get('manual_hold'):
            return 'manual_hold'
        if (
            latest is None or latest[0] < self.last_seq
            or not fresh(latest[2][0][1], FRAME_AGE, now)
        ):
            return 'stale_inference'
        if latest[2][1].detected or latest[2][1].count:
            return 'person_visible'
        if status.get('absent', 0) < SAMPLES:
            return 'absence'
        if not self.journal.evidence_saved(status['event']):
            return 'saving'
        if getattr(self, 'corridor', None) and not self.corridor.completion_allowed(status):
            return 'notification_wait'
        return status.get('completion_blocker')

    def request_hold(self, pause):
        from std_srvs.srv import SetBool
        if (not self.supervised or self.real_audit or self.failure or self.pending or self.pause_pending
                or not fresh(self.status.get('sent'), FRAME_AGE)
                or self.status.get('phase') != ('running' if pause else 'held')
                or self.status.get('manual_hold') is not (not pause)):
            return False
        if self.pause_client is None:
            self.pause_client = self.create_client(SetBool, '/care_patrol_follower/set_paused')
        if not self.pause_client.service_is_ready():
            return False
        self.manual_used = True
        self.pause_pending = self.pause_client.call_async(SetBool.Request(data=pause))
        self.pause_deadline = monotonic() + 2.
        return True

    def operator_status(self, now):
        if self.pause_pending:
            if self.pause_pending.done():
                response = self.pause_pending.result()
                self.pause_pending = None
                print('手動操作受付' if response.success else '手動操作拒否: ' + response.message, flush=True)
            elif now > self.pause_deadline:
                self.fail('manual pause service response timeout')
        latest = self.feed.analyzed.get()
        present = None
        if latest is not None and fresh(latest[2][0][1], FRAME_AGE, now):
            obs = latest[2][1]
            present = bool(obs.detected or obs.count)
        current = fresh(self.status.get('sent'), FRAME_AGE, now)
        return dict(phase=self.status.get('phase') if current else None, index=self.status.get('index'),
                    manual=self.status.get('manual_hold'), present=present, sent=now,
                    pending=bool(self.pause_pending or self.pending),
                    corridor=self.corridor.display() if getattr(self, 'corridor', None) else '',
                    ready=self.completion_blocker(latest, now) is None)

    def complete(self):
        """Submit C against one snapshot and display the eventual Follower result."""
        now = monotonic()
        latest = self.feed.analyzed.get()
        reason = self.completion_blocker(latest, now)
        if reason:
            self.feedback = '受付不可  ' + describe(reason)
            self.get_logger().info(f'completion not sent: {reason}')
            return reason
        # The same thread sends the new observation before completion on the
        # reliable topic. Follower still validates freshness and sequence.
        if latest[0] > self.last_seq:
            self._publish_observation(latest, now)
        attempt = uuid4().hex
        self.pending = (attempt, now + 1.0)
        self._send(
            'complete', event=self.status['event'], window=self.status['window'],
            sequence=latest[0], session=self.status['area_session'], attempt=attempt,
        )
        self.feedback = describe('ack_wait')
        return 'sent'

    def end_by_operator(self):
        if self.real_audit:
            return False
        self._send('operator_exit')
        until = monotonic() + FRAME_AGE
        while rclpy.ok() and not self.status.get('operator_ended') and monotonic() < until:
            rclpy.spin_once(self, timeout_sec=0.02)
        return bool(self.status.get('operator_ended'))

    def summary(self, reason, acknowledged=False):
        stops = self.status.get('stops_confirmed', 0)
        resumes = self.status.get('resumes_confirmed', 0)
        return {
            'trial_mode': 'supervised' if self.supervised else 'mock',
            'end_reason': reason, 'operator_exit_acknowledged': acknowledged,
            'target_cycles': TARGET_CYCLES,
            'stops_confirmed': stops, 'resumes_confirmed': resumes,
            'manual_control_used': self.manual_used,
            'trial_passed': not self.manual_used and stops >= TARGET_CYCLES and resumes >= TARGET_CYCLES,
            'last_phase': self.status.get('phase', 'waiting'),
            'fault_reason': self.failure or (
                self.status.get('reason') if self.status.get('phase') == 'fault'
                and not self.status.get('operator_ended') else None
            ),
        }


def terminal_message(phase, stops, resumes):
    labels = {
        'waiting': '起動準備中',
        'running': '巡回中・人物を検知すると停止します',
        'stopping': '人物検知・停止確認中',
        'held': '停止確認済み。人物がいなくなったら C + Enter（再開条件を照合します）',
        'vision_wait': '停止保持中・推論の回復待ち',
        'resuming': '再開処理中',
        'fault': '異常終了・現場で停止状態を確認してください',
    }
    return f"{labels.get(phase, '状態確認中: '+str(phase))} | 停止 {stops}回 / 再開 {resumes}回 | Q + Enter: 終了"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--namespace', required=True)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument('--camera')
    source.add_argument('--video', type=Path)
    parser.add_argument('--model', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    ui = parser.add_mutually_exclusive_group()
    ui.add_argument('--headless', action='store_true')
    ui.add_argument('--terminal', action='store_true',
                    help='interactive terminal: C + Enter / Q + Enter; supervised release review required')
    parser.add_argument(
        '--font', type=Path, help='Japanese TrueType/OpenType font for the preview',
    )
    parser.add_argument('--trial', choices=('mock', 'supervised'), default='mock')
    parser.add_argument('--corridor-config')
    parser.add_argument('--selection-json')
    args = parser.parse_args()
    if args.corridor_config:
        if args.trial != 'supervised':
            parser.error('corridor requires supervised release')
        from corridor.bridge import config_with_selection, connect
        cfg = config_with_selection(args.corridor_config, args.selection_json)
    supervised = args.trial == 'supervised'
    if args.terminal and not sys.stdin.isatty():
        parser.error("--terminal requires an interactive terminal")
    if supervised:
        require_supervised(args.namespace)
        from care_patrol.thesis_follower import SUPERVISED_RELEASE_REVIEWED
        if not SUPERVISED_RELEASE_REVIEWED:
            parser.error('real deployment review not completed')
        if args.video or args.headless:
            parser.error('supervised trial requires live camera and interactive GUI or terminal')
    else:
        require_isolated(args.namespace)
    if not args.model.is_file() or (args.video and not args.video.is_file()):
        parser.error('provide local model and video files')
    if args.output.resolve().is_relative_to(Path(__file__).resolve().parents[1]):
        parser.error('choose an evidence directory outside the repository')
    os.umask(0o077)
    cv2.setNumThreads(1)
    import torch
    torch.set_num_threads(3)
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

    try:
        overlay = None if args.headless or args.terminal else FollowerDisplay(args.font)
    except OSError as exc:
        parser.error(str(exc))

    feed, journal = Feed(), EventJournal(args.output)
    camera = None
    workers = []
    failed = False
    started = next_draw = monotonic()
    seq, captured = 0, None
    label = 'Care Patrol | supervised' if supervised else 'Care Patrol | isolated Nav2 trial'
    video = None
    end_reason = 'ros_shutdown'
    exit_acknowledged = False
    report = {}
    preview_logged = False
    trace = deque(maxlen=512)
    terminal_state = None
    next_status = 0.
    last_tick = monotonic()
    last_sent = 0
    try:
        rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.SIGTERM)
        camera = Camera(args.namespace, feed, journal, supervised=supervised)
        if args.corridor_config:
            camera.corridor = connect(camera, args.output, cfg)
        workers = [
            Thread(target=feed.capture, args=(open_source, 30.0 if args.video else None),
                   daemon=True),
            Thread(target=feed.predict, args=(detector,), daemon=True),
        ]
        for worker in workers:
            worker.start()
        if overlay is not None:
            cv2.namedWindow(label, cv2.WINDOW_NORMAL | cv2.WINDOW_GUI_NORMAL)
            cv2.resizeWindow(label, *WINDOW_SIZE)
        while rclpy.ok():
            tick = monotonic()
            gap_ms = (tick - last_tick) * 1000
            last_tick = tick
            rclpy.spin_once(camera, timeout_sec=0.02)
            spun = monotonic()
            if not failed:
                camera.step(started=started)
                stepped = monotonic()
                if args.terminal:
                    latest = feed.analyzed.get()
                    trace.append({
                        't': stepped, 'loop_gap_ms': round(gap_ms, 3),
                        'spin_ms': round((spun-tick)*1000, 3),
                        'step_ms': round((stepped-spun)*1000, 3),
                        'sent_seq': camera.last_seq,
                        'observation_attempted': camera.last_seq != last_sent,
                        'inference_seq': latest[0] if latest else None,
                        'image_age_ms': round((stepped-latest[2][0][1])*1000, 3) if latest else None,
                        'phase': camera.status.get('phase'),
                    })
                    last_sent = camera.last_seq
                if camera.failure or camera.status.get('phase') == 'fault':
                    failed = True
                    feed.stop.set()
                    camera.get_logger().error(camera.failure or camera.status['reason'])
                    if args.terminal:
                        print('異常終了: ' + describe(camera.failure or camera.status['reason'])
                              + '。現場で停止状態を確認してください。', flush=True)
                    if overlay is None:
                        end_reason = 'fault'
                        break
            now = monotonic()
            if args.terminal:
                if supervised and now >= next_status:
                    print('CARE_STATE=' + json.dumps(camera.operator_status(now)), flush=True)
                    next_status = now + .2
                status = camera.status
                state = (status.get('phase', 'waiting'),
                         status.get('stops_confirmed', 0), status.get('resumes_confirmed', 0))
                if state != terminal_state:
                    terminal_state = state
                    print(terminal_message(*state), flush=True)
                if select.select([sys.stdin], [], [], 0)[0]:
                    data = os.read(sys.stdin.fileno(), 4096)
                    command = data.decode(errors='replace').strip().lower()
                    if command in ('p', 'r') and supervised:
                        if not camera.request_hold(command == 'p'):
                            print('手動操作不可', flush=True)
                    elif command == 'c':
                        result = camera.complete()
                        print('再開要求を送信しました（受付結果待ち）' if result == 'sent'
                              else '再開不可: ' + describe(result), flush=True)
                    elif command == 'q' or not data:
                        end_reason = 'fault' if failed else 'operator_exit'
                        break
            if overlay is not None and now >= next_draw:
                next_draw = now + 0.2
                status = camera.status
                display = (SimpleNamespace(value=status.get('phase', 'waiting')),
                           status.get('absent', 0), '', status.get('event'))
                seq, captured, image, _ = render(
                    feed, display, now, seq, captured, video_only=True,
                )
                if image is not None:
                    video = image
                cv2.imshow(label, overlay.draw(video, captured, camera, now))
                key = cv2.waitKey(1) & 0xff
                if not preview_logged:
                    try:
                        _, _, width, height = cv2.getWindowImageRect(label)
                        camera.get_logger().info(f'initial preview viewport: {width}x{height}')
                    except cv2.error:
                        camera.get_logger().debug('preview viewport size unavailable')
                    preview_logged = True
                if key in (ord('c'), ord('C')):
                    camera.complete()
                try:
                    closed = cv2.getWindowProperty(label, cv2.WND_PROP_VISIBLE) < 1
                except cv2.error:
                    closed = True
                if key in (ord('q'), ord('Q'), 27) or closed:
                    end_reason = 'fault' if failed else 'operator_exit'
                    break
    except KeyboardInterrupt:
        end_reason = 'fault' if failed else 'operator_exit'
    except ExternalShutdownException:
        end_reason = 'ros_shutdown'
    finally:
        try:
            if camera is not None:
                try:
                    if end_reason == 'operator_exit' and rclpy.ok():
                        exit_acknowledged = camera.end_by_operator()
                    report = camera.summary(end_reason, exit_acknowledged)
                finally:
                    if camera.corridor:
                        camera.corridor.close()
                    camera.destroy_node()
        finally:
            rclpy.try_shutdown()
            feed.stop.set()
            for worker in workers:
                if worker.ident is not None:
                    worker.join(timeout=2)
                    failed |= worker.is_alive()
            journal.close()
            if overlay is not None:
                cv2.destroyAllWindows()
        if report:
            report['cleanup_failed'] = bool(journal.errors or any(w.is_alive() for w in workers))
            summary = json.dumps(report, ensure_ascii=False, indent=2)
            print(summary, flush=True)
            try:
                atomic_bytes(journal.path / 'trial_summary.json', (summary + '\n').encode())
                if args.terminal:
                    atomic_bytes(journal.path / 'timing.json', json.dumps({
                        'control_trace': list(trace),
                        'inference': list(feed.inference),
                        'feed_error': feed.error,
                    }, indent=2).encode())
            except OSError as exc:
                print(f'試験集計を保存できませんでした: {exc}', file=sys.stderr, flush=True)
                failed = True
    return 2 if failed or journal.errors else 0


if __name__ == '__main__':
    raise SystemExit(main())
