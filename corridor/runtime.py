"""Corridor policy, tracking, uniform judging, non-blocking audio, and staff notification."""
from collections import OrderedDict, deque
import json
from pathlib import Path
import queue
import threading
import time

import cv2
import numpy as np
import psutil

from vision_lab import assessment as a, local_vlm

from .interaction import Encounter
from .notify import HttpResumePoller, HttpStaffNotifier, HttpStatusPublisher, NotificationManager, build_staff_notification
from .policy import decide, limit, projection, proven, stop_geometry, TemporaryLossGuard


def apply_staff_notification_gamma(image, *, gamma=0.50, dark_l_threshold=55.0):
    """Apply gamma brightness enhancement ONLY to dark staff-facing preview images."""
    if image is None or getattr(image, 'size', 0) == 0:
        return image
    lab = cv2.cvtColor(image, cv2.COLOR_BGR2LAB)
    mean_l = float(lab[:, :, 0].mean())
    if mean_l >= float(dark_l_threshold):
        return image
    inv_g = float(gamma)
    lut = np.array([min(255, max(0, int(round(((i / 255.0) ** inv_g) * 255.0)))) for i in range(256)], dtype=np.uint8)
    return cv2.LUT(image, lut)


class Runtime:
    def __init__(self, root, cfg, infer=local_vlm.infer, *, notifier=None, resume_poller=None, status_publisher=None, clock=time.monotonic):
        self.root = Path(root) / 'corridor'
        self.root.mkdir(mode=0o700, parents=True, exist_ok=True)
        self.cfg, self.infer = cfg, infer
        self.clock = clock
        self.uniform_mode = cfg.get('uniform_mode', 'adaptive_v8')
        self.resume_wait_s = float(cfg.get('resume_wait_s', 60.0))
        # Optional spatial radius is OFF (None) by default: no unverified distance cutoff is assumed.
        self.same_person_radius_m = (
            float(cfg['same_person_radius_m']) if cfg.get('same_person_radius_m') is not None else None
        )
        self.patrol_cycle = 0
        self.geometry = stop_geometry(cfg)
        self.threshold = limit(cfg)
        # Same JSON array as vision_lab.gui.Lab.store(). Never rewrite the registry.
        registry = Path(cfg.get('uniforms') or a.STORE).expanduser()
        if not registry.is_absolute():
            raise ValueError('服装登録には絶対パスを指定してください')
        self.rows = a.load(registry)
        self.lock = threading.Lock()
        self.loss_guard = TemporaryLossGuard(max_hold_s=float(cfg.get('max_hold_s', 1.5)))
        import os as _os
        _ext_mode = _os.environ.get('CARE_EXTERNAL_MODE', '').strip().lower() in ('1', 'true', 'yes')
        _env_notify_url = _os.environ.get('CARE_NOTIFY_URL', '').strip() if _ext_mode else ''
        _eff_notify_url = _env_notify_url or cfg.get('notify_url')
        _eff_resume_url = _env_notify_url or cfg.get('resume_poll_url') or _eff_notify_url
        _eff_status_url = _env_notify_url or cfg.get('status_url') or _eff_notify_url
        _eff_auth_token = None if _ext_mode else cfg.get('notify_auth_token')
        if notifier is None:
            transport = HttpStaffNotifier(
                _eff_notify_url,
                timeout_s=float(cfg.get('notify_timeout_s', 5.0)),
                auth_token=_eff_auth_token,
            )
        else:
            transport = notifier
        self.notifier = NotificationManager(
            transport,
            clock=self.clock,
            retry_interval_s=float(cfg.get('notify_retry_interval_s', 5.0)),
            max_retries=int(cfg.get('notify_max_retries', 5)),
            max_queue=int(cfg.get('notify_max_queue', 16)),
            max_priority_queue=cfg.get('notify_max_priority_queue'),
            max_normal_queue=cfg.get('notify_max_normal_queue'),
            retention_days=int(cfg.get('notify_retention_days', 7)),
            spool_dir=self.root,
            log=self.log,
        )
        if resume_poller is not None:
            self.resume_poller = resume_poller
        elif _eff_notify_url:
            self.resume_poller = HttpResumePoller(
                _eff_resume_url,
                auth_token=_eff_auth_token,
                timeout_s=float(cfg.get('resume_poll_timeout_s', 1.5)),
                poll_interval_s=float(cfg.get('resume_poll_interval_s', 2.0)),
                failed_ack_retry_interval_s=float(cfg.get('failed_ack_retry_interval_s', 15.0)),
                max_failed_ack_cycles=int(cfg.get('max_failed_ack_cycles', 6)),
                clock=self.clock,
                log=self.log,
            )
        else:
            self.resume_poller = None
        if status_publisher is not None:
            self.status_publisher = status_publisher
        elif _eff_notify_url and cfg.get('enable_status_publish', True):
            self.status_publisher = HttpStatusPublisher(
                _eff_status_url,
                auth_token=_eff_auth_token,
                timeout_s=float(cfg.get('status_publish_timeout_s', 1.5)),
                publish_interval_s=float(cfg.get('status_publish_interval_s', 5.0)),
                clock=self.clock,
                log=self.log,
            )
        else:
            self.status_publisher = None
        audio_cfg = dict(cfg.get('audio', {}))
        if 'block_resume_on_audio_error' in cfg and 'block_resume_on_audio_error' not in audio_cfg:
            audio_cfg['block_resume_on_audio_error'] = cfg['block_resume_on_audio_error']
        self.audio = Encounter(
            self.root,
            audio_cfg,
            self.log,
            on_stream_a_done=self._on_stream_a_done,
            current_gen_fn=lambda: self.encounter_gen,
        )
        self.tracks = a.Tracks()
        self.results = queue.Queue()
        self.phase = self.index = self.position = self.track = self.distance = self.last = self.bound = self.requested = None
        self.samples, self.verdict, self.busy, self.intent = [], '判定不能', False, 'clear'
        self.last_person = None
        self.last_person_count = 0
        self.last_match_distance = None
        self.best_quality = -1.0
        self.best_person_path = None
        self.best_staff_image_path = None
        # Encounter-scoped immutable-on-freeze snapshots (bounded without evicting active encounter).
        self.max_track_snapshots = max(4, int(cfg.get('max_track_snapshots', 32)))
        self.max_encounters = max(4, int(cfg.get('max_encounters', 64)))
        self.max_completed_encounters = max(8, int(cfg.get('max_completed_encounters', 128)))
        self.max_consumed_resume_ids = max(16, int(cfg.get('max_consumed_resume_ids', 256)))
        self.track_snapshots = OrderedDict()
        self.encounters = OrderedDict()
        self._active_encounter_snap = None
        self.pending = deque(maxlen=32)
        self.detail = self.text = ''
        self.scan = lambda t: None
        self.locate = lambda: None
        self.proc = psutil.Process()
        self.streak = 0
        self.issued = None
        self.last_resume = None
        self.encounter_gen = 0
        self._active_audio_gen = 0
        self.notified_at = None
        self.notified_key = None
        self.staff_resume_requested = False
        self.completed_encounters = OrderedDict()
        self.fall_notified_tracks = set()
        self._consumed_resume_ids = OrderedDict()
        self.log('開始', uniform_count=len(self.rows), voice='VOICEVOX:ずんだもん', threshold=self.threshold,
                 geometry=self.geometry, uniform_mode=self.uniform_mode,
                 camera=cfg.get('camera', {}))

    def log(self, label, **data):
        with self.lock:
            row = dict(time_ns=time.time_ns(), mono=self.clock(), label=label,
                       waypoint=self.index, position=self.position, cpu=self.proc.cpu_percent(),
                       rss=self.proc.memory_info().rss, **data)
            if self.root.exists():
                try:
                    with (self.root / 'events.jsonl').open('a') as f:
                        print(json.dumps(row, ensure_ascii=False, allow_nan=False), file=f)
                except OSError:
                    pass
            if label != '観測':
                self.detail = label
            if label == '暫定認識':
                self.text = '認識不能' if data['unrecognized'] else data['text']

    def display(self):
        value = f"{self.distance['m']:.2f}m" if self.distance else '距離不明'
        action = dict(clear='巡回監視', lost='見失い', match='指定服装一致', hold='対応不明',
                      far='追跡中', stop='停止対象', priority='転倒疑い・優先確認')[self.intent]
        verdict = {'職員': '一致', '非職員': '不一致', '判定不能': '不明'}[self.verdict]
        return (f'{action} ID {self.track} {value} 服装{verdict} '
                f'{"判定中" if self.busy else ""} {self.detail} 暫定認識 {self.text[:90]}')

    def _snapshot_position(self):
        if isinstance(self.position, dict) and 'x' in self.position and 'y' in self.position:
            return dict(self.position), 'robot_pose_at_detection'
        return None, 'unavailable'

    def _ensure_track_snapshot(self, track_id, event, stamp, person_count):
        key = (self.encounter_gen, track_id)
        snap = self.track_snapshots.get(key)
        if snap is None:
            pos, pos_src = self._snapshot_position()
            snap = dict(
                encounter_gen=self.encounter_gen,
                track_id=track_id,
                first_event=event,
                detected_at_ns=time.time_ns(),
                detected_at_mono=float(stamp),
                detected_position=pos,
                position_source=pos_src,
                detected_person_count=max(1, int(person_count)),
                best_quality=-1.0,
                raw_image_path=None,
                staff_image_path=None,
                recording_started_at_ns=None,
                recording_ended_at_ns=None,
                frozen=False,
            )
            self.track_snapshots[key] = snap
            while len(self.track_snapshots) > self.max_track_snapshots:
                evict_k = next((k for k in self.track_snapshots if k != (self.encounter_gen, self.track) and k != key), None)
                if evict_k is None:
                    break
                self.track_snapshots.pop(evict_k, None)
        return snap

    def _store_encounter(self, encounter_id, rec):
        if encounter_id in self.encounters:
            self.encounters.move_to_end(encounter_id)
        self.encounters[encounter_id] = rec
        active_id = self.audio.encounter_id
        snap_id = self._active_encounter_snap.get('encounter_id') if self._active_encounter_snap else None
        while len(self.encounters) > self.max_encounters:
            evict_id = next(
                (eid for eid in self.encounters if eid not in (encounter_id, active_id, snap_id)),
                None,
            )
            if evict_id is None:
                break
            self.encounters.pop(evict_id, None)

    def _record_consumed_resume_id(self, req_id):
        if req_id is None:
            return
        if req_id in self._consumed_resume_ids:
            self._consumed_resume_ids.move_to_end(req_id)
        self._consumed_resume_ids[req_id] = True
        while len(self._consumed_resume_ids) > self.max_consumed_resume_ids:
            self._consumed_resume_ids.popitem(last=False)

    def _record_normal_acceptance(self, *, encounter_id, key, gen_snapshot, res):
        """Record server acceptance for the 60s timer without resetting an already-running timer or using prior-process monotonic time."""
        if not res or not res.get('accepted'):
            return False
        if res.get('from_prior_process') or res.get('delivered_at') is None:
            return False
        if self.encounter_gen != gen_snapshot or self.audio.encounter_id != encounter_id:
            return False
        # Never reset an already-started 60s timer on duplicate acceptance!
        if self.notified_key == key and self.notified_at is not None:
            return True
        self.notified_at = float(res['delivered_at'])
        self.notified_key = key
        return True

    def _save_staff_images(self, image, one, *, force=False, snap=None):
        if not one or not self.track:
            return
        if snap is not None and (snap.get('frozen') or snap.get('track_id') != self.track):
            return
        cur_best_q = snap['best_quality'] if snap is not None else self.best_quality
        cur_raw = snap['raw_image_path'] if snap is not None else self.best_person_path
        better = one.get('clear') and one.get('quality', -1.0) > cur_best_q
        if not better and not (force and not cur_raw):
            return
        prefix = f'gen-{self.encounter_gen}-track-{self.track}'
        best_path = self.root / f'{prefix}-best.jpg'
        raw_crop = local_vlm.prepare(image, one['xyxy'], .10, 0)
        if cv2.imwrite(str(best_path), raw_crop):
            q = float(one.get('quality', 0.0))
            self.best_quality = q
            self.best_person_path = str(best_path)
            staff_gamma = self.cfg.get('staff_image_gamma', 0.50)
            staff_img = apply_staff_notification_gamma(raw_crop, gamma=staff_gamma)
            staff_path = self.root / f'{prefix}-best-staff.jpg'
            staff_saved = str(staff_path) if cv2.imwrite(str(staff_path), staff_img) else str(best_path)
            self.best_staff_image_path = staff_saved
            if snap is not None:
                snap['best_quality'] = q
                snap['raw_image_path'] = str(best_path)
                snap['staff_image_path'] = staff_saved

    def _is_recently_completed(self, track, index, now, position=None, xyxy=None):
        """Suppress re-stopping the same stationary person on the same patrol pass.

        - Reuses existing `vision_lab.assessment.Tracks` continuity: same `track` ID or
          existing `assessment.overlap >= 0.35` on the same `(patrol_cycle, waypoint)`.
        - Does NOT invent an unverified timer or distance cutoff as a fixed specification.
        - Optional spatial radius is ONLY evaluated if explicitly configured (`same_person_radius_m`).
        - Resets naturally on next patrol lap (`patrol_cycle` increments) or different waypoint.
        """
        for rec in self.completed_encounters.values():
            if rec.get('patrol_cycle') != self.patrol_cycle or rec.get('waypoint') != index:
                continue
            if track is not None and rec.get('track') == track:
                return True
            if xyxy is not None and rec.get('last_xyxy') is not None:
                if a.overlap(xyxy, rec['last_xyxy']) >= 0.35:
                    return True
            if self.same_person_radius_m is not None:
                p0 = rec.get('position')
                if p0 is not None and isinstance(position, dict):
                    dx = float(position['x']) - float(p0['x'])
                    dy = float(position['y']) - float(p0['y'])
                    if (dx * dx + dy * dy) ** 0.5 <= self.same_person_radius_m:
                        return True
        return False

    def _reset_encounter_state(self, now):
        """Reset current encounter runtime state after confirmed patrol resume. Never deletes saved files."""
        completed_track = self.bound[1] if self.bound else self.track
        if completed_track is not None:
            ckey = (self.patrol_cycle, self.index, completed_track)
            if ckey in self.completed_encounters:
                self.completed_encounters.move_to_end(ckey)
            self.completed_encounters[ckey] = dict(
                patrol_cycle=self.patrol_cycle,
                waypoint=self.index,
                track=completed_track,
                resumed_at=float(now),
                position=(dict(self.position) if isinstance(self.position, dict) else None),
                last_xyxy=(tuple(self.last_person['xyxy']) if self.last_person and 'xyxy' in self.last_person else None),
            )
            while len(self.completed_encounters) > self.max_completed_encounters:
                evict_ck = next(
                    (k for k in self.completed_encounters if k[0] != self.patrol_cycle),
                    next((k for k in self.completed_encounters if k != ckey and (k[0], k[1]) != (self.patrol_cycle, self.index)), None),
                )
                if evict_ck is None:
                    break
                self.completed_encounters.pop(evict_ck, None)
        self.encounter_gen += 1
        self.last_resume = now
        self.track = None
        self.last_person = None
        # Keep tracker memory intact only if we want continuity on the same spot; clear stale track_snapshots.
        self.track_snapshots.clear()
        self._active_encounter_snap = None
        self.bound = None
        self.requested = None
        self.staff_resume_requested = False
        self.notified_at = None
        self.notified_key = None
        self.samples = []
        self.verdict = '判定不能'
        self.best_quality = -1.0
        self.best_person_path = None
        self.best_staff_image_path = None
        self.busy = False
        self.audio.reset_for_new_encounter()
        self.log('巡回再開成立・遭遇状態リセット', encounter_gen=self.encounter_gen,
                 completed_track=completed_track)

    def _bind_encounter_snapshot(self, encounter_id, key):
        """Freeze the detection snapshot under encounter_id so later async changes cannot contaminate it."""
        if encounter_id in self.encounters:
            return self.encounters[encounter_id]
        track_id = self.bound[1] if self.bound else self.track
        snap = self.track_snapshots.get((self.encounter_gen, track_id))
        if snap is not None:
            frozen_rec = dict(snap)
            snap['frozen'] = True
        else:
            pos, pos_src = self._snapshot_position()
            frozen_rec = dict(
                encounter_gen=self.encounter_gen,
                track_id=track_id,
                first_event=key[0] if key else None,
                detected_at_ns=time.time_ns(),
                detected_at_mono=float(self.last if self.last is not None else self.clock()),
                detected_position=pos,
                position_source=pos_src,
                detected_person_count=max(1, self.last_person_count),
                best_quality=self.best_quality,
                raw_image_path=self.best_person_path,
                staff_image_path=self.best_staff_image_path,
                recording_started_at_ns=None,
                recording_ended_at_ns=None,
            )
        frozen_rec['encounter_id'] = encounter_id
        frozen_rec['key'] = key
        frozen_rec['recording_started_at_ns'] = time.time_ns()
        frozen_rec['frozen'] = True
        self._store_encounter(encounter_id, frozen_rec)
        return frozen_rec

    def _on_stream_a_done(self, encounter_id, key, status, staff_wav, error):
        rec = self.encounters.get(encounter_id)
        if rec is None and self._active_encounter_snap is not None and self._active_encounter_snap.get('key') == key:
            rec = dict(self._active_encounter_snap, encounter_id=encounter_id)
            self._store_encounter(encounter_id, rec)
        if rec is None or rec.get('encounter_gen') != self.encounter_gen or self._active_audio_gen != self.encounter_gen:
            self.log('遅延音声後処理破棄', encounter_id=encounter_id, key=key,
                     audio_gen=self._active_audio_gen, current_gen=self.encounter_gen)
            return
        rec['recording_ended_at_ns'] = time.time_ns()
        raw_path = rec.get('raw_image_path')
        staff_img_path = rec.get('staff_image_path') or raw_path
        payload, internal_audit = build_staff_notification(
            encounter_id=encounter_id,
            notification_type='normal',
            staff_image_path=staff_img_path,
            raw_image_path=raw_path,
            audio_path=staff_wav if status == 'ok' else None,
            audio_status=status,
            audio_error=error,
            position=rec.get('detected_position'),
            position_source=rec.get('position_source'),
            detected_at_ns=rec.get('detected_at_ns'),
            notification_created_at_ns=time.time_ns(),
            recording_started_at_ns=rec.get('recording_started_at_ns'),
            recording_ended_at_ns=rec.get('recording_ended_at_ns'),
            track_id=rec.get('track_id'),
            person_count=max(1, int(rec.get('detected_person_count', 1))),
            fall_suspect=False,
        )
        gen_snapshot = rec['encounter_gen']

        def _accepted(res):
            self._record_normal_acceptance(
                encounter_id=encounter_id, key=key, gen_snapshot=gen_snapshot, res=res,
            )

        self.notifier.enqueue(payload, internal_audit=internal_audit, priority=False, on_accepted=_accepted)

    def _send_fall_priority_notification(self, image, one, person_count):
        track_id = one.get('track') or f"anon-{one['id']}"
        distance = self.distance if person_count == 1 else None
        fall_key = (self.patrol_cycle, track_id, self.index)
        if fall_key in self.fall_notified_tracks:
            return
        enc_id = f'fall-{self.patrol_cycle}-{self.encounter_gen}-{track_id}-{self.index}'
        det_ns = time.time_ns()
        pos, pos_src = self._snapshot_position()

        # Save dedicated fall-suspect images without mutating any active normal encounter snapshot.
        raw_path = None
        staff_img_path = None
        if one is not None and image is not None:
            raw_crop = local_vlm.prepare(image, one['xyxy'], .10, 0)
            p_raw = self.root / f'{enc_id}-raw.jpg'
            if cv2.imwrite(str(p_raw), raw_crop):
                raw_path = str(p_raw)
                staff_gamma = self.cfg.get('staff_image_gamma', 0.50)
                staff_img = apply_staff_notification_gamma(raw_crop, gamma=staff_gamma)
                p_staff = self.root / f'{enc_id}-staff.jpg'
                staff_img_path = str(p_staff) if cv2.imwrite(str(p_staff), staff_img) else raw_path

        evidence = dict(
            aspect=round(float(one['aspect']), 3) if one and 'aspect' in one else None,
            distance_m=round(float(distance['m']), 3) if distance else None,
            lidar_width=round(float(distance['width']), 3) if distance else None,
        )
        payload, internal_audit = build_staff_notification(
            encounter_id=enc_id,
            notification_type='fall_suspect',
            staff_image_path=staff_img_path,
            raw_image_path=raw_path,
            audio_path=None,
            audio_status='not_applicable',
            position=pos,
            position_source=pos_src,
            detected_at_ns=det_ns,
            notification_created_at_ns=time.time_ns(),
            track_id=track_id,
            person_count=person_count,
            fall_suspect=True,
            fall_evidence=evidence,
        )

        def _accepted(res):
            if res.get('accepted'):
                self.fall_notified_tracks.add(fall_key)

        self.notifier.enqueue(payload, internal_audit=internal_audit, priority=True, on_accepted=_accepted)

    def submit(self, image, p):
        crop = local_vlm.prepare(image, p['xyxy'], .15, 480).copy()
        gen, key, stamp = self.encounter_gen, self.track, p['frame']
        self.log('判定開始', track=key, frame=stamp, sample_index=len(self.samples) + 1,
                 encounter_gen=gen)
        self.busy = True

        def run():
            try:
                if not cv2.imwrite(str(self.root / f'{stamp}-input.jpg'), crop, [cv2.IMWRITE_JPEG_QUALITY, 90]):
                    raise OSError('画像保存失敗')
                result = self.infer(crop, self.cfg['gemma'])
            except Exception as exc:
                result = dict(error=repr(exc))
            self.results.put((gen, key, dict(p), result))
        threading.Thread(target=run, daemon=True).start()

    def collect(self, active):
        while True:
            try:
                gen, key, sample, result = self.results.get_nowait()
            except queue.Empty:
                return
            self.busy = False
            usable = active and gen == self.encounter_gen and key == self.track
            features = result.get('features') if result.get('schema_ok') and result.get('json_ok') else None
            scores = []
            if usable:
                sample['features'] = features
                self.samples.append(sample)
                self.verdict = a.classify(self.rows, self.samples, mode=self.uniform_mode)
                if features:
                    scores = [a.compare(r, features) for r in self.rows]
            self.log('判定終了' if usable else '遅延結果破棄', track=key, frame=sample['frame'],
                     encounter_gen=gen, current_gen=self.encounter_gen,
                     result=result, scores=scores, verdict=self.verdict if usable else None)

    def observe(self, event, stamp, image, obs, now, status):
        phase = status.get('phase')
        index = status.get('index')
        if index is not None and self.index is not None and index < self.index:
            self.patrol_cycle += 1
        if (self.last is not None and stamp - self.last > .5 or
                index and self.index and index < self.index):
            self.tracks.last.clear()
        if index is not None and self.index is not None and index != self.index:
            self.fall_notified_tracks.clear()
        self.index, self.position = index, self.locate()
        people = []
        for b in obs.boxes:
            p = a.metrics(image, (b.x1, b.y1, b.x2, b.y2))
            p.update(id=1 if len(obs.boxes) == 1 else None, frame=event,
                     priority=a.suspect(p, None), confidence=float(b.confidence))
            people.append(p)
        self.last_person_count = len(people)
        normal = [p for p in people if not p['priority']]
        falls = [p for p in people if p['priority']]
        # Preserve the single normal track when an independent wide box appears.
        # Tracks still rejects overlap and ambiguous normal groups.
        for i, p in enumerate(sorted(falls, key=lambda x: x['cx']), 2):
            p['id'] = i
        if len(normal) == 1:
            normal[0]['id'] = 1
        self.tracks.update(image, people, stamp)
        one = normal[0] if len(normal) == 1 and obs.count == len(people) else None
        if not normal and len(people) == 1 and obs.count == 1:
            one = people[0]
        old = self.track
        prev_verdict = self.verdict
        prev_distance = self.distance['m'] if self.distance else None
        prev_person = self.last_person
        prev_match_distance = self.last_match_distance
        self.track = one and one['track']

        # Distinguish genuine staff pass-through (near edge or close range) from a mid-frame YOLO drop.
        near_exit_edge = bool(
            prev_person and (
                prev_person.get('edge')
                or prev_person.get('cx', 0.5) <= 0.22
                or prev_person.get('cx', 0.5) >= 0.78
                or prev_person.get('bottom', 0.0) >= 0.92
            )
        )
        near_exit_dist = bool(
            prev_match_distance is not None
            and prev_match_distance <= max(1.5, self.threshold * 0.90)
        )
        passed_match = bool(
            old is not None
            and prev_verdict == '職員'
            and not people
            and (near_exit_edge or near_exit_dist)
        )

        active_snap = None
        if old != self.track:
            if passed_match:
                self.log('職員通過・追跡終了', track=old, near_exit_edge=near_exit_edge,
                         last_distance=prev_match_distance)
            self.samples, self.verdict = [], '判定不能'
            self.best_quality = -1.0
            self.best_person_path = None
            self.best_staff_image_path = None
            self.last_match_distance = None
            if one and self.track:
                active_snap = self._ensure_track_snapshot(self.track, event, stamp, len(people))
                if not cv2.imwrite(str(self.root / f'{event}-person.jpg'),
                                   local_vlm.prepare(image, one['xyxy'], 0, 0)):
                    raise OSError('人物画像保存失敗')
                self.log('人物検出', person=one, detected_at_ns=active_snap['detected_at_ns'],
                         position_source=active_snap['position_source'])
        elif one and self.track:
            active_snap = self._ensure_track_snapshot(self.track, event, stamp, len(people))

        self._save_staff_images(image, one, force=(old != self.track), snap=active_snap)
        self.distance = projection(
            self.cfg, image.shape, one['xyxy'], self.scan(stamp), stamp, now,
            prev_distance=(prev_distance if old == self.track else None),
        ) if one else None
        # Experimental LiDAR+aspect fall heuristic (OFF by default until validated on nighttime data).
        if (self.cfg.get('enable_lidar_fall_heuristic', False)
                and one and not one['priority'] and self.distance
                and 2.5 <= self.distance['m'] <= 5.5
                and self.distance.get('width', 0.0) >= 0.70
                and one.get('aspect', 0.0) >= 1.0):
            one['priority'] = True
        self.collect(bool(one and not one['priority'] and phase == 'running'
                          and self.intent in ('clear', 'far', 'match')
                          and self.distance and self.distance['m'] > self.threshold))
        if one and any((s['features'] or {}).get('posture') == 'lying' for s in self.samples):
            one['priority'] = True
        if one:
            self.last_person = dict(one)
            if self.verdict == '職員' and self.distance:
                self.last_match_distance = float(self.distance['m'])
        else:
            self.last_person = None
        decision = decide(people, self.distance, self.verdict, old is not None,
                          self.threshold, passed_match=passed_match)
        completed = False
        if (obs.count != len(people) or obs.detected and not people or not 0 <= now - stamp <= .5
                or decision != 'priority' and old and old != self.track and people):
            decision = 'hold'
        elif (len(people) == 1 and one and decision in ('far', 'stop', 'match')
              and self._is_recently_completed(self.track, index, now, position=self.position, xyxy=one['xyxy'])):
            completed = True
            decision = 'clear'
            self.log('対応済み人物・重複声かけ抑止', track=self.track)
        loss_state = self.loss_guard.observe(decision != 'hold', now)
        self.streak = self.streak + 1 if decision == 'priority' and self.track == old else int(decision == 'priority')
        if decision == 'priority':
            if self.streak == 1:
                self.log('転倒疑い・優先確認', distance=self.distance)
        for person in people:
            if person['priority']:
                self._send_fall_priority_notification(image, person, len(people))
        if (decision == 'far' and one['clear'] and self.rows and phase == 'running'
                and not self.busy
                and a.needs_second_inference(self.rows, self.samples, mode=self.uniform_mode)):
            self.submit(image, one)
        self.last, self.intent = stamp, decision
        self.pending.append((event, self.track, decision, self.distance))
        self.log('観測', event=event, capture=stamp, people=people, distance=self.distance,
                 decision=decision, verdict=self.verdict, loss_state=loss_state, wide_frames=self.streak)
        return dict(action=decision, distance=self.distance, threshold=self.threshold,
                    loss_state=loss_state, completed=completed)

    def request_staff_resume(self, now=None, *, encounter_id=None):
        """Record an operator/staff early resume request (does NOT bypass Follower safety checks)."""
        t = self.clock() if now is None else float(now)
        if encounter_id is not None:
            if not self.audio.encounter_id or str(encounter_id) != str(self.audio.encounter_id):
                self.log('職員再開指示拒否（古いまたは不一致の遭遇ID）',
                         requested_encounter_id=encounter_id, active_encounter_id=self.audio.encounter_id)
                return False
        if self.phase != 'held' or self.audio.resume_blocked():
            self.log('職員再開指示保留', phase=self.phase, audio_blocked=self.audio.resume_blocked())
            return False
        if self.audio.key is not None and self.requested == self.audio.key:
            self.log('職員再開指示重複無視', key=self.audio.key, encounter_id=self.audio.encounter_id)
            return False
        self.staff_resume_requested = True
        if self.audio.key is not None:
            self.requested = self.audio.key
        self.log('職員再開指示・再開要求（安全条件確認待ち）', requested_at=t,
                 key=self.audio.key, encounter_id=self.audio.encounter_id)
        return True

    def consume_resume_requests(self, requests, now=None):
        """Process pending staff resume requests from staff_server against the active encounter."""
        outcomes = []
        for req in (requests or []):
            req_id = req.get('id')
            if req_id in self._consumed_resume_ids:
                continue
            enc_id = req.get('encounter_id')
            if not enc_id or not self.audio.encounter_id or str(enc_id) != str(self.audio.encounter_id):
                self._record_consumed_resume_id(req_id)
                outcomes.append((req_id, 'rejected', 'stale_or_mismatched_encounter'))
                self.log('職員再開要求却下（対象外遭遇ID）', request_id=req_id,
                         requested_encounter_id=enc_id, active_encounter_id=self.audio.encounter_id)
                continue
            accepted = self.request_staff_resume(now=now, encounter_id=enc_id)
            if accepted:
                self._record_consumed_resume_id(req_id)
                outcomes.append((req_id, 'consumed', 'resume_requested_pending_safety'))
            elif self.requested == self.audio.key and self.audio.key is not None:
                self._record_consumed_resume_id(req_id)
                outcomes.append((req_id, 'consumed', 'duplicate_already_requested'))
        return outcomes

    def completion_allowed(self, status):
        """Only the current normal encounter requires the notification handshake."""
        event = status.get('event')
        key = (event, status.get('window'), status.get('area_session'))
        if self.audio.key is None:
            # Manual stops and safety-only holds have no normal notification.
            return bool(event and (event.startswith('manual_') or
                        self.bound and self.bound[0] == event and self.bound[2] != 'stop'))
        return bool(self.audio.key == key == self.notified_key and self.notified_at is not None
                    and self.audio.stream_a_done and self.pending_resume_request())

    def pending_resume_request(self):
        """Return True when a valid resume request (60s timer or staff) awaits Camera.complete() safety check."""
        return bool(
            self.phase == 'held'
            and self.requested is not None
            and self.audio.key is not None
            and self.requested == self.audio.key
            and not self.audio.resume_blocked()
        )

    def tick(self, status, now):
        phase, event = status.get('phase'), status.get('event')
        # Retry any failed/overflow notifications asynchronously without blocking control tick.
        gen_snapshot = self.encounter_gen
        active_enc_id = self.audio.encounter_id

        def _on_retry_accepted(dedup_key, res):
            enc_id, ntype = dedup_key
            if ntype == 'normal' and enc_id == active_enc_id:
                self._record_normal_acceptance(
                    encounter_id=enc_id, key=self.audio.key, gen_snapshot=gen_snapshot, res=res,
                )

        self.notifier.retry_due(now, async_dispatch=True, on_accepted=_on_retry_accepted)

        # Periodically retry failed/overflowed resume ACKs asynchronously (even after leaving 'held').
        if self.resume_poller is not None and hasattr(self.resume_poller, 'retry_failed_acks_if_due'):
            self.resume_poller.retry_failed_acks_if_due(now)

        # Poll staff resume requests when configured and currently held.
        if self.resume_poller is not None and phase == 'held' and self.audio.encounter_id:
            pending_reqs = self.resume_poller.poll_if_due(now)
            for req_id, st_val, note in self.consume_resume_requests(pending_reqs, now=now):
                if req_id is not None:
                    self.resume_poller.ack(req_id, status=st_val, note=note)

        if phase != self.phase:
            if phase == 'running' and self.phase == 'resuming':
                self._reset_encounter_state(now)
            self.phase = phase
            self.log({'held': '停止保持', 'stopping': '停止処理中', 'running': '巡回中',
                      'resuming': '再開要求'}.get(phase, str(phase)),
                     timing=status.get('timing'), distance=self.distance, event=event)
        if self.status_publisher is not None and hasattr(self.status_publisher, 'publish_if_due'):
            self.status_publisher.publish_if_due(phase or 'unknown', self.detail, now=now)
        if event and not self.bound:
            self.bound = next((x for x in self.pending if x[0] == event), None)
            if self.bound:
                self.log('停止イベント', trigger=self.bound, timing=status.get('timing'),
                         best_person_path=self.best_person_path)
        valid = proven(status, now) and self.last is not None and 0 <= now - self.last <= .5
        key = (event, status.get('window'), status.get('area_session'))
        eligible = bool(self.bound and self.bound[:3] == (event, self.track, 'stop')
                        and self.intent == 'stop' and self.issued != event
                        and self.distance and 0 <= now - self.last - self.distance['skew'] <= .5
                        and (self.last_resume is None or now - self.last_resume > 10))
        if valid and eligible and self.audio.key != key:
            self.issued = event
            self._active_audio_gen = self.encounter_gen
            self._active_encounter_snap = self._bind_encounter_snapshot(f'pending-{event}', key)
            self.log('実停止確認', timing=status['timing'], distance=self.distance,
                     best_person_path=self.best_person_path)
        self.audio.update(key, valid and self.intent not in ('priority', 'hold')
                          and (self.track is None or self.bound and self.bound[1] == self.track), eligible,
                          .5 - max(now - status['sent'], now - self.last) if valid else 0.)
        if self.audio.key == key and self.audio.encounter_id:
            if self._active_encounter_snap is not None and self._active_encounter_snap.get('key') == key:
                self._store_encounter(
                    self.audio.encounter_id,
                    dict(self._active_encounter_snap, encounter_id=self.audio.encounter_id),
                )
            else:
                self._bind_encounter_snapshot(self.audio.encounter_id, key)
        # 60s resume timer starts strictly from confirmed staff notification acceptance (not audio end).
        if (valid and self.audio.key == key and not self.audio.resume_blocked()
                and self.notified_key == key and self.notified_at is not None
                and now - self.notified_at >= self.resume_wait_s and self.requested != key):
            self.requested = key
            self.log('60秒経過・再開要求（操作者確認待ち）',
                     resume_wait_s=self.resume_wait_s, notified_at=self.notified_at)

    def close(self):
        self.audio.close()
        self.notifier.close()
        if self.resume_poller is not None and hasattr(self.resume_poller, 'close'):
            self.resume_poller.close()
        if self.status_publisher is not None and hasattr(self.status_publisher, 'close'):
            self.status_publisher.close()
