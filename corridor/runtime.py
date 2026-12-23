"""Single-person experiment. One camera, one outstanding local inference."""
from collections import deque
import json
from pathlib import Path
import queue
import threading
import time

import cv2
import psutil

from vision_lab import assessment as a, local_vlm
from .policy import decide, limit, projection, proven
from .interaction import Encounter


class Runtime:
    def __init__(self, root, cfg, infer=local_vlm.infer):
        self.cfg, self.infer = cfg, infer
        self.threshold = limit(cfg)
        self.rows = a.load()
        self.root = Path(root)/'corridor'
        self.root.mkdir(mode=0o700, parents=True)
        self.lock = threading.Lock()
        self.audio = Encounter(self.root, cfg, self.log)
        self.tracks = a.Tracks()
        self.results = queue.Queue(maxsize=1)
        self.busy = False
        self.last = self.track = self.index = self.phase = self.position = None
        self.distance = self.bound = self.requested = None
        self.verdict, self.intent = '判定不能', 'clear'
        self.samples = []
        self.pending = deque(maxlen=32)
        self.detail = self.text = ''
        self.scan = lambda t: None
        self.locate = lambda: None
        self.proc = psutil.Process()
        self.streak = 0
        self.issued = None
        self.last_resume = None
        self.log('開始', voice='VOICEVOX:ずんだもん', threshold=self.threshold, camera=cfg['camera'])

    def log(self, label, **data):
        with self.lock:
            row = dict(time_ns=time.time_ns(), mono=time.monotonic(), label=label,
                       waypoint=self.index, position=self.position, cpu=self.proc.cpu_percent(),
                       rss=self.proc.memory_info().rss, **data)
            with (self.root/'events.jsonl').open('a') as f:
                print(json.dumps(row, ensure_ascii=False, allow_nan=False), file=f)
            if label != '観測':
                self.detail = label
            if label == '暫定認識':
                self.text = '認識不能' if data['unrecognized'] else data['text']

    def display(self):
        value = f"{self.distance['m']:.2f}m" if self.distance else '距離不明'
        action = dict(clear='巡回監視', lost='見失い', match='指定服装一致', hold='対応不明',
                      far='追跡中', stop='停止対象', priority='転倒疑い・優先確認')[self.intent]
        verdict = {'職員':'一致', '非職員':'不一致', '判定不能':'不明'}[self.verdict]
        return (f'{action} ID {self.track} {value} 服装{verdict} '
                f'{"判定中" if self.busy else ""} {self.detail} 暫定認識 {self.text[:90]}')

    def submit(self, image, p):
        crop = local_vlm.prepare(image, p['xyxy'], .15, 480).copy()
        key, stamp = self.track, p['frame']
        self.log('判定開始', track=key, frame=stamp)
        self.busy = True

        def run():
            try:
                if not cv2.imwrite(str(self.root/f'{stamp}-input.jpg'), crop, [cv2.IMWRITE_JPEG_QUALITY, 90]):
                    raise OSError('画像保存失敗')
                result = self.infer(crop, self.cfg['gemma'])
            except Exception as exc:
                result = dict(error=repr(exc))
            self.results.put((key, dict(p), result))
        threading.Thread(target=run, daemon=True).start()

    def collect(self, active):
        try:
            key, sample, result = self.results.get_nowait()
        except queue.Empty:
            return
        self.busy = False
        usable = active and key == self.track
        features = result.get('features') if result.get('schema_ok') and result.get('json_ok') else None
        scores = []
        if usable:
            sample['features'] = features
            self.samples.append(sample)
            self.verdict = a.classify(self.rows, self.samples)
            if features:
                scores = [a.compare(r, features) for r in self.rows]
                for score in scores:
                    score['score'] = len(score['matched']) / max(1, score['specified'])
        self.log('判定終了' if usable else '遅延結果破棄', track=key, frame=sample['frame'],
                 result=result, scores=scores, verdict=self.verdict if usable else None)

    def observe(self, event, stamp, image, obs, now, status):
        phase = status.get('phase')
        index = status.get('index')
        if (self.last is not None and stamp-self.last > .5 or
                index and self.index and index < self.index):
            self.tracks.last.clear()
        self.index, self.position = index, self.locate()
        people = []
        for b in obs.boxes:
            p = a.metrics(image, (b.x1, b.y1, b.x2, b.y2))
            p.update(id=1 if len(obs.boxes)==1 else None, frame=event,
                     priority=a.suspect(p, None), confidence=float(b.confidence))
            people.append(p)
        self.tracks.update(image, people, stamp)
        one = people[0] if len(people)==1 and obs.count==1 else None
        old, self.track = self.track, one and one['track']
        if old != self.track:
            self.samples, self.verdict = [], '判定不能'
            if one and self.track:
                if not cv2.imwrite(str(self.root/f'{event}-person.jpg'),
                                   local_vlm.prepare(image, one['xyxy'], 0, 0)):
                    raise OSError('人物画像保存失敗')
                self.log('人物検出', person=one)
        self.distance = projection(self.cfg, image.shape, one['xyxy'], self.scan(stamp),
                                   stamp, now) if one else None
        self.collect(bool(one and not one['priority'] and phase=='running'
                          and self.intent in ('clear','far','match')
                          and self.distance and self.distance['m'] > self.threshold))
        if one and any((s['features'] or {}).get('posture')=='lying' for s in self.samples):
            one['priority'] = True
        decision = decide(people, self.distance, self.verdict, old is not None, self.threshold)
        if decision != 'priority':
            if (obs.count != len(people) or obs.detected and not people or
                    old and old != self.track and people or not 0 <= now-stamp <= .5):
                decision = 'hold'
        self.streak = self.streak+1 if decision=='priority' and self.track==old else int(decision=='priority')
        if decision == 'priority' and self.streak == 1:
            self.log('転倒疑い・優先確認', distance=self.distance)
        if decision=='far' and one['clear'] and self.rows and phase=='running' and not self.busy and len(self.samples)<2:
            self.submit(image, one)
        self.last, self.intent = stamp, decision
        self.pending.append((event, self.track, decision, self.distance))
        self.log('観測', event=event, capture=stamp, people=people, distance=self.distance,
                 decision=decision, verdict=self.verdict, wide_frames=self.streak)
        return dict(action=decision, distance=self.distance, threshold=self.threshold)

    def tick(self, status, now):
        phase, event = status.get('phase'), status.get('event')
        if phase != self.phase:
            if phase=='running' and self.phase=='resuming':
                self.last_resume = now
                self.bound = None
            self.phase = phase
            self.log({'held':'停止保持', 'stopping':'停止処理中', 'running':'巡回中',
                      'resuming':'再開要求'}.get(phase, str(phase)),
                     timing=status.get('timing'), distance=self.distance, event=event)
        if event and not self.bound:
            self.bound = next((x for x in self.pending if x[0]==event), None)
            if self.bound:
                self.log('停止イベント', trigger=self.bound, timing=status.get('timing'))
        valid = proven(status, now) and self.last is not None and 0 <= now-self.last <= .5
        key = (event, status.get('window'), status.get('area_session'))
        eligible = bool(self.bound and self.bound[:3]==(event, self.track, 'stop')
                        and self.intent=='stop' and self.issued != event
                        and self.distance and 0 <= now-self.last-self.distance['skew'] <= .5
                        and (self.last_resume is None or now-self.last_resume > 10))
        if valid and eligible and self.audio.key != key:
            self.issued = event
            self.log('実停止確認', timing=status['timing'], distance=self.distance)
        self.audio.update(key, valid and self.intent not in ('priority','hold')
                          and (self.track is None or self.bound and self.bound[1]==self.track), eligible,
                          .5-max(now-status['sent'], now-self.last) if valid else 0.)
        if valid and self.audio.key==key and self.audio.done and now-self.audio.done>=60 and self.requested!=key:
            self.requested = key
            self.log('60秒経過・再開要求（操作者確認待ち）')
