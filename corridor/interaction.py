"""One capture per encounter. The ASR worker has no control channel."""
from pathlib import Path
import hashlib
import os
import re
import threading
import time


def anker(sources):
    names = [k for k,v in sources.items()
             if re.fullmatch(r'alsa_input\.usb-Anker_Anker_PowerConf_[^/]+\.mono-fallback(?:\.\d+)?', k)
             and 'Anker PowerConf' in v['description']]
    if len(names) != 1:
        raise ValueError('Anker PowerConf mono が一意に接続されていません')
    v = sources[names[0]]
    if (v['mute'] is not False or v['volume']['mono']['value'] != 65536
            or v['sample_specification'] != 's16le 1ch 16000Hz'):
        raise ValueError('Anker入力100%、ミュートOFF、16kHz mono PCM16を確認')
    return names[0]


PROMPT_HASH = '412b5a662c51e4712ca80bddbcceffeb36f4c467f7bc2296600f02340d1fe767'


def prompt():
    path = Path.home()/'.local/share/care-corridor/prompt.wav'
    if hashlib.sha256(path.read_bytes()).hexdigest() != PROMPT_HASH:
        raise ValueError('案内音声が未確認です')
    return path


def play_record(path, stop, log, *, player=None, devices=None):
    if devices is None:
        from vision_lab import dark_devices as devices
    if player is None:
        from care_patrol.audio_interaction import CvlcAudioPlayer
        player = CvlcAudioPlayer(command='cvlc', audio_path=str(prompt()),
                                 volume_percent=80, timeout_margin_sec=3)
    def check():
        if stop.is_set():
            raise RuntimeError('中断・停止証拠失効')
    mic = anker(devices.sources())
    try:
        player.preflight()
        check()
        log('声かけ開始', text='どうされましたか？')
        player.start()
        while player.poll() is not True:
            stop.wait(.03)
            check()
    finally:
        player.close()
    log('声かけ終了')
    stop.wait(.35)
    if anker(devices.sources()) != mic or (path/'audio.wav').exists():
        raise RuntimeError('マイク変更または録音先重複')
    check()
    log('録音開始')
    quality = devices.audio(path, {'mic': mic}, [{'planned_end_s': 20}], stop, lambda *_: None)
    log('録音終了', quality=quality)
    check()
    if anker(devices.sources()) != mic or quality['seconds'] != 20 or not quality['ok']:
        raise RuntimeError('録音品質・マイク照合失敗。原音を保持')


class StopLease(threading.Event):
    """A frozen camera loop cannot keep authorization for a later mic start."""
    def __init__(self, deadline):
        super().__init__()
        self.deadline = deadline

    def is_set(self):
        return super().is_set() or time.monotonic() >= self.deadline


class Encounter:
    def __init__(self, root, cfg, log, capture=play_record, process=None):
        self.root, self.cfg, self.log = root, cfg, log
        self.capture, self.process = capture, process
        self.cancel = threading.Event()
        self.job = None
        self.key = self.error = self.done = None
        self.worker = None

    def update(self, key, verified, eligible, remaining=.5):
        deadline = time.monotonic()+min(.5, remaining)
        if self.job and self.job.is_alive():
            if key != self.key or not verified or self.cancel.is_set():
                self.cancel.set()
            else:
                self.cancel.deadline = deadline
            return
        if not verified or not eligible or self.key == key or self.error:
            return
        self.key = key
        self.cancel = StopLease(deadline)
        self.done = None
        self.job = threading.Thread(target=self.run, daemon=False)
        self.job.start()

    def run(self):
        folder = self.root / os.urandom(12).hex()
        def emit(label, **data):
            self.log(label, encounter=folder.name, key=self.key, **data)
        try:
            folder.mkdir(mode=0o700)
            self.capture(folder, self.cancel, emit)
            if self.cancel.is_set():
                raise RuntimeError('停止確認失効')
        except Exception as e:
            self.error = str(e)
            emit('録音エラー', error=repr(e))
            return
        self.done = time.monotonic()
        self.log('巡回再開待ち', encounter=folder.name)
        # Independent, bounded post-processing. Never queue unbounded inference.
        if self.worker and self.worker.is_alive():
            emit('後処理保留', error='前の処理中。原音から再処理してください')
            return
        def post(key=self.key):
            def report(label, **data):
                self.log(label, encounter=folder.name, key=key, **data)
            try:
                if self.process:
                    self.process(folder, self.cfg, report)
                else:
                    from .speech import process
                    process(folder, self.cfg, report)
            except Exception as e:
                report('後処理エラー', error=repr(e))
        self.worker = threading.Thread(target=post, daemon=True)
        self.worker.start()

    def blocked(self):
        return bool(self.error or (self.job and self.job.is_alive()))

    def close(self):
        self.cancel.set()
        if self.job:
            self.job.join(timeout=4)
