"""One capture per encounter. The ASR worker has no control channel."""
from pathlib import Path
import hashlib
import inspect
import os
import re
import threading
import time
import wave


def anker(sources):
    names = [k for k, v in sources.items()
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
    path = Path.home() / '.local/share/care-corridor/prompt.wav'
    if hashlib.sha256(path.read_bytes()).hexdigest() != PROMPT_HASH:
        raise ValueError('案内音声が未確認です')
    return path


def _minor_clipping_only(quality):
    """Return True if recording failed only due to minor clipping while 20s PCM16 is intact."""
    if not isinstance(quality, dict) or quality.get('seconds') != 20:
        return False
    if quality.get('ok'):
        return False
    reason = str(quality.get('reason', '')).lower()
    clip_ratio = float(quality.get('clip_ratio', 0.0) or 0.0)
    clipped = int(quality.get('clips', quality.get('clipped', 0)) or 0)
    if 'clips' in quality:
        if quality.get('rate') != 16000 or quality.get('channels') != 1 or clipped <= 0:
            return False
        clip_ratio = max(clip_ratio, clipped / (20 * 16000))
    return (
        ('clip' in reason or clipped > 0)
        and clip_ratio < 0.05
        and not quality.get('truncated')
        and not quality.get('device_error')
    )


def verify_voicevox_wav(path):
    """Verify a pre-generated VOICEVOX Zundamon WAV exists and is valid PCM16."""
    p = Path(path)
    if not p.is_file():
        raise FileNotFoundError(f'定型返答WAVが見つかりません: {p}')
    with wave.open(str(p), 'rb') as wf:
        ch = wf.getnchannels()
        sw = wf.getsampwidth()
        rate = wf.getframerate()
        nframes = wf.getnframes()
    if sw != 2 or ch not in (1, 2) or rate <= 0 or nframes <= 0:
        raise ValueError(f'定型返答WAV形式不正: ch={ch} sw={sw} rate={rate} frames={nframes}')
    return dict(path=str(p), channels=ch, sample_width=sw, sample_rate=rate,
                duration_s=round(nframes / float(rate), 3))


def make_reply_player(cfg, stop, *, player_factory=None, volume_percent=80):
    """Build a VOICEVOX Zundamon pre-generated WAV reply player using existing CvlcAudioPlayer."""
    reply_wavs = dict((cfg or {}).get('reply_wavs') or {})
    vol = max(10, min(100, int(volume_percent)))

    def _play(intent_info):
        intent = (intent_info or {}).get('intent')
        wav_path = reply_wavs.get(intent)
        if not wav_path:
            raise FileNotFoundError(f'intent={intent} 用の事前生成VOICEVOX WAVが未設定です')
        meta = verify_voicevox_wav(wav_path)
        if player_factory is not None:
            pl = player_factory(str(wav_path), vol)
        else:
            from care_patrol.audio_interaction import CvlcAudioPlayer
            pl = CvlcAudioPlayer(command='cvlc', audio_path=str(wav_path),
                                 volume_percent=vol, timeout_margin_sec=3)
        try:
            pl.preflight()
            if stop is not None and stop.is_set():
                raise RuntimeError('中断・停止証拠失効')
            pl.start()
            while pl.poll() is not True:
                if stop is not None:
                    stop.wait(.03)
                    if stop.is_set():
                        raise RuntimeError('中断・停止証拠失効')
                else:
                    time.sleep(.03)
        finally:
            pl.close()
        return dict(voice='VOICEVOX:ずんだもん', volume_percent=vol, **meta)

    return _play


def play_record(path, stop, log, *, player=None, devices=None, volume_percent=80, cfg=None,
                asr_fn=None, reply_player_fn=None, clock=time.monotonic,
                encounter_gen=0, current_gen_fn=None):
    from .speech import ParallelAudioTee, RealtimeVADStream, make_whisper_utterance_asr
    vol = max(10, min(100, int(volume_percent)))
    cfg = cfg or {}
    stream_b_enabled = bool(cfg.get('stream_b_enabled', False))
    if asr_fn is None and stream_b_enabled and cfg.get('asr_dir') and cfg.get('model'):
        asr_fn = make_whisper_utterance_asr(cfg)
    if reply_player_fn is None and stream_b_enabled and cfg.get('reply_wavs'):
        reply_player_fn = make_reply_player(cfg, stop, volume_percent=vol)
    stream_b = RealtimeVADStream(
        enabled=stream_b_enabled,
        asr_fn=asr_fn,
        reply_player_fn=reply_player_fn,
        echo_tail_s=float(cfg.get('echo_tail_s', 0.35)),
        clock=clock,
        notify=log,
        encounter_gen=encounter_gen,
        current_gen_fn=current_gen_fn,
        max_pending_workers=int(cfg.get('max_asr_workers', 2)),
    )
    tee = ParallelAudioTee(target_samples=20 * 16000, stream_b=stream_b)
    if devices is None:
        from vision_lab import dark_devices as devices
    if player is None:
        from care_patrol.audio_interaction import CvlcAudioPlayer
        player = CvlcAudioPlayer(command='cvlc', audio_path=str(prompt()),
                                 volume_percent=vol, timeout_margin_sec=3)

    def check():
        if stop.is_set():
            raise RuntimeError('中断・停止証拠失効')

    mic = anker(devices.sources())
    try:
        player.preflight()
        check()
        log('声かけ開始', text='どうされましたか？', volume_percent=vol)
        stream_b.begin_suppression(reason='prompt')
        player.start()
        while player.poll() is not True:
            stop.wait(.03)
            check()
    finally:
        player.close()
        stream_b.end_suppression(float(cfg.get('echo_tail_s', 0.35)), reason='prompt')
    log('声かけ終了')
    stop.wait(.35)
    if anker(devices.sources()) != mic or (path / 'audio.wav').exists():
        raise RuntimeError('マイク変更または録音先重複')
    check()
    log('録音開始', stream_b_enabled=stream_b_enabled)
    audio_fn = devices.audio
    if 'on_pcm' in inspect.signature(audio_fn).parameters:
        quality = audio_fn(path, {'mic': mic}, [{'planned_end_s': 20}], stop, lambda *_: None,
                           on_pcm=tee.feed_bytes)
    else:
        quality = audio_fn(path, {'mic': mic}, [{'planned_end_s': 20}], stop, lambda *_: None)
    # Do NOT wait for slow Stream B ASR workers; Stream A must proceed immediately.
    stream_b.finish(wait=False)
    log('録音終了', quality=quality, stream_b_utterances=len(stream_b.utterances))
    check()
    if anker(devices.sources()) != mic or quality.get('seconds') != 20:
        raise RuntimeError('録音品質・マイク照合失敗。原音を保持')
    if not quality.get('ok'):
        if _minor_clipping_only(quality):
            log('録音品質警告', warning='minor_clipping', quality=quality)
        else:
            raise RuntimeError('録音品質・マイク照合失敗。原音を保持')


class StopLease(threading.Event):
    """A frozen camera loop cannot keep authorization for a later mic start."""
    def __init__(self, deadline):
        super().__init__()
        self.deadline = deadline

    def is_set(self):
        return super().is_set() or time.monotonic() >= self.deadline


class Encounter:
    def __init__(self, root, cfg, log, capture=play_record, process=None, *,
                 on_stream_a_done=None, clock=time.monotonic, current_gen_fn=None):
        self.root, self.cfg, self.log = root, cfg, log
        self.capture, self.process = capture, process
        self.on_stream_a_done = on_stream_a_done
        self.clock = clock
        self.current_gen_fn = current_gen_fn if current_gen_fn is not None else (lambda: 0)
        self.cancel = threading.Event()
        self.job = None
        self.key = self.error = self.done = None
        self.fatal_error = None
        self.worker = None
        self.encounter_id = None
        self.folder = None
        self.stream_a_done = False
        self.stream_a_status = None
        self.stream_a_staff_wav = None
        self.stream_a_error = None

    def update(self, key, verified, eligible, remaining=.5):
        deadline = time.monotonic() + min(.5, remaining)
        if self.job and self.job.is_alive():
            if key != self.key or not verified or self.cancel.is_set():
                self.cancel.set()
            else:
                self.cancel.deadline = deadline
            return
        if not verified or not eligible or self.key == key:
            return
        if self.fatal_error or (self.error and self.cfg.get('block_resume_on_audio_error', True)):
            return
        self.key = key
        self.cancel = StopLease(deadline)
        self.done = None
        self.error = None
        self.stream_a_done = False
        self.stream_a_status = None
        self.stream_a_staff_wav = None
        self.stream_a_error = None
        self.job = threading.Thread(target=self.run, daemon=False)
        self.job.start()

    def _notify_stream_a(self, encounter_id, key, status, staff_wav, error):
        self.stream_a_done = True
        self.stream_a_status = status
        self.stream_a_staff_wav = str(staff_wav) if staff_wav else None
        self.stream_a_error = error
        if self.on_stream_a_done is not None:
            self.on_stream_a_done(encounter_id, key, status, staff_wav, error)

    def run(self):
        enc_id = os.urandom(12).hex()
        folder = self.root / enc_id
        self.encounter_id = enc_id
        self.folder = folder
        key = self.key

        def emit(label, **data):
            self.log(label, encounter=folder.name, key=key, **data)

        try:
            folder.mkdir(mode=0o700)
            if self.capture is play_record:
                self.capture(
                    folder, self.cancel, emit,
                    volume_percent=self.cfg.get('prompt_volume_percent', 80),
                    cfg=self.cfg,
                    clock=self.clock,
                    encounter_gen=int(self.current_gen_fn()),
                    current_gen_fn=self.current_gen_fn,
                )
            else:
                self.capture(folder, self.cancel, emit)
            if self.cancel.is_set():
                raise RuntimeError('停止確認失効')
        except Exception as e:
            self.error = str(e)
            if '失効' in self.error:
                self.fatal_error = self.error
            emit('録音エラー', error=repr(e), fatal=bool(self.fatal_error))
            self._notify_stream_a(enc_id, key, 'capture_failed', None, repr(e))
            return
        self.done = self.clock()
        self.log('巡回再開待ち', encounter=folder.name)
        # Independent, bounded post-processing. Never queue unbounded inference.
        if self.worker and self.worker.is_alive():
            emit('後処理保留', error='前の処理中。原音から再処理してください')
            self._notify_stream_a(enc_id, key, 'processing_failed', None, 'previous_worker_busy')
            return

        def post(key=key, enc_id=enc_id):
            def report(label, **data):
                self.log(label, encounter=folder.name, key=key, **data)
            dispatched = {'done': False}

            def _ready(_folder, staff_path, _windows):
                if not dispatched['done']:
                    dispatched['done'] = True
                    self._notify_stream_a(enc_id, key, 'ok', staff_path, None)

            def _failed(_folder, err_str):
                if not dispatched['done']:
                    dispatched['done'] = True
                    self._notify_stream_a(enc_id, key, 'processing_failed', None, err_str)

            try:
                if self.process:
                    sig = inspect.signature(self.process)
                    if 'on_staff_ready' in sig.parameters:
                        self.process(folder, self.cfg, report,
                                     on_staff_ready=_ready, on_staff_failed=_failed)
                    else:
                        self.process(folder, self.cfg, report)
                    if not dispatched['done']:
                        staff_wav = folder / 'staff.wav'
                        if staff_wav.is_file():
                            _ready(folder, staff_wav, [])
                        else:
                            _failed(folder, 'staff_wav_not_produced')
                else:
                    from .speech import process
                    process(folder, self.cfg, report,
                            on_staff_ready=_ready, on_staff_failed=_failed)
            except Exception as e:
                report('後処理エラー', error=repr(e))
                _failed(folder, repr(e))

        self.worker = threading.Thread(target=post, daemon=True)
        self.worker.start()

    def reset_for_new_encounter(self):
        """Reset in-memory encounter state after confirmed patrol resume. Never deletes saved files."""
        self.key = None
        self.error = None
        self.fatal_error = None
        self.done = None
        self.encounter_id = None
        self.folder = None
        self.stream_a_done = False
        self.stream_a_status = None
        self.stream_a_staff_wav = None
        self.stream_a_error = None

    def blocked(self):
        if self.job and self.job.is_alive():
            return True
        if self.fatal_error:
            return True
        if self.error and self.cfg.get('block_resume_on_audio_error', True):
            return True
        return False

    def resume_blocked(self):
        """Return True only when recording is active or a safety/fatal error occurred.

        Non-safety mic capture or audio processing errors (`self.error` without `self.fatal_error`)
        are reported in the staff notification and do NOT permanently block patrol resume under
        valid safety conditions unless `block_resume_on_audio_error=True` is explicitly set.
        """
        if self.job and self.job.is_alive():
            return True
        if self.fatal_error:
            return True
        if self.error and self.cfg.get('block_resume_on_audio_error', False):
            return True
        return False

    def close(self):
        self.cancel.set()
        if self.job:
            self.job.join(timeout=4)
