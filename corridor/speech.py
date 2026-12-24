"""Post-capture and parallel 2-stream audio processing. No ROS interface. Input WAVs are never rewritten."""
from pathlib import Path
import hashlib
import json
import os
import subprocess
import tempfile
import threading
import time

import numpy as np
from scipy import signal as s
from scipy.io import wavfile
from scipy.ndimage import gaussian_filter, uniform_filter1d, maximum_filter1d

fs = 16000


def db(x):
    return 10 * np.log10(np.maximum(1e-15, x))


# Dec 23 process.adaptive (adaptive branch only).
def adaptive(x):
    f, t, A = s.stft(x, fs, nperseg=512, noverlap=352)
    P = abs(A) ** 2
    N = np.median(P[:, (t > 1) & (t < 4)], axis=1) + 1e-14
    hold = 0
    G = np.ones_like(P)
    band = (f >= 300) & (f <= 4300)
    for j, z in enumerate(P.T):
        ratio = z / N
        if np.mean(ratio[band] > 12) > 0.13:
            hold = 35
        if j > 400 and (not hold):
            N = 0.98 * N + 0.02 * np.minimum(z, 3 * N)
        floor = np.where(band, 0.58 if hold else 0.31, 0.19)
        G[:, j] = np.maximum(floor, 1 - 1.4 / np.maximum(0.01, ratio))
        hold = max(hold - 1, 0)
    return s.istft(A * gaussian_filter(G, (0.75, 1)), fs, nperseg=512, noverlap=352)[1][:len(x)]


def candidates(x):
    # No script timings or guaranteed initial silence in a live 20 s reply.
    w = np.lib.stride_tricks.sliding_window_view(x, 640)[::160]
    power = abs(np.fft.rfft(w * np.hanning(640), axis=1)) ** 2
    rel = db(power / (np.median(power, axis=0) + 1e-13))
    rel -= np.median(rel, axis=1)[:, None]
    score = np.mean(np.maximum(rel[:, 19:192] - 10, 0) ** 1.25, axis=1)
    idx = np.flatnonzero(np.convolve(score, np.ones(15)/15, mode='same') > .85)
    mask = np.zeros(len(x), bool)
    windows = []
    for group in np.split(idx, np.flatnonzero(np.diff(idx) > 45) + 1):
        if len(group) < 6:
            continue
        a, b = max(0, group[0]*160-1760), min(len(x), group[-1]*160+3520)
        mask[a:b] = True
        windows.append([float(a/fs), float(b/fs)])
    return mask, windows


def staff(x, filtered, mask):
    # Dec 23 process.run: gain is computed on raw candidate samples.
    if not mask.any():
        return x.copy()
    gain = 10 ** (min(18, -25-db(np.mean(x[mask]**2)))/20)
    y = filtered * (1 + (gain-1)*uniform_filter1d(mask.astype(float), 1600))
    envelope = maximum_filter1d(abs(y), size=1601)
    return y * uniform_filter1d(np.minimum(1, .86/(envelope+1e-10)), 800)


def write(path, x):
    if not np.isfinite(x).all():
        raise ValueError('non-finite PCM')
    with path.open('xb') as f:
        wavfile.write(f, fs, np.rint(np.clip(x, -1, 32767/32768)*32768).astype('<i2'))


def model_path(root, name):
    hashes = {file: digest for digest, file in
              (line.split() for line in Path(__file__).with_name('models.sha256').read_text().splitlines())}
    file = name+'.bin'
    if file not in hashes:
        raise ValueError('base / small only')
    path = Path(root)/file
    with path.open('rb') as f:
        if hashlib.file_digest(f, 'sha256').hexdigest() != hashes[file]:
            raise ValueError('Whisper SHA256 mismatch')
    return path


def transcribe(path, cfg):
    weights = model_path(cfg['asr_dir'], cfg['model'])
    binary = Path(cfg['asr_dir'])/'whisper-cli'
    target = path.parent/'whisper'
    if target.with_suffix('.json').exists():
        raise FileExistsError(target)
    start = time.monotonic()
    subprocess.run([str(binary), '-m', str(weights), '-l', 'ja', '-t', '2',
                    '-bs', '1', '-bo', '1', '-nf', '-oj', '-of', str(target), '-f', str(path)],
                   stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL,
                   stderr=subprocess.PIPE, timeout=120, check=True)
    segments = json.loads(target.with_suffix('.json').read_text())['transcription']
    return dict(text=''.join(seg['text'] for seg in segments).strip(),
                segments=segments, inference_s=time.monotonic()-start)


def process(folder, cfg, notify, *, on_staff_ready=None, on_staff_failed=None):
    """Stream A post-capture processing.

    Produces `adaptive.wav` and `staff.wav`, immediately fires `on_staff_ready`
    (so staff notification never waits for ASR and never sends transcripts to staff),
    and fires `on_staff_failed` if Stream A audio reading/processing fails so the
    staff notification itself is never lost.
    """
    started = time.monotonic()
    result = dict(provisional=True, model=cfg.get('model', 'small'), source=cfg.get('input', 'raw'),
                  errors=[], text=None, silence='未判定', staff_ready=False)
    staff_dispatched = False
    try:
        rate, data = wavfile.read(folder/'audio.wav')
        if rate != fs or data.dtype != np.int16 or data.shape != (20*fs,):
            raise ValueError('expected 20 s mono PCM16 16 kHz')
        x = data / 32768.
        try:
            notify('音声処理中')
            mask, windows = candidates(x)
            result.update(windows=windows, silence='発話候補あり' if windows else '無言疑い')
            y = adaptive(x)
            write(folder/'adaptive.wav', y)
            staff_path = folder/'staff.wav'
            write(staff_path, staff(x, y, mask))
            result['staff_ready'] = True
            notify('職員通知用音声準備完了', staff_wav=str(staff_path), windows=windows)
            if on_staff_ready is not None:
                staff_dispatched = True
                on_staff_ready(folder, staff_path, windows)
        except Exception as e:
            err = 'staff: ' + repr(e)
            result['errors'].append(err)
            if on_staff_failed is not None and not staff_dispatched:
                staff_dispatched = True
                on_staff_failed(folder, err)
        result['processing_s'] = time.monotonic()-started
        if cfg.get('run_asr', True):
            notify('文字起こし中')
            path = folder / {'raw': 'audio.wav', 'adaptive': 'adaptive.wav'}[cfg['input']]
            result.update(transcribe(path, cfg))
    except Exception as e:
        err = repr(e)
        result['errors'].append(err)
        if on_staff_failed is not None and not staff_dispatched:
            staff_dispatched = True
            on_staff_failed(folder, err)
    result.update(
        unrecognized=not result['text'] or result['text'] in ('(音楽)', '（音楽）', '[音楽]', '[BLANK_AUDIO]'),
        total_s=time.monotonic()-started,
    )
    with (folder/'transcript.json').open('x') as f:
        json.dump(result, f, ensure_ascii=False, indent=2)
    notify('暫定認識', **result)
    return result




def make_whisper_utterance_asr(cfg):
    """Build a real local Whisper ASR callable for RealtimeVADStream utterances.

    Writes each segmented 16 kHz mono PCM16 utterance to a temporary WAV and
    invokes `transcribe()` using the configured SHA256-verified Whisper weights.
    Does not trigger any spoken reply output.
    """
    asr_cfg = dict(asr_dir=cfg['asr_dir'], model=cfg.get('model', 'small'))

    def _asr(pcm_int16):
        if len(pcm_int16) == 0:
            return ''
        with tempfile.TemporaryDirectory(prefix='corridor-utt-') as td:
            wav_path = Path(td) / 'utterance.wav'
            with wav_path.open('wb') as f:
                wavfile.write(f, fs, np.asarray(pcm_int16, dtype='<i2'))
            res = transcribe(wav_path, asr_cfg)
            return str(res.get('text') or '').strip()

    return _asr


def default_template_reply(text):
    """Safe offline intent/template stub for Stream B (no free-form LLM generation)."""
    t = (text or '').strip()
    if not t:
        return dict(intent='unknown', reply=None)
    if any(w in t for w in ('痛い', '苦しい', '転ん', '助け')):
        return dict(intent='distress', reply='職員を呼びますので、そのままお待ちください。')
    if any(w in t for w in ('トイレ', 'お手洗い')):
        return dict(intent='toilet', reply='職員にお伝えしますので、少々お待ちください。')
    if any(w in t for w in ('大丈夫', '平気', '問題ない')):
        return dict(intent='ok', reply='承知しました。お気をつけてお過ごしください。')
    return dict(intent='general', reply='職員にお伝えしますので、そのままお待ちください。')


class RealtimeVADStream:
    """Stream B: real-time VAD utterance splitter + async ASR/template stub.

    - Shares the same single 16 kHz mono PCM16 input stream via ParallelAudioTee.
    - Suppresses robot self-speech via `suppress_until` monotonic guard.
    - Disabled/mock by default (`enabled=False`); never blocks Stream A or sends text to staff.
    """

    def __init__(self, *, enabled=False, rms_threshold=0.015, min_speech_s=0.35,
                 end_silence_s=0.70, max_utterance_s=12.0, asr_fn=None, reply_fn=default_template_reply,
                 reply_player_fn=None, echo_tail_s=0.35, clock=time.monotonic, notify=None,
                 encounter_gen=0, current_gen_fn=None, max_pending_workers=2):
        self.enabled = bool(enabled)
        self.rms_threshold = float(rms_threshold)
        self.min_speech_samples = int(min_speech_s * fs)
        self.end_silence_samples = int(end_silence_s * fs)
        self.max_utterance_samples = int(max_utterance_s * fs)
        self.asr_fn = asr_fn
        self.reply_fn = reply_fn
        self.reply_player_fn = reply_player_fn
        self.echo_tail_s = float(echo_tail_s)
        self.clock = clock
        self.notify = notify or (lambda *a, **kw: None)
        self.encounter_gen = int(encounter_gen)
        self.current_gen_fn = current_gen_fn if current_gen_fn is not None else (lambda: self.encounter_gen)
        self.max_pending_workers = max(1, int(max_pending_workers))
        self.suppress_until = 0.0
        self._suppressing = False
        self._suppress_start = None
        self._overlap_during_suppress = False
        self._in_speech = False
        self._buf = []
        self._buf_samples = 0
        self._silence_samples = 0
        self.utterances = []
        self.suppression_events = []
        self.replies_played = []
        self._workers = []

    def begin_suppression(self, now=None, *, reason='reply'):
        """Begin dynamic ASR suppression synchronized to actual playback start."""
        t = self.clock() if now is None else float(now)
        self._suppressing = True
        self._suppress_start = t
        self._overlap_during_suppress = False
        self._reset_buffer()
        return t

    def end_suppression(self, tail_s=None, now=None, *, reason='reply'):
        """End dynamic ASR suppression after actual playback end + echo tail."""
        t = self.clock() if now is None else float(now)
        tail = self.echo_tail_s if tail_s is None else float(tail_s)
        suppress_end = max(self.suppress_until, t + max(0.0, tail))
        self.suppress_until = suppress_end
        start = self._suppress_start if self._suppress_start is not None else t
        overlap = bool(self._overlap_during_suppress)
        self._suppressing = False
        self._suppress_start = None
        self._overlap_during_suppress = False
        rec = dict(
            reason=reason,
            playback_start=start,
            playback_end=t,
            suppress_start=start,
            suppress_end=suppress_end,
            echo_tail_s=max(0.0, tail),
            overlap_detected=overlap,
        )
        self.suppression_events.append(rec)
        if self.enabled:
            try:
                self.notify('自己音声抑制記録', **rec)
            except TypeError:
                self.notify('自己音声抑制記録')
        return rec

    def mute_for(self, seconds, now=None):
        """Suppress VAD/ASR during robot self-speech + echo tail."""
        base = self.clock() if now is None else float(now)
        self.suppress_until = max(self.suppress_until, base + float(seconds))
        self._reset_buffer()

    def _reset_buffer(self):
        self._in_speech = False
        self._buf = []
        self._buf_samples = 0
        self._silence_samples = 0

    def feed(self, pcm_int16, now=None):
        if not self.enabled or len(pcm_int16) == 0:
            return
        t = self.clock() if now is None else float(now)
        x = pcm_int16.astype(np.float32) / 32768.0
        rms = float(np.sqrt(np.mean(x * x)))
        if self._suppressing or t < self.suppress_until:
            if rms >= self.rms_threshold:
                self._overlap_during_suppress = True
            self._reset_buffer()
            return
        if rms >= self.rms_threshold:
            self._in_speech = True
            self._silence_samples = 0
            self._buf.append(pcm_int16.copy())
            self._buf_samples += len(pcm_int16)
            if self._buf_samples >= self.max_utterance_samples:
                self._flush_utterance()
        elif self._in_speech:
            self._buf.append(pcm_int16.copy())
            self._buf_samples += len(pcm_int16)
            self._silence_samples += len(pcm_int16)
            if self._silence_samples >= self.end_silence_samples:
                self._flush_utterance()

    def finish(self, *, wait=True):
        if self._in_speech and self._buf_samples >= self.min_speech_samples:
            self._flush_utterance()
        if wait:
            for w in list(self._workers):
                w.join(timeout=2.0)

    def _is_stale(self):
        return int(self.current_gen_fn()) != self.encounter_gen

    def _flush_utterance(self):
        if self._buf_samples < self.min_speech_samples:
            self._reset_buffer()
            return
        segment = np.concatenate(self._buf)
        self._reset_buffer()
        if self._is_stale():
            self.notify('旧遭遇ASR結果破棄', encounter_gen=self.encounter_gen,
                        current_gen=int(self.current_gen_fn()))
            return
        self._workers = [w for w in self._workers if w.is_alive()]
        if len(self._workers) >= self.max_pending_workers:
            self.notify('発話区間ワーカー上限超過', active_workers=len(self._workers),
                        max_pending_workers=self.max_pending_workers)
            return

        def worker(audio=segment):
            try:
                if self._is_stale():
                    self.notify('旧遭遇ASR結果破棄', encounter_gen=self.encounter_gen,
                                current_gen=int(self.current_gen_fn()))
                    return
                text = self.asr_fn(audio) if self.asr_fn else ''
                if self._is_stale():
                    self.notify('旧遭遇ASR結果破棄', encounter_gen=self.encounter_gen,
                                current_gen=int(self.current_gen_fn()), text=text)
                    return
                intent_info = self.reply_fn(text) if self.reply_fn else dict(intent='disabled', reply=None)
                item = dict(samples=len(audio), duration_s=round(len(audio)/fs, 3),
                            text=text, encounter_gen=self.encounter_gen, **intent_info)
                self.utterances.append(item)
                self.notify('発話区間暫定処理', **item)
                if (self.reply_player_fn is not None
                        and not self._is_stale()
                        and intent_info.get('reply')
                        and intent_info.get('intent') not in (None, 'unknown', 'disabled')):
                    p_start = self.begin_suppression(reason=intent_info['intent'])
                    try:
                        play_meta = self.reply_player_fn(intent_info)
                        sup = self.end_suppression(self.echo_tail_s, reason=intent_info['intent'])
                        rec = dict(intent=intent_info['intent'], reply=intent_info['reply'],
                                   playback_meta=play_meta, **sup)
                        self.replies_played.append(rec)
                        self.notify('自動返答再生完了', **rec)
                    except Exception as play_exc:
                        self.end_suppression(0.0, reason=f"{intent_info['intent']}_failed")
                        self.notify('自動返答再生エラー', intent=intent_info['intent'],
                                    playback_start=p_start, error=repr(play_exc))
            except Exception as e:
                self.notify('発話区間処理エラー', error=repr(e))

        th = threading.Thread(target=worker, daemon=True)
        self._workers.append(th)
        th.start()


class ParallelAudioTee:
    """Distribute a single 16 kHz mono PCM16 input to Stream A (20s raw+staff) and Stream B (VAD/ASR)."""

    def __init__(self, target_samples=20*fs, stream_b=None):
        self.target_samples = int(target_samples)
        self.stream_b = stream_b
        self._chunks = []
        self._count = 0

    def feed_bytes(self, pcm_bytes, now=None):
        samples = np.frombuffer(pcm_bytes, dtype='<i2')
        if len(samples) == 0:
            return
        if self._count < self.target_samples:
            take = min(len(samples), self.target_samples - self._count)
            self._chunks.append(samples[:take].copy())
            self._count += take
        if self.stream_b is not None:
            self.stream_b.feed(samples, now=now)

    def finalize_raw(self, folder):
        raw = np.concatenate(self._chunks) if self._chunks else np.zeros(0, dtype='<i2')
        if len(raw) < self.target_samples:
            raw = np.pad(raw, (0, self.target_samples - len(raw)))
        path = Path(folder) / 'audio.wav'
        with path.open('xb') as f:
            wavfile.write(f, fs, raw[:self.target_samples])
        if self.stream_b is not None:
            self.stream_b.finish()
        return path
