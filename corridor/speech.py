"""Post-capture only. No ROS interface. Input WAVs are never rewritten."""
from pathlib import Path
import hashlib
import json
import os
import subprocess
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


def process(folder, cfg, notify):
    started = time.monotonic()
    result = dict(provisional=True, model=cfg['model'], source=cfg['input'],
                  errors=[], text=None, silence='未判定')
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
            write(folder/'staff.wav', staff(x, y, mask))
        except Exception as e:
            result['errors'].append('staff: '+repr(e))
        result['processing_s'] = time.monotonic()-started
        notify('文字起こし中')
        path = folder / {'raw': 'audio.wav', 'adaptive': 'adaptive.wav'}[cfg['input']]
        result.update(transcribe(path, cfg))
    except Exception as e:
        result['errors'].append(repr(e))
    result.update(unrecognized=not result['text'] or result['text'] in ('(音楽)', '（音楽）', '[音楽]', '[BLANK_AUDIO]'), total_s=time.monotonic()-started)
    with (folder/'transcript.json').open('x') as f:
        json.dump(result, f, ensure_ascii=False, indent=2)
    notify('暫定認識', **result)
    return result
