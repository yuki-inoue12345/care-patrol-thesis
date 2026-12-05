"""One-shot prompt playback and reply recording after a confirmed stop."""

from __future__ import annotations

from datetime import datetime
from enum import Enum
import math
import os
from pathlib import Path
import shutil
import subprocess
from time import monotonic
from typing import Any, Callable, Optional
from uuid import uuid4
import wave


class InteractionState(str, Enum):
    """States kept separate from navigation stop confirmation."""

    WAITING_FOR_STOP = 'waiting_for_stop'
    PERSON_CHECK_REQUIRED = 'person_check_required'
    PROMPT_PLAYING = 'prompt_playing'
    RECORDING = 'recording'
    COMPLETED = 'completed'
    PLAYBACK_FAILED = 'playback_failed'
    RECORDING_FAILED = 'recording_failed'
    SAFETY_ABORTED = 'safety_aborted'


class AudioProcessError(RuntimeError):
    """Raised when an audio subprocess cannot complete successfully."""


def validate_wav_file(
    path: Path,
    *,
    minimum_duration_sec: float = 0.0,
    maximum_duration_sec: Optional[float] = None,
    minimum_data_bytes: int = 1,
    maximum_data_bytes: Optional[int] = None,
    expected_sample_rate: Optional[int] = None,
    expected_channels: Optional[int] = None,
    expected_sample_width_bytes: Optional[int] = None,
) -> dict[str, Any]:
    """Validate PCM WAV structure and return measured properties."""
    resolved = Path(path).expanduser()
    if not resolved.is_file():
        raise AudioProcessError(f'WAV file does not exist: {resolved}')
    try:
        with wave.open(str(resolved), 'rb') as wav_file:
            frames = wav_file.getnframes()
            sample_rate = wav_file.getframerate()
            channels = wav_file.getnchannels()
            sample_width = wav_file.getsampwidth()
            compression_type = wav_file.getcomptype()
            expected_data_bytes = frames * channels * sample_width
            pcm_data = wav_file.readframes(frames + 1)
    except (wave.Error, OSError) as exc:
        raise AudioProcessError(f'invalid WAV file {resolved}: {exc}') from exc
    if sample_rate <= 0:
        raise AudioProcessError(f'invalid WAV sample rate: {sample_rate}')
    if compression_type != 'NONE':
        raise AudioProcessError(
            f'WAV compression must be PCM/NONE, got {compression_type}'
        )
    expected_values = (
        ('sample rate', sample_rate, expected_sample_rate),
        ('channels', channels, expected_channels),
        ('sample width', sample_width, expected_sample_width_bytes),
    )
    for label, actual, expected in expected_values:
        if expected is not None and actual != expected:
            raise AudioProcessError(
                f'WAV {label} mismatch: expected {expected}, got {actual}'
            )
    data_bytes = len(pcm_data)
    if data_bytes != expected_data_bytes:
        raise AudioProcessError(
            'WAV PCM data is truncated or inconsistent with its header: '
            f'header={expected_data_bytes} bytes, read={data_bytes} bytes'
        )
    frame_size = channels * sample_width
    if frame_size <= 0 or data_bytes % frame_size:
        raise AudioProcessError(
            f'WAV PCM data does not contain complete sample frames: {data_bytes} bytes'
        )
    actual_frames = data_bytes // frame_size
    if actual_frames != frames:
        raise AudioProcessError(
            f'WAV frame count mismatch: header={frames}, read={actual_frames}'
        )
    duration_sec = actual_frames / float(sample_rate)
    if data_bytes < minimum_data_bytes:
        raise AudioProcessError(
            f'WAV data is too small: {data_bytes} < {minimum_data_bytes} bytes'
        )
    if maximum_data_bytes is not None and data_bytes > maximum_data_bytes:
        raise AudioProcessError(
            f'WAV data is too large: {data_bytes} > {maximum_data_bytes} bytes'
        )
    if duration_sec < minimum_duration_sec:
        raise AudioProcessError(
            f'WAV duration is too short: {duration_sec:.3f} < '
            f'{minimum_duration_sec:.3f} sec'
        )
    if maximum_duration_sec is not None and duration_sec > maximum_duration_sec:
        raise AudioProcessError(
            f'WAV duration is too long: {duration_sec:.3f} > '
            f'{maximum_duration_sec:.3f} sec'
        )
    return {
        'path': resolved,
        'duration_sec': duration_sec,
        'data_bytes': data_bytes,
        'frames': actual_frames,
        'header_frames': frames,
        'header_data_bytes': expected_data_bytes,
        'sample_rate': sample_rate,
        'channels': channels,
        'sample_width_bytes': sample_width,
        'compression_type': compression_type,
    }


def _terminate_and_reap(
    process: subprocess.Popen[Any],
    *,
    wait_timeout_sec: float = 0.2,
) -> None:
    """Bound process cleanup so a ROS callback cannot block indefinitely."""
    if process.poll() is not None:
        process.wait(timeout=0.0)
        return
    terminate_error = None
    try:
        process.terminate()
    except Exception as exc:
        terminate_error = exc
    try:
        if terminate_error is None:
            process.wait(timeout=wait_timeout_sec)
        else:
            raise subprocess.TimeoutExpired('terminate failed', wait_timeout_sec)
    except subprocess.TimeoutExpired:
        process.kill()
        process.wait(timeout=wait_timeout_sec)
    if terminate_error is not None:
        raise terminate_error


def _resolve_executable(command: str) -> str:
    candidate = Path(command).expanduser()
    if candidate.is_absolute():
        if not candidate.is_file() or not os.access(candidate, os.X_OK):
            raise AudioProcessError(f'audio executable is unavailable: {candidate}')
        return str(candidate)
    resolved = shutil.which(command)
    if not resolved:
        raise AudioProcessError(f'audio executable is unavailable: {command}')
    return resolved


class CvlcAudioPlayer:
    """Play one local WAV and report actual process completion."""

    def __init__(
        self,
        *,
        command: str,
        audio_path: str,
        volume_percent: int,
        timeout_margin_sec: float,
        clock: Callable[[], float] = monotonic,
    ) -> None:
        if not 0 <= volume_percent <= 200:
            raise ValueError('volume_percent must be in [0, 200]')
        if timeout_margin_sec <= 0.0:
            raise ValueError('timeout_margin_sec must be positive')
        self.command = command
        self.audio_path = Path(audio_path).expanduser()
        self.volume_percent = int(volume_percent)
        self.timeout_margin_sec = float(timeout_margin_sec)
        self._clock = clock
        self._process: Optional[subprocess.Popen[Any]] = None
        self._deadline: Optional[float] = None

    def preflight(self) -> None:
        _resolve_executable(self.command)
        validate_wav_file(self.audio_path, minimum_data_bytes=1)

    def start(self) -> None:
        if self._process is not None:
            raise AudioProcessError('prompt playback was already started')
        executable = _resolve_executable(self.command)
        metadata = validate_wav_file(self.audio_path, minimum_data_bytes=1)
        self._process = subprocess.Popen(
            [
                executable,
                '--play-and-exit',
                '--no-video',
                '--quiet',
                f'--gain={self.volume_percent / 100.0:.2f}',
                str(self.audio_path),
            ],
            stdin=subprocess.DEVNULL,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            close_fds=True,
        )
        self._deadline = (
            self._clock() + metadata['duration_sec'] + self.timeout_margin_sec
        )

    def poll(self) -> Optional[bool]:
        if self._process is None:
            raise AudioProcessError('prompt playback has not started')
        return_code = self._process.poll()
        if return_code is None:
            if self._deadline is not None and self._clock() >= self._deadline:
                _terminate_and_reap(self._process)
                raise AudioProcessError(
                    'prompt playback timed out after audio duration plus '
                    f'{self.timeout_margin_sec:.3f} sec margin'
                )
            return None
        if return_code != 0:
            raise AudioProcessError(
                f'prompt player exited with status {return_code}'
            )
        return True

    def close(self) -> None:
        if self._process is None:
            return
        _terminate_and_reap(self._process)


class ArecordWavRecorder:
    """Record one reply with ALSA arecord and validate the resulting WAV."""

    def __init__(
        self,
        *,
        command: str,
        device: str,
        output_directory: str,
        duration_sec: float,
        sample_rate: int,
        channels: int,
        minimum_data_bytes: int,
        timeout_margin_sec: float,
        clock: Callable[[], float] = monotonic,
    ) -> None:
        if duration_sec <= 0.0:
            raise ValueError('duration_sec must be positive')
        if sample_rate <= 0:
            raise ValueError('sample_rate must be positive')
        if channels < 1:
            raise ValueError('channels must be at least 1')
        if minimum_data_bytes < 1:
            raise ValueError('minimum_data_bytes must be at least 1')
        if timeout_margin_sec <= 0.0:
            raise ValueError('timeout_margin_sec must be positive')
        self.command = command
        self.device = device
        self.output_directory = Path(output_directory).expanduser()
        self.duration_sec = float(duration_sec)
        self.sample_rate = int(sample_rate)
        self.channels = int(channels)
        self.minimum_data_bytes = int(minimum_data_bytes)
        self.timeout_margin_sec = float(timeout_margin_sec)
        self._clock = clock
        self.output_path: Optional[Path] = None
        self.partial_path: Optional[Path] = None
        self.result_metadata: Optional[dict[str, Any]] = None
        self._process: Optional[subprocess.Popen[Any]] = None
        self._deadline: Optional[float] = None

    def preflight(self) -> None:
        _resolve_executable(self.command)
        self.output_directory.mkdir(parents=True, exist_ok=True)
        if not os.access(self.output_directory, os.W_OK):
            raise AudioProcessError(
                f'recording directory is not writable: {self.output_directory}'
            )

    def _new_output_path(self) -> Path:
        timestamp = datetime.now().astimezone().strftime('%Y%m%d_%H%M%S_%f')
        return self.output_directory / (
            f'care_patrol_reply_{timestamp}_{uuid4().hex[:8]}.wav'
        )

    def start(self) -> Path:
        if self._process is not None:
            raise AudioProcessError('reply recording was already started')
        executable = _resolve_executable(self.command)
        self.output_directory.mkdir(parents=True, exist_ok=True)
        self.output_path = self._new_output_path()
        self.partial_path = self.output_path.with_suffix('.wav.part')
        if self.output_path.exists():
            raise AudioProcessError(
                f'refusing to overwrite recording: {self.output_path}'
            )
        if self.partial_path.exists():
            raise AudioProcessError(
                f'refusing to overwrite partial recording: {self.partial_path}'
            )
        arguments = [
            executable,
            '--quiet',
            '--file-type', 'wav',
            '--format', 'S16_LE',
            '--rate', str(self.sample_rate),
            '--channels', str(self.channels),
            '--duration', str(int(math.ceil(self.duration_sec))),
        ]
        if self.device:
            arguments.extend(['--device', self.device])
        arguments.append(str(self.partial_path))
        self._process = subprocess.Popen(
            arguments,
            stdin=subprocess.DEVNULL,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.PIPE,
            text=True,
            close_fds=True,
        )
        self._deadline = (
            self._clock() + math.ceil(self.duration_sec) + self.timeout_margin_sec
        )
        return self.output_path

    def poll(self) -> Optional[Path]:
        if (
            self._process is None
            or self.output_path is None
            or self.partial_path is None
        ):
            raise AudioProcessError('reply recording has not started')
        return_code = self._process.poll()
        if return_code is None:
            if self._deadline is not None and self._clock() >= self._deadline:
                _terminate_and_reap(self._process)
                raise AudioProcessError(
                    'reply recording timed out after configured duration plus '
                    f'{self.timeout_margin_sec:.3f} sec margin; partial file retained: '
                    f'{self.partial_path}'
                )
            return None
        stderr = ''
        if self._process.stderr is not None:
            stderr = self._process.stderr.read().strip()
        if return_code != 0:
            detail = f': {stderr}' if stderr else ''
            raise AudioProcessError(
                f'recorder exited with status {return_code}{detail}'
            )
        # arecord records whole seconds.  Allow scheduling/header tolerance but
        # reject an empty or materially truncated result.
        minimum_duration = max(0.0, self.duration_sec - 0.5)
        maximum_duration = math.ceil(self.duration_sec) + 0.5
        maximum_data_bytes = int(
            maximum_duration * self.sample_rate * self.channels * 2
        )
        self.result_metadata = validate_wav_file(
            self.partial_path,
            minimum_duration_sec=minimum_duration,
            maximum_duration_sec=maximum_duration,
            minimum_data_bytes=self.minimum_data_bytes,
            maximum_data_bytes=maximum_data_bytes,
            expected_sample_rate=self.sample_rate,
            expected_channels=self.channels,
            expected_sample_width_bytes=2,
        )
        self.partial_path.replace(self.output_path)
        self.result_metadata['path'] = self.output_path
        return self.output_path

    def close(self) -> None:
        if self._process is None:
            return
        _terminate_and_reap(self._process)


class SingleInteractionSequence:
    """Enforce prompt completion before starting one reply recording."""

    def __init__(
        self,
        *,
        player: Any,
        recorder: Any,
        person_check_mode: str,
        transition_callback: Optional[
            Callable[[InteractionState, str, bool], None]
        ] = None,
    ) -> None:
        if person_check_mode not in {'disabled', 'confirmed_test'}:
            raise ValueError(
                'person_check_mode must be "disabled" or "confirmed_test"'
            )
        self.player = player
        self.recorder = recorder
        self.person_check_mode = person_check_mode
        self.transition_callback = transition_callback
        self.state = InteractionState.WAITING_FOR_STOP
        self.recording_path: Optional[Path] = None

    def _transition(
        self, state: InteractionState, message: str, *, error: bool = False
    ) -> None:
        self.state = state
        if self.transition_callback is not None:
            self.transition_callback(state, message, error)

    def confirm_stop(self) -> None:
        if self.state is not InteractionState.WAITING_FOR_STOP:
            return
        if self.person_check_mode == 'disabled':
            self._transition(
                InteractionState.PERSON_CHECK_REQUIRED,
                'stop is confirmed; staff/person classification is not implemented, '
                'so prompt playback is blocked',
            )
            return
        try:
            self.player.start()
        except Exception as exc:
            self._transition(
                InteractionState.PLAYBACK_FAILED,
                f'prompt playback failed to start: {type(exc).__name__}: {exc}',
                error=True,
            )
            return
        self._transition(
            InteractionState.PROMPT_PLAYING,
            'test-only person confirmation accepted; prompt playback started once',
        )

    def poll(self) -> None:
        if self.state is InteractionState.PROMPT_PLAYING:
            try:
                completed = self.player.poll()
            except Exception as exc:
                self._transition(
                    InteractionState.PLAYBACK_FAILED,
                    f'prompt playback failed: {type(exc).__name__}: {exc}',
                    error=True,
                )
                return
            if completed is None:
                return
            try:
                self.recording_path = Path(self.recorder.start())
            except Exception as exc:
                self._transition(
                    InteractionState.RECORDING_FAILED,
                    f'reply recording failed to start after playback completion: '
                    f'{type(exc).__name__}: {exc}',
                    error=True,
                )
                return
            self._transition(
                InteractionState.RECORDING,
                f'prompt playback completed; reply recording started once: '
                f'{self.recording_path}',
            )
            return

        if self.state is InteractionState.RECORDING:
            try:
                completed_path = self.recorder.poll()
            except Exception as exc:
                self._transition(
                    InteractionState.RECORDING_FAILED,
                    f'reply recording failed: {type(exc).__name__}: {exc}',
                    error=True,
                )
                return
            if completed_path is None:
                return
            self.recording_path = Path(completed_path)
            metadata = getattr(self.recorder, 'result_metadata', None)
            suffix = f'; validation={metadata}' if metadata else ''
            self._transition(
                InteractionState.COMPLETED,
                f'reply recording saved successfully: {self.recording_path}{suffix}; '
                'recording success does not prove that a person replied; '
                'automatic patrol resume remains disabled',
            )

    @property
    def active(self) -> bool:
        return self.state in {
            InteractionState.PROMPT_PLAYING,
            InteractionState.RECORDING,
        }

    def abort(self, reason: str) -> None:
        if not self.active:
            return
        cleanup_errors = self._close_resources()
        detail = (
            '; cleanup errors: ' + '; '.join(cleanup_errors)
            if cleanup_errors else ''
        )
        self._transition(
            InteractionState.SAFETY_ABORTED,
            f'audio interaction aborted because stop safety was lost: {reason}{detail}',
            error=True,
        )

    def _close_resources(self) -> list[str]:
        errors = []
        for label, resource in (
            ('player', self.player),
            ('recorder', self.recorder),
        ):
            try:
                resource.close()
            except Exception as exc:
                errors.append(f'{label}: {type(exc).__name__}: {exc}')
        return errors

    def close(self) -> None:
        errors = self._close_resources()
        if errors:
            raise AudioProcessError('; '.join(errors))
