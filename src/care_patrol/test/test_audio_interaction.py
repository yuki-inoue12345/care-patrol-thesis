from pathlib import Path
import subprocess
import tempfile
import unittest
from unittest.mock import patch
import wave

from care_patrol.audio_interaction import (
    ArecordWavRecorder,
    AudioProcessError,
    CvlcAudioPlayer,
    InteractionState,
    SingleInteractionSequence,
    validate_wav_file,
)


class FakePlayer:

    def __init__(
        self, polls=None, start_error=None, poll_error=None, close_error=None
    ):
        self.polls = list(polls or [True])
        self.start_error = start_error
        self.poll_error = poll_error
        self.close_error = close_error
        self.start_count = 0
        self.close_count = 0

    def start(self):
        self.start_count += 1
        if self.start_error:
            raise self.start_error

    def poll(self):
        if self.poll_error:
            raise self.poll_error
        return self.polls.pop(0)

    def close(self):
        self.close_count += 1
        if self.close_error:
            raise self.close_error


class FakeRecorder:

    def __init__(self, output_path, polls=None, start_error=None, poll_error=None):
        self.output_path = Path(output_path)
        self.polls = list(polls or [self.output_path])
        self.start_error = start_error
        self.poll_error = poll_error
        self.start_count = 0
        self.close_count = 0
        self.result_metadata = {
            'duration_sec': 10.0,
            'data_bytes': 320000,
        }

    def start(self):
        self.start_count += 1
        if self.start_error:
            raise self.start_error
        return self.output_path

    def poll(self):
        if self.poll_error:
            raise self.poll_error
        return self.polls.pop(0)

    def close(self):
        self.close_count += 1


class TestSingleInteractionSequence(unittest.TestCase):

    def test_disabled_person_check_blocks_prompt_and_recording(self):
        player = FakePlayer()
        recorder = FakeRecorder('/tmp/not-created.wav')
        sequence = SingleInteractionSequence(
            player=player,
            recorder=recorder,
            person_check_mode='disabled',
        )

        sequence.confirm_stop()
        sequence.poll()

        self.assertEqual(sequence.state, InteractionState.PERSON_CHECK_REQUIRED)
        self.assertEqual(player.start_count, 0)
        self.assertEqual(recorder.start_count, 0)

    def test_playback_must_finish_before_recording_starts(self):
        player = FakePlayer(polls=[None, True])
        recorder = FakeRecorder('/tmp/reply.wav', polls=[None, Path('/tmp/reply.wav')])
        sequence = SingleInteractionSequence(
            player=player,
            recorder=recorder,
            person_check_mode='confirmed_test',
        )

        sequence.confirm_stop()
        sequence.confirm_stop()
        self.assertEqual(sequence.state, InteractionState.PROMPT_PLAYING)
        self.assertEqual(player.start_count, 1)
        self.assertEqual(recorder.start_count, 0)

        sequence.poll()
        self.assertEqual(sequence.state, InteractionState.PROMPT_PLAYING)
        self.assertEqual(recorder.start_count, 0)

        sequence.poll()
        self.assertEqual(sequence.state, InteractionState.RECORDING)
        self.assertEqual(recorder.start_count, 1)

        sequence.poll()
        self.assertEqual(sequence.state, InteractionState.RECORDING)
        sequence.poll()
        self.assertEqual(sequence.state, InteractionState.COMPLETED)
        self.assertEqual(sequence.recording_path, Path('/tmp/reply.wav'))
        self.assertEqual(player.start_count, 1)
        self.assertEqual(recorder.start_count, 1)

    def test_playback_failure_never_starts_recording(self):
        player = FakePlayer(poll_error=AudioProcessError('mock playback failure'))
        recorder = FakeRecorder('/tmp/not-created.wav')
        sequence = SingleInteractionSequence(
            player=player,
            recorder=recorder,
            person_check_mode='confirmed_test',
        )

        sequence.confirm_stop()
        sequence.poll()

        self.assertEqual(sequence.state, InteractionState.PLAYBACK_FAILED)
        self.assertEqual(recorder.start_count, 0)

    def test_missing_microphone_style_start_failure_is_terminal(self):
        player = FakePlayer()
        recorder = FakeRecorder(
            '/tmp/not-created.wav',
            start_error=AudioProcessError('mock ALSA device missing'),
        )
        sequence = SingleInteractionSequence(
            player=player,
            recorder=recorder,
            person_check_mode='confirmed_test',
        )

        sequence.confirm_stop()
        sequence.poll()

        self.assertEqual(sequence.state, InteractionState.RECORDING_FAILED)
        self.assertEqual(recorder.start_count, 1)

    def test_close_releases_player_and_recorder(self):
        player = FakePlayer()
        recorder = FakeRecorder('/tmp/reply.wav')
        sequence = SingleInteractionSequence(
            player=player,
            recorder=recorder,
            person_check_mode='confirmed_test',
        )

        sequence.close()

        self.assertEqual(player.close_count, 1)
        self.assertEqual(recorder.close_count, 1)

    def test_player_close_failure_does_not_skip_recorder_close(self):
        player = FakePlayer(close_error=RuntimeError('mock close failure'))
        recorder = FakeRecorder('/tmp/reply.wav')
        sequence = SingleInteractionSequence(
            player=player,
            recorder=recorder,
            person_check_mode='confirmed_test',
        )

        with self.assertRaisesRegex(AudioProcessError, 'mock close failure'):
            sequence.close()

        self.assertEqual(player.close_count, 1)
        self.assertEqual(recorder.close_count, 1)

    def test_safety_abort_closes_both_resources_and_is_terminal(self):
        player = FakePlayer(polls=[None])
        recorder = FakeRecorder('/tmp/reply.wav')
        sequence = SingleInteractionSequence(
            player=player,
            recorder=recorder,
            person_check_mode='confirmed_test',
        )
        sequence.confirm_stop()

        sequence.abort('stop hold was released')

        self.assertEqual(sequence.state, InteractionState.SAFETY_ABORTED)
        self.assertEqual(player.close_count, 1)
        self.assertEqual(recorder.close_count, 1)
        sequence.poll()
        self.assertEqual(recorder.start_count, 0)


class TestWavValidation(unittest.TestCase):

    def test_valid_wav_reports_duration_and_data_size(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'reply.wav'
            with wave.open(str(path), 'wb') as wav_file:
                wav_file.setnchannels(1)
                wav_file.setsampwidth(2)
                wav_file.setframerate(16000)
                wav_file.writeframes(b'\x00\x00' * 16000)

            metadata = validate_wav_file(
                path,
                minimum_duration_sec=0.9,
                minimum_data_bytes=30000,
            )

            self.assertAlmostEqual(metadata['duration_sec'], 1.0)
            self.assertEqual(metadata['data_bytes'], 32000)

    def test_format_mismatch_is_rejected(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'wrong-rate.wav'
            with wave.open(str(path), 'wb') as wav_file:
                wav_file.setnchannels(2)
                wav_file.setsampwidth(1)
                wav_file.setframerate(8000)
                wav_file.writeframes(b'\x00' * 16000)

            with self.assertRaisesRegex(AudioProcessError, 'sample rate mismatch'):
                validate_wav_file(
                    path,
                    expected_sample_rate=16000,
                    expected_channels=1,
                    expected_sample_width_bytes=2,
                )

    def test_truncated_wav_is_rejected(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'short.wav'
            with wave.open(str(path), 'wb') as wav_file:
                wav_file.setnchannels(1)
                wav_file.setsampwidth(2)
                wav_file.setframerate(16000)
                wav_file.writeframes(b'\x00\x00' * 100)

            with self.assertRaisesRegex(AudioProcessError, 'too small'):
                validate_wav_file(path, minimum_data_bytes=1000)

    def test_header_preserving_pcm_truncation_is_rejected(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'header-says-ten-seconds.wav'
            with wave.open(str(path), 'wb') as wav_file:
                wav_file.setnchannels(1)
                wav_file.setsampwidth(2)
                wav_file.setframerate(16000)
                wav_file.writeframes(b'\x00\x00' * 160000)
            with path.open('r+b') as truncated:
                truncated.truncate(244)

            with self.assertRaisesRegex(
                AudioProcessError, 'truncated or inconsistent'
            ):
                validate_wav_file(
                    path,
                    minimum_duration_sec=9.5,
                    minimum_data_bytes=300000,
                    expected_sample_rate=16000,
                    expected_channels=1,
                    expected_sample_width_bytes=2,
                )


class HangingProcess:

    def __init__(self, *, exit_on_terminate=False, terminate_error=None):
        self.returncode = None
        self.exit_on_terminate = exit_on_terminate
        self.terminate_error = terminate_error
        self.terminate_count = 0
        self.kill_count = 0
        self.wait_count = 0
        self.stderr = None

    def poll(self):
        return self.returncode

    def terminate(self):
        self.terminate_count += 1
        if self.terminate_error:
            raise self.terminate_error
        if self.exit_on_terminate:
            self.returncode = -15

    def kill(self):
        self.kill_count += 1
        self.returncode = -9

    def wait(self, timeout=None):
        self.wait_count += 1
        if self.returncode is None:
            raise subprocess.TimeoutExpired('mock', timeout)
        return self.returncode


class TestAudioProcessWatchdogs(unittest.TestCase):

    def _write_wav(self, path, *, rate=16000, channels=1, width=2, frames=16000):
        with wave.open(str(path), 'wb') as wav_file:
            wav_file.setnchannels(channels)
            wav_file.setsampwidth(width)
            wav_file.setframerate(rate)
            wav_file.writeframes(b'\x00' * frames * channels * width)

    def test_playback_hang_is_killed_and_not_completed(self):
        with tempfile.TemporaryDirectory() as directory:
            audio_path = Path(directory) / 'prompt.wav'
            self._write_wav(audio_path)
            now = [100.0]
            process = HangingProcess()
            player = CvlcAudioPlayer(
                command='/bin/true',
                audio_path=str(audio_path),
                volume_percent=100,
                timeout_margin_sec=0.5,
                clock=lambda: now[0],
            )
            with patch('care_patrol.audio_interaction.subprocess.Popen', return_value=process):
                player.start()
                now[0] = 101.6
                with self.assertRaisesRegex(AudioProcessError, 'timed out'):
                    player.poll()
                player.close()
                player.close()

            self.assertEqual(process.terminate_count, 1)
            self.assertEqual(process.kill_count, 1)
            self.assertIsNotNone(process.returncode)

    def test_recording_hang_is_killed_and_keeps_only_partial_name(self):
        with tempfile.TemporaryDirectory() as directory:
            now = [200.0]
            process = HangingProcess()
            recorder = ArecordWavRecorder(
                command='/bin/true',
                device='',
                output_directory=directory,
                duration_sec=1.0,
                sample_rate=16000,
                channels=1,
                minimum_data_bytes=100,
                timeout_margin_sec=0.5,
                clock=lambda: now[0],
            )
            with patch('care_patrol.audio_interaction.subprocess.Popen', return_value=process):
                output_path = recorder.start()
                recorder.partial_path.touch()
                now[0] = 201.6
                with self.assertRaisesRegex(AudioProcessError, 'timed out'):
                    recorder.poll()
                recorder.close()
                recorder.close()

            self.assertFalse(output_path.exists())
            self.assertTrue(recorder.partial_path.exists())
            self.assertEqual(recorder.partial_path.suffix, '.part')
            self.assertEqual(process.terminate_count, 1)
            self.assertEqual(process.kill_count, 1)

    def test_invalid_partial_recording_is_never_promoted(self):
        with tempfile.TemporaryDirectory() as directory:
            process = HangingProcess()
            process.returncode = 0
            recorder = ArecordWavRecorder(
                command='/bin/true',
                device='',
                output_directory=directory,
                duration_sec=1.0,
                sample_rate=16000,
                channels=1,
                minimum_data_bytes=100,
                timeout_margin_sec=0.5,
            )
            with patch('care_patrol.audio_interaction.subprocess.Popen', return_value=process):
                output_path = recorder.start()
                self._write_wav(recorder.partial_path, rate=8000, frames=8000)
                with self.assertRaisesRegex(AudioProcessError, 'sample rate mismatch'):
                    recorder.poll()

            self.assertFalse(output_path.exists())
            self.assertTrue(recorder.partial_path.exists())

    def test_valid_partial_recording_is_atomically_promoted(self):
        with tempfile.TemporaryDirectory() as directory:
            process = HangingProcess()
            process.returncode = 0
            recorder = ArecordWavRecorder(
                command='/bin/true',
                device='',
                output_directory=directory,
                duration_sec=1.0,
                sample_rate=16000,
                channels=1,
                minimum_data_bytes=30000,
                timeout_margin_sec=0.5,
            )
            with patch('care_patrol.audio_interaction.subprocess.Popen', return_value=process):
                output_path = recorder.start()
                self._write_wav(recorder.partial_path)
                completed = recorder.poll()

            self.assertEqual(completed, output_path)
            self.assertTrue(output_path.exists())
            self.assertFalse(recorder.partial_path.exists())
            self.assertEqual(recorder.result_metadata['sample_rate'], 16000)
            self.assertEqual(recorder.result_metadata['channels'], 1)
            self.assertEqual(recorder.result_metadata['sample_width_bytes'], 2)

    def test_header_preserving_truncated_partial_is_never_promoted(self):
        with tempfile.TemporaryDirectory() as directory:
            process = HangingProcess()
            process.returncode = 0
            recorder = ArecordWavRecorder(
                command='/bin/true',
                device='',
                output_directory=directory,
                duration_sec=10.0,
                sample_rate=16000,
                channels=1,
                minimum_data_bytes=300000,
                timeout_margin_sec=0.5,
            )
            with patch(
                'care_patrol.audio_interaction.subprocess.Popen',
                return_value=process,
            ):
                output_path = recorder.start()
                self._write_wav(recorder.partial_path, frames=160000)
                with recorder.partial_path.open('r+b') as truncated:
                    truncated.truncate(244)
                with self.assertRaisesRegex(
                    AudioProcessError, 'truncated or inconsistent'
                ):
                    recorder.poll()

            self.assertFalse(output_path.exists())
            self.assertTrue(recorder.partial_path.exists())

    def test_subprocess_cleanup_exception_still_closes_recorder(self):
        process = HangingProcess(terminate_error=OSError('mock terminate failure'))
        player = CvlcAudioPlayer(
            command='/bin/true',
            audio_path='/unused/prompt.wav',
            volume_percent=100,
            timeout_margin_sec=0.5,
        )
        player._process = process
        recorder = FakeRecorder('/tmp/reply.wav')
        sequence = SingleInteractionSequence(
            player=player,
            recorder=recorder,
            person_check_mode='confirmed_test',
        )

        with self.assertRaisesRegex(AudioProcessError, 'mock terminate failure'):
            sequence.close()

        self.assertEqual(recorder.close_count, 1)
        self.assertEqual(process.kill_count, 1)
        self.assertIsNotNone(process.returncode)


if __name__ == '__main__':
    unittest.main()
