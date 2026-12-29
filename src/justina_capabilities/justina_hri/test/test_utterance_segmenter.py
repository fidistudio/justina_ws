# Copyright 2026 Fidel Martinez
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.


"""UtteranceSegmenter with a scripted detector, and with Silero on a real WAV."""

from pathlib import Path
import wave

from justina_hri.utterance_segmenter import UtteranceSegmenter
from justina_hri.vad import SAMPLE_RATE, WINDOW_SAMPLES
import numpy as np
import pytest

SPEECH_WAV = Path(__file__).resolve().parent / 'data' / 'speech_16k.wav'


class ScriptedDetector:
    """Says a block is speech when its first sample is not zero."""

    def probability(self, frame):
        return 1.0 if frame[0] else 0.0

    def reset(self):
        pass


def blocks(pattern: str) -> list[np.ndarray]:
    """One 32 ms block per character: 's' speech, '.' silence."""
    value = {'s': 1000, '.': 0}
    return [np.full(WINDOW_SAMPLES, value[char], np.int16) for char in pattern]


def run(segmenter, frames):
    return [utterance for frame in frames
            if (utterance := segmenter.push(frame)) is not None]


def segmenter(min_silence_ms=100, max_utterance_s=10.0, detector=None):
    return UtteranceSegmenter(detector or ScriptedDetector(), SAMPLE_RATE, 0.5,
                              min_silence_ms, max_utterance_s, min_speech_ms=120)


def test_an_utterance_ends_after_the_silence():
    cut = segmenter(min_silence_ms=100)  # 4 blocks of 32 ms
    utterances = run(cut, blocks('......sss.ss....'))
    assert len(utterances) == 1
    # 300 ms of pre-roll (10 blocks max, 6 available), speech, the silence
    assert len(utterances[0].samples) == WINDOW_SAMPLES * 16
    assert not cut.hearing


def test_the_noise_profile_is_the_silence_before_speech():
    utterance = run(segmenter(), blocks('.' * 40 + 'ssss....'))[0]
    assert len(utterance.noise) >= SAMPLE_RATE * 1.0 - WINDOW_SAMPLES
    assert not utterance.noise.any()


def test_a_long_utterance_is_cut_at_the_maximum():
    utterances = run(segmenter(max_utterance_s=0.32), blocks('s' * 25))
    assert [len(u.samples) for u in utterances] == [WINDOW_SAMPLES * 10] * 2


def test_short_pauses_do_not_end_an_utterance():
    cut = segmenter(min_silence_ms=200)
    assert run(cut, blocks('ss..ss..ss')) == []
    assert cut.hearing


def test_a_knock_is_not_an_utterance():
    cut = segmenter()
    assert run(cut, blocks('....sss.....')) == []
    assert not cut.hearing
    # It still hears what comes next, with its 300 ms (10 blocks) of pre-roll.
    assert len(run(cut, blocks('ssss....'))[0].samples) == WINDOW_SAMPLES * 18


def test_silero_finds_the_phrase_in_a_recording():
    pytest.importorskip('faster_whisper')
    from justina_hri.vad import SileroVad

    with wave.open(str(SPEECH_WAV)) as recording:
        speech = np.frombuffer(recording.readframes(recording.getnframes()), np.int16)
    silence = np.zeros(SAMPLE_RATE, np.int16)
    audio = np.concatenate([silence, speech, silence])
    frames = [audio[i:i + WINDOW_SAMPLES]
              for i in range(0, len(audio) - WINDOW_SAMPLES, WINDOW_SAMPLES)]
    utterances = run(segmenter(min_silence_ms=700, detector=SileroVad()), frames)
    assert utterances, 'Silero heard no speech'
    assert sum(u.duration_s for u in utterances) > 0.5 * len(speech) / SAMPLE_RATE
