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


"""Cut a stream of audio blocks into utterances: from speech start to silence."""

from collections import deque
from dataclasses import dataclass

from justina_hri.vad import VoiceDetector
import numpy as np

_HYSTERESIS = 0.15  # speech ends below threshold - 0.15, as Silero recommends
_PRE_ROLL_S = 0.3  # audio kept from before the start, so no syllable is lost
_NOISE_S = 1.0  # last second of non-speech, the noise profile for noisereduce


@dataclass(frozen=True, slots=True)
class Utterance:
    """One phrase, mono int16, and the background noise heard before it."""

    samples: np.ndarray
    noise: np.ndarray
    sample_rate: int

    @property
    def duration_s(self) -> float:
        return len(self.samples) / self.sample_rate


class UtteranceSegmenter:
    """
    Joins audio blocks into utterances using a VoiceDetector.

    An utterance starts when the speech probability reaches ``threshold``
    and ends after ``min_silence_ms`` below ``threshold - 0.15``, or when it
    reaches ``max_utterance_s``. A sound with less voice than ``min_speech_ms`` is a
    knock or a beep: it is dropped, and the wait goes on. No ROS: it is tested with recorded WAVs.
    One segmenter serves one Listen goal.
    """

    def __init__(self, detector: VoiceDetector, sample_rate: int, threshold: float,
                 min_silence_ms: int, max_utterance_s: float, min_speech_ms: int) -> None:
        self._detector = detector
        self._sample_rate = sample_rate
        self._threshold = threshold
        self._min_silence = int(sample_rate * min_silence_ms / 1000)
        self._min_speech = int(sample_rate * min_speech_ms / 1000)
        self._max_samples = int(sample_rate * max_utterance_s)
        self._pre_roll: deque[np.ndarray] = deque()
        self._noise: deque[np.ndarray] = deque()
        self._frames: list[np.ndarray] = []
        self._silence = 0
        self._speech = 0  # samples with voice in the utterance
        detector.reset()

    @property
    def hearing(self) -> bool:
        """Tell whether an utterance has started and not been returned yet."""
        return bool(self._frames)

    def push(self, frame: np.ndarray) -> Utterance | None:
        """Add one block; return the utterance when it ends, else None."""
        probability = self._detector.probability(frame)
        if not self.hearing:
            if probability >= self._threshold:
                self._frames = [*self._pre_roll, frame]
                self._silence = 0
                self._speech = len(frame)
                return None
            _keep_last(self._pre_roll, frame, int(self._sample_rate * _PRE_ROLL_S))
            if probability < self._threshold - _HYSTERESIS:
                _keep_last(self._noise, frame, int(self._sample_rate * _NOISE_S))
            return None

        self._frames.append(frame)
        if probability >= self._threshold:
            self._speech += len(frame)
        if probability < self._threshold - _HYSTERESIS:
            self._silence += len(frame)
        else:
            self._silence = 0
        length = sum(map(len, self._frames))
        if self._silence < self._min_silence and length < self._max_samples:
            return None
        frames, self._frames = self._frames, []
        self._pre_roll.clear()
        if self._speech < self._min_speech:
            for frame in frames:  # the next word may start right now
                _keep_last(self._pre_roll, frame, int(self._sample_rate * _PRE_ROLL_S))
            return None
        return Utterance(np.concatenate(frames), _join(self._noise), self._sample_rate)


def _keep_last(frames: deque[np.ndarray], frame: np.ndarray, max_samples: int) -> None:
    frames.append(frame)
    while sum(map(len, frames)) - len(frames[0]) >= max_samples:
        frames.popleft()


def _join(frames: deque[np.ndarray]) -> np.ndarray:
    return np.concatenate(frames) if frames else np.zeros(0, np.int16)
