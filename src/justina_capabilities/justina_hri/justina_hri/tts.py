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


"""Text-to-speech backends: the Strategy that Say picks by parameter."""

from collections.abc import Mapping
from dataclasses import dataclass
import re
from typing import Any, Protocol

import numpy as np

_SENTENCE_END = re.compile(r'(?<=[.!?])\s+')


def split_sentences(text: str) -> list[str]:
    """Split on sentence ends so the first sentence can play sooner."""
    return [sentence for sentence in _SENTENCE_END.split(text.strip()) if sentence]


@dataclass(frozen=True, slots=True)
class Speech:
    """Mono 16-bit audio for one sentence."""

    samples: np.ndarray
    sample_rate: int

    @property
    def duration_s(self) -> float:
        return len(self.samples) / self.sample_rate


class TtsBackend(Protocol):
    """What Say needs from a speech synthesizer."""

    sample_rate: int

    def load(self, params: Mapping[str, Any]) -> None:
        """Load the voice; raise on a missing or broken model."""

    def synthesize(self, sentence: str) -> Speech:
        """Return the audio for one sentence."""

    def unload(self) -> None:
        """Free the voice."""


class PiperBackend:
    """Piper voices (ONNX, CPU). Install with ``pip install piper-tts``."""

    def __init__(self) -> None:
        self.sample_rate = 0
        self._voice = None
        self._config = None

    def load(self, params: Mapping[str, Any]) -> None:
        # Imported here so that the package works without Piper installed.
        from piper_tts import PiperVoice, SynthesisConfig

        self._voice = PiperVoice.load(params['voice_model'])
        self._config = SynthesisConfig(length_scale=params.get('length_scale', 1.0),
                                       volume=params.get('volume', 1.0))
        self.sample_rate = self._voice.config.sample_rate

    def synthesize(self, sentence: str) -> Speech:
        chunks = [chunk.audio_int16_array
                  for chunk in self._voice.synthesize(sentence, self._config)]
        samples = np.concatenate(chunks) if chunks else np.zeros(0, dtype=np.int16)
        return Speech(samples, self.sample_rate)

    def unload(self) -> None:
        self._voice = None
        self._config = None


class SilentBackend:
    """Silence as long as the text would take to say: for CI and tests."""

    def __init__(self) -> None:
        self.sample_rate = 16000
        self._seconds_per_char = 0.06

    def load(self, params: Mapping[str, Any]) -> None:
        self._seconds_per_char = 0.06 * params.get('length_scale', 1.0)

    def synthesize(self, sentence: str) -> Speech:
        samples = int(len(sentence) * self._seconds_per_char * self.sample_rate)
        return Speech(np.zeros(samples, dtype=np.int16), self.sample_rate)

    def unload(self) -> None:
        pass
