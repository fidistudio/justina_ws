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


"""Speech recognition backends: the Strategy that Listen picks by parameter."""

from collections import Counter
from collections.abc import Mapping
from dataclasses import dataclass
import math
from typing import Any, Protocol

import numpy as np

# Every WhisperModel this process created, by (name, device, compute type,
# folder). Do not create a new one per configure: with CTranslate2 4.x each
# new model leaks about 9 MiB of VRAM (196 to 362 MiB in 20 cycles), while
# reusing one stays flat (206 MiB in cold) and reloads faster. So cleanup only
# unloads the weights and the next configure loads them back into the same
# model.
_models: dict[tuple[str, str, str, str], Any] = {}
_users: Counter[tuple[str, str, str, str]] = Counter()  # Skills that have each one loaded


@dataclass(frozen=True, slots=True)
class Transcript:
    """What was said and how sure the recognizer is, from 0 to 1."""

    text: str
    confidence: float


class AsrBackend(Protocol):
    """What Listen needs from a speech recognizer."""

    description: str  # for the log: which model on which device

    def load(self, params: Mapping[str, Any]) -> None:
        """Load and warm up the model; raise if it cannot run."""

    def transcribe(self, audio: np.ndarray, prompt: str | None) -> Transcript:
        """Transcribe 16 kHz mono float32 audio; prompt hints at expected words."""

    def unload(self) -> None:
        """Free the model and its memory."""


class FasterWhisperBackend:
    """
    Whisper through faster-whisper (CTranslate2).

    With ``device: auto`` it takes the GPU when CTranslate2 sees one and the
    model runs there, and otherwise falls back to the CPU with the smaller
    model: the same parameters work on the Aurora, a laptop and the CI.
    """

    def __init__(self) -> None:
        self.description = 'not loaded'
        self._model = None
        self._key: tuple[str, str, str, str] | None = None
        self._options: dict[str, Any] = {}

    def load(self, params: Mapping[str, Any]) -> None:
        import ctranslate2  # imported here: the package works without it

        device = params['device']
        if device == 'auto':
            device = 'cuda' if ctranslate2.get_cuda_device_count() > 0 else 'cpu'
        try:
            self._load(device, params)
        except (RuntimeError, ValueError, OSError) as error:  # e.g. no cuBLAS or cuDNN
            if params['device'] != 'auto' or device == 'cpu':
                raise
            self.unload()
            self._load('cpu', params)
            self.description += f' (the GPU failed: {error})'

    def _load(self, device: str, params: Mapping[str, Any]) -> None:
        from faster_whisper import WhisperModel

        name = params['model_gpu'] if device == 'cuda' else params['model_cpu']
        key = (name, device, params['compute_type'], params['download_root'] or '')
        if key in _models:
            if _users[key] == 0:
                _models[key].model.load_model()  # from disk again, into the same model
        else:
            _models[key] = WhisperModel(name, device=device, compute_type=params['compute_type'],
                                        download_root=params['download_root'] or None)
        self._model = _models[key]
        self._key = key
        _users[key] += 1
        self._options = {'language': params['language'] or None,
                         'beam_size': params['beam_size'],
                         'max_new_tokens': params.get('max_new_tokens') or None}
        self.description = f'whisper {name} on {device}'
        self.transcribe(np.zeros(16000, np.float32), None)  # warm-up; fails here, not later

    def transcribe(self, audio: np.ndarray, prompt: str | None) -> Transcript:
        segments, _info = self._model.transcribe(
            audio, initial_prompt=prompt, condition_on_previous_text=False,
            vad_filter=False, without_timestamps=True, **self._options)
        segments = list(segments)  # the generator does the work
        if not segments:
            return Transcript('', 0.0)
        text = ' '.join(segment.text.strip() for segment in segments).strip()
        mean_logprob = sum(segment.avg_logprob for segment in segments) / len(segments)
        return Transcript(text, math.exp(mean_logprob))

    def unload(self) -> None:
        if self._model is not None:
            _users[self._key] -= 1
        # Without a GPU, Listen and DetectCall may share the model.
        if self._model is not None and _users[self._key] == 0:
            # Frees the weights without keeping a copy in RAM (to_cpu=False):
            # the next load reads them from disk into the same model (see
            # _models). The CUDA context (a few hundred MB) stays while the
            # process lives.
            self._model.model.unload_model(to_cpu=False)
        self._model = None
        self.description = 'not loaded'
