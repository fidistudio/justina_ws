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


"""Voice activity detection: the probability that a block of audio is speech."""

from pathlib import Path
from typing import Protocol

import numpy as np

SAMPLE_RATE = 16000
WINDOW_SAMPLES = 512  # what Silero takes at 16 kHz: 32 ms
_CONTEXT_SAMPLES = 64
_STATE_SHAPE = (1, 1, 128)


class VoiceDetector(Protocol):
    """What the UtteranceSegmenter needs: a speech probability per block."""

    def probability(self, frame: np.ndarray) -> float:
        """Return the speech probability of a block of 16 kHz int16 audio."""

    def reset(self) -> None:
        """Forget the audio heard so far."""


class SileroVad:
    """
    Silero VAD (ONNX, CPU) fed block by block.

    It uses the model file that faster-whisper ships, so neither torch nor a
    download is needed. The recurrent state is kept between blocks, so the
    result is the same as running the model over the whole recording.
    """

    def __init__(self, model_path: Path | None = None) -> None:
        # Imported here so that the package loads without them (CI, tests).
        import onnxruntime
        from faster_whisper.utils import get_assets_path

        path = model_path or Path(get_assets_path()) / 'silero_vad_v6.onnx'
        options = onnxruntime.SessionOptions()
        options.inter_op_num_threads = options.intra_op_num_threads = 1
        options.log_severity_level = 4
        self._session = onnxruntime.InferenceSession(
            str(path), sess_options=options, providers=['CPUExecutionProvider'])
        self.reset()

    def reset(self) -> None:
        self._state = (np.zeros(_STATE_SHAPE, np.float32), np.zeros(_STATE_SHAPE, np.float32))
        self._context = np.zeros((1, _CONTEXT_SAMPLES), np.float32)
        self._pending = np.zeros(0, np.float32)

    def probability(self, frame: np.ndarray) -> float:
        """Run every full 512-sample window and return the last probability."""
        self._pending = np.concatenate([self._pending, frame.astype(np.float32) / 32768.0])
        probability = 0.0
        while len(self._pending) >= WINDOW_SAMPLES:
            window = self._pending[:WINDOW_SAMPLES][np.newaxis]
            self._pending = self._pending[WINDOW_SAMPLES:]
            output, h, c = self._session.run(None, {
                'input': np.concatenate([self._context, window], axis=1),
                'h': self._state[0], 'c': self._state[1]})
            self._state = (h, c)
            self._context = window[:, -_CONTEXT_SAMPLES:]
            probability = float(output.squeeze())
        return probability
