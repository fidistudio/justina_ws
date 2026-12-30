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

"""What sounds are in the last second of audio, with YAMNet."""

import csv
from pathlib import Path
from typing import Protocol

import numpy as np

SOUND_SAMPLES = 15600  # what YAMNet takes at 16 kHz: 0.975 s


class SoundClassifier(Protocol):
    """What DetectSound needs: a score for each class of sound."""

    classes: tuple[str, ...]

    def scores(self, audio: np.ndarray) -> np.ndarray:
        """Return a score from 0 to 1 per class for SOUND_SAMPLES of int16 audio."""


class YamNet:
    """
    YAMNet (ONNX, CPU): 521 classes of AudioSet, such as 'Doorbell' or 'Knock'.

    The file with the names of the classes is next to the model.
    """

    def __init__(self, model_path: Path) -> None:
        # Imported here so that the package loads without it (CI, tests).
        import onnxruntime

        with (model_path.parent / 'yamnet_class_map.csv').open(newline='') as file:
            self.classes = tuple(row['display_name'] for row in csv.DictReader(file))
        options = onnxruntime.SessionOptions()
        options.inter_op_num_threads = options.intra_op_num_threads = 1
        self._session = onnxruntime.InferenceSession(
            str(model_path), sess_options=options, providers=['CPUExecutionProvider'])
        self.scores(np.zeros(SOUND_SAMPLES, np.int16))  # warm-up

    def scores(self, audio: np.ndarray) -> np.ndarray:
        waveform = audio.astype(np.float32) / 32768.0
        output, *_ = self._session.run(None, {'waveform': waveform})
        return output[0]
