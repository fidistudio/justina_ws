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

"""Object detectors: the Strategy that DetectObjects picks by parameter."""

from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from typing import Any, Protocol

import cv2
from justina_vision.onnx_model import best_boxes, clip_box, OnnxModel, require_file
import numpy as np


@dataclass(frozen=True, slots=True, eq=False)
class Segment:
    """One object in the image: what it is and which pixels it covers."""

    class_id: str
    score: float
    box: tuple[float, float, float, float]  # left, top, right, bottom
    mask: np.ndarray  # bool, as big as the image


class Detector(Protocol):
    """What DetectObjects needs from a detector."""

    description: str  # for the log: which model on which device
    class_ids: Sequence[str]  # everything it can find

    def load(self, params: Mapping[str, Any]) -> None:
        """Load and warm up the model; raise if it cannot run."""

    def detect(self, image: np.ndarray) -> list[Segment]:
        """Find the objects of an RGB image, best first."""

    def unload(self) -> None:
        """Free the model and its memory."""


class OnnxDetector:
    """A YOLO segmentation model exported by tools/export_detector.py."""

    def __init__(self) -> None:
        self._model: OnnxModel | None = None
        self._min_score = 0.0
        self._max_overlap = 0.0

    @property
    def description(self) -> str:
        return self._model.description if self._model else 'not loaded'

    @property
    def class_ids(self) -> Sequence[str]:
        return self._model.class_names if self._model else ()

    def load(self, params: Mapping[str, Any]) -> None:
        require_file(params['model'],
                     'export the detector first (README, section DetectObjects)')
        self._min_score = params['min_score']
        self._max_overlap = params['max_overlap']
        self._model = OnnxModel(params['model'], params['device'])

    def detect(self, image: np.ndarray) -> list[Segment]:
        (predictions, prototypes), scale = self._model.run(image)
        return self._decode(predictions.T, prototypes, scale, image.shape[:2])

    def _decode(self, predictions: np.ndarray, prototypes: np.ndarray, scale: float,
                image_size: tuple[int, int]) -> list[Segment]:
        """Turn rows of (center, size, a score per class, mask coefficients) into segments."""
        first_coefficient = 4 + len(self.class_ids)
        scores = predictions[:, 4:first_coefficient]
        rows = np.flatnonzero(scores.max(axis=1) >= self._min_score)
        classes, scores = scores[rows].argmax(axis=1), scores[rows].max(axis=1)
        segments = []
        # One object gets one class: overlapping boxes compete whatever their class.
        for i, model_box in best_boxes(predictions[rows, :4], scores, self._min_score,
                                       self._max_overlap):
            box = clip_box(model_box, scale, image_size)
            coefficients = predictions[rows[i], first_coefficient:]
            logits = np.tensordot(coefficients, prototypes, axes=1)
            segments.append(Segment(self.class_ids[classes[i]], float(scores[i]), box,
                                    self._mask(logits, box, scale, image_size)))
        return segments

    def _mask(self, logits: np.ndarray, box: tuple[float, float, float, float], scale: float,
              image_size: tuple[int, int]) -> np.ndarray:
        """Scale a mask of the model up to the image, only inside its box."""
        height, width = image_size
        used = logits[:round(logits.shape[0] * height * scale / self._model.input_size[0]),
                      :round(logits.shape[1] * width * scale / self._model.input_size[1])]
        mask = np.zeros(image_size, bool)
        left, top, right, bottom = map(round, box)
        inside = np.s_[top:bottom, left:right]
        mask[inside] = cv2.resize(used, (width, height))[inside] > 0.0
        return mask

    def unload(self) -> None:
        self._model = None  # ONNX Runtime frees the weights with the session
