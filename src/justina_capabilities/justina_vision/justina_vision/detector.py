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

import ast
from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Protocol

import cv2
import numpy as np

_PADDING = 114  # gray that YOLO models are trained to ignore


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
    """
    A YOLO segmentation model exported by tools/export_detector.py.

    With ``device: auto`` it takes the GPU when ONNX Runtime can use it and
    otherwise falls back to the CPU, as Listen does.
    """

    def __init__(self) -> None:
        self.description = 'not loaded'
        self.class_ids: Sequence[str] = ()
        self._session = None
        self._input_size = (0, 0)  # height, width
        self._min_score = 0.0
        self._max_overlap = 0.0

    def load(self, params: Mapping[str, Any]) -> None:
        if not Path(params['model']).is_file():
            raise FileNotFoundError(f'there is no {params["model"]}: export the detector '
                                    'first (README, section DetectObjects)')
        import onnxruntime  # imported here: the package works without it

        self._min_score = params['min_score']
        self._max_overlap = params['max_overlap']
        providers = ['CPUExecutionProvider']
        if (params['device'] != 'cpu'
                and 'CUDAExecutionProvider' in onnxruntime.get_available_providers()):
            onnxruntime.preload_dlls()  # the CUDA libraries that pip installs
            # Take only the VRAM the model needs: the GPU is shared.
            options = {'arena_extend_strategy': 'kSameAsRequested'}
            providers.insert(0, ('CUDAExecutionProvider', options))
        self._session = onnxruntime.InferenceSession(params['model'], providers=providers)
        # When CUDA fails to start, ONNX Runtime carries on with the CPU.
        on_gpu = self._session.get_providers()[0] == 'CUDAExecutionProvider'
        if params['device'] == 'cuda' and not on_gpu:
            raise RuntimeError('ONNX Runtime cannot use the GPU')

        names = self._session.get_modelmeta().custom_metadata_map['names']
        self.class_ids = tuple(ast.literal_eval(names).values())
        self._input_size = tuple(self._session.get_inputs()[0].shape[2:])
        self.description = f'{params["model"]} on {"cuda" if on_gpu else "cpu"}'
        self.detect(np.zeros((*self._input_size, 3), np.uint8))  # warm-up; fails here, not later

    def detect(self, image: np.ndarray) -> list[Segment]:
        batch, scale = letterbox(image, self._input_size)
        predictions, prototypes = self._session.run(
            None, {self._session.get_inputs()[0].name: batch})
        return self._decode(predictions[0].T, prototypes[0], scale, image.shape[:2])

    def _decode(self, predictions: np.ndarray, prototypes: np.ndarray, scale: float,
                image_size: tuple[int, int]) -> list[Segment]:
        """Turn rows of (center, size, a score per class, mask coefficients) into segments."""
        first_coefficient = 4 + len(self.class_ids)
        scores = predictions[:, 4:first_coefficient]
        rows = np.flatnonzero(scores.max(axis=1) >= self._min_score)
        classes, scores = scores[rows].argmax(axis=1), scores[rows].max(axis=1)
        boxes = predictions[rows, :4]
        boxes[:, :2] -= boxes[:, 2:] / 2  # from the center to the corner
        # One object gets one class: overlapping boxes compete whatever their class.
        kept = cv2.dnn.NMSBoxes(boxes.tolist(), scores.tolist(), self._min_score,
                                self._max_overlap)
        segments = []
        for i in kept:
            left, top, width, height = boxes[i] / scale
            box = (max(left, 0.0), max(top, 0.0),
                   min(left + width, image_size[1]), min(top + height, image_size[0]))
            coefficients = predictions[rows[i], first_coefficient:]
            logits = np.tensordot(coefficients, prototypes, axes=1)
            segments.append(Segment(
                self.class_ids[classes[i]], float(scores[i]), tuple(map(float, box)),
                self._mask(logits, box, scale, image_size)))
        return segments

    def _mask(self, logits: np.ndarray, box: tuple[float, float, float, float], scale: float,
              image_size: tuple[int, int]) -> np.ndarray:
        """Scale a mask of the model up to the image, only inside its box."""
        height, width = image_size
        used = logits[:round(logits.shape[0] * height * scale / self._input_size[0]),
                      :round(logits.shape[1] * width * scale / self._input_size[1])]
        mask = np.zeros(image_size, bool)
        left, top, right, bottom = map(round, box)
        inside = np.s_[top:bottom, left:right]
        mask[inside] = cv2.resize(used, (width, height))[inside] > 0.0
        return mask

    def unload(self) -> None:
        self._session = None  # ONNX Runtime frees the weights with the session
        self.class_ids = ()
        self.description = 'not loaded'


def letterbox(image: np.ndarray, size: tuple[int, int]) -> tuple[np.ndarray, float]:
    """Fit an RGB image in the model input without deforming it; also return its scale."""
    height, width = image.shape[:2]
    scale = min(size[0] / height, size[1] / width)
    if scale != 1.0:
        image = cv2.resize(image, (round(width * scale), round(height * scale)))
    canvas = np.full((*size, 3), _PADDING, np.uint8)
    canvas[:image.shape[0], :image.shape[1]] = image
    return canvas.transpose(2, 0, 1)[np.newaxis].astype(np.float32) / 255, scale
