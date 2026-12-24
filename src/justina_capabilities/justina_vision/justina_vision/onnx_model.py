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

"""What every YOLO model of the process needs: loading, input and choosing boxes."""

import ast
from pathlib import Path

import cv2
import numpy as np

_PADDING = 114  # gray that YOLO models are trained to ignore


class OnnxModel:
    """
    An ONNX model exported by Ultralytics, ready to run.

    With ``device`` 'auto' it takes the GPU when ONNX Runtime can use it and
    otherwise falls back to the CPU, as Listen does. Dropping the object frees
    the model.
    """

    def __init__(self, path: str, device: str) -> None:
        import onnxruntime  # imported here: the package works without it

        providers = ['CPUExecutionProvider']
        if (device != 'cpu'
                and 'CUDAExecutionProvider' in onnxruntime.get_available_providers()):
            onnxruntime.preload_dlls()  # the CUDA libraries that pip installs
            # Take only the VRAM the model needs: the GPU is shared.
            options = {'arena_extend_strategy': 'kSameAsRequested'}
            providers.insert(0, ('CUDAExecutionProvider', options))
        self._session = onnxruntime.InferenceSession(path, providers=providers)
        # When CUDA fails to start, ONNX Runtime carries on with the CPU.
        on_gpu = self._session.get_providers()[0] == 'CUDAExecutionProvider'
        if device == 'cuda' and not on_gpu:
            raise RuntimeError('ONNX Runtime cannot use the GPU')

        names = self._session.get_modelmeta().custom_metadata_map['names']
        self.class_names: tuple[str, ...] = tuple(ast.literal_eval(names).values())
        self.input_size: tuple[int, int] = tuple(self._session.get_inputs()[0].shape[2:])
        self.description = f'{path} on {"cuda" if on_gpu else "cpu"}'
        # Warm-up: a model that cannot run fails here, not later.
        self.run(np.zeros((*self.input_size, 3), np.uint8))

    def run(self, image: np.ndarray) -> tuple[list[np.ndarray], float]:
        """Return the outputs for an RGB image and the scale from it to the model."""
        batch, scale = letterbox(image, self.input_size)
        outputs = self._session.run(None, {self._session.get_inputs()[0].name: batch})
        return [output[0] for output in outputs], scale


def require_file(path: str, hint: str) -> None:
    """Raise a FileNotFoundError that says how to get the missing model."""
    if not Path(path).is_file():
        raise FileNotFoundError(f'there is no {path}: {hint}')


def letterbox(image: np.ndarray, size: tuple[int, int]) -> tuple[np.ndarray, float]:
    """Fit an RGB image in the model input without deforming it; also return its scale."""
    height, width = image.shape[:2]
    scale = min(size[0] / height, size[1] / width)
    if scale != 1.0:
        image = cv2.resize(image, (round(width * scale), round(height * scale)))
    canvas = np.full((*size, 3), _PADDING, np.uint8)
    canvas[:image.shape[0], :image.shape[1]] = image
    return canvas.transpose(2, 0, 1)[np.newaxis].astype(np.float32) / 255, scale


def best_boxes(boxes: np.ndarray, scores: np.ndarray, min_score: float,
               max_overlap: float) -> list[tuple[int, tuple[float, float, float, float]]]:
    """
    Choose among overlapping predictions, best first.

    ``boxes`` has rows of center and size. Each answer is the index of a row
    and its box as left, top, right, bottom.
    """
    corners = boxes.copy()
    corners[:, :2] -= boxes[:, 2:] / 2
    kept = cv2.dnn.NMSBoxes(corners.tolist(), scores.tolist(), min_score, max_overlap)
    return [(int(i), (*corners[i, :2], *(corners[i, :2] + corners[i, 2:]))) for i in kept]


def clip_box(box: tuple[float, float, float, float], scale: float,
             image_size: tuple[int, int]) -> tuple[float, float, float, float]:
    """Return a box of the model in pixels of the image, cut at its borders."""
    height, width = image_size
    left, top, right, bottom = (float(value) / scale for value in box)
    return max(left, 0.0), max(top, 0.0), min(right, float(width)), min(bottom, float(height))
