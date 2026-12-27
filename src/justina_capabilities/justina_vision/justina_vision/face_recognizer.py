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

"""Face recognizers: find the faces of an image and turn each one into an embedding."""

from collections.abc import Mapping
from dataclasses import dataclass
from typing import Any, Protocol

import cv2
from justina_vision.onnx_model import require_file
import numpy as np

_HINT = 'download the face models first (README, section PerceivePeople)'


@dataclass(frozen=True, slots=True, eq=False)
class Face:
    """One face in the image."""

    box: tuple[float, float, float, float]  # left, top, right, bottom
    landmarks: np.ndarray  # what the recognizer needs to align the face


def sharpness(image: np.ndarray, face: Face) -> float:
    """
    Return how sharp a face is; only comparable between photos of the same person.

    It is the variance of the Laplacian, that a blur flattens, over that of the
    face, so that the light does not count.
    """
    left, top, right, bottom = (max(round(side), 0) for side in face.box)
    gray = cv2.cvtColor(image[top:bottom, left:right], cv2.COLOR_RGB2GRAY)
    gray = cv2.resize(gray, (64, 64))  # the person may come closer in between
    return float(cv2.Laplacian(gray, cv2.CV_32F).var() / max(gray.var(), 1.0))


class FaceRecognizer(Protocol):
    """What PerceivePeople needs from a face recognizer."""

    description: str  # for the log: which model

    def load(self, params: Mapping[str, Any]) -> None:
        """Load the models; raise if they cannot run."""

    def find_faces(self, image: np.ndarray) -> list[Face]:
        """Find the faces of an RGB image that are large enough to recognize."""

    def embed(self, image: np.ndarray, face: Face) -> np.ndarray:
        """
        Return a vector of length 1 that is similar for two images of one person.

        The more similar the people, the larger the dot product of their vectors.
        """

    def unload(self) -> None:
        """Free the models and their memory."""


class OpenCvFaceRecognizer:
    """
    YuNet finds the faces and SFace recognizes them, both of the OpenCV Zoo.

    They run on the CPU, in about 10 ms, so they take no VRAM.
    """

    def __init__(self) -> None:
        self._detector: cv2.FaceDetectorYN | None = None
        self._embedder: cv2.FaceRecognizerSF | None = None
        self._min_size_px = 0

    @property
    def description(self) -> str:
        return 'YuNet and SFace on cpu' if self._detector else 'not loaded'

    def load(self, params: Mapping[str, Any]) -> None:
        for name in ('face_detector_model', 'face_embedder_model'):
            require_file(params[name], _HINT)
        self._min_size_px = params['min_face_px']
        self._detector = cv2.FaceDetectorYN.create(
            params['face_detector_model'], '', (320, 320), params['min_face_score'])
        self._embedder = cv2.FaceRecognizerSF.create(params['face_embedder_model'], '')

    def find_faces(self, image: np.ndarray) -> list[Face]:
        self._detector.setInputSize(image.shape[1::-1])
        _, rows = self._detector.detect(cv2.cvtColor(image, cv2.COLOR_RGB2BGR))
        faces = []
        for row in rows if rows is not None else ():
            left, top, width, height = map(float, row[:4])
            if width >= self._min_size_px:
                faces.append(Face((left, top, left + width, top + height), row))
        return faces

    def embed(self, image: np.ndarray, face: Face) -> np.ndarray:
        aligned = self._embedder.alignCrop(
            cv2.cvtColor(image, cv2.COLOR_RGB2BGR), face.landmarks)
        embedding = self._embedder.feature(aligned)[0]
        return embedding / np.linalg.norm(embedding)

    def unload(self) -> None:
        self._detector = self._embedder = None
