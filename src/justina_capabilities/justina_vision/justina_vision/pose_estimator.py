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

"""Pose estimators: where the 17 body keypoints of each person are in the image."""

from collections.abc import Mapping
from dataclasses import dataclass
import enum
from typing import Any, Protocol

from justina_vision.onnx_model import best_boxes, clip_box, OnnxModel, require_file
import numpy as np


class Keypoint(enum.IntEnum):
    """The body keypoints, in COCO order; left and right are those of the person."""

    NOSE = 0
    LEFT_EYE = 1
    RIGHT_EYE = 2
    LEFT_EAR = 3
    RIGHT_EAR = 4
    LEFT_SHOULDER = 5
    RIGHT_SHOULDER = 6
    LEFT_ELBOW = 7
    RIGHT_ELBOW = 8
    LEFT_WRIST = 9
    RIGHT_WRIST = 10
    LEFT_HIP = 11
    RIGHT_HIP = 12
    LEFT_KNEE = 13
    RIGHT_KNEE = 14
    LEFT_ANKLE = 15
    RIGHT_ANKLE = 16


@dataclass(frozen=True, slots=True, eq=False)
class BodyPose:
    """One person in the image."""

    score: float
    box: tuple[float, float, float, float]  # left, top, right, bottom
    pixels: np.ndarray  # (17, 2), x and y of each Keypoint
    confidence: np.ndarray  # (17,), from 0 to 1; low when it is hidden


class PoseEstimator(Protocol):
    """What PerceivePeople needs from a pose estimator."""

    description: str  # for the log: which model on which device

    def load(self, params: Mapping[str, Any]) -> None:
        """Load and warm up the model; raise if it cannot run."""

    def estimate(self, image: np.ndarray) -> list[BodyPose]:
        """Find the people of an RGB image, best first."""

    def unload(self) -> None:
        """Free the model and its memory."""


class OnnxPoseEstimator:
    """A YOLO pose model exported by Ultralytics."""

    def __init__(self) -> None:
        self._model: OnnxModel | None = None
        self._min_score = 0.0
        self._max_overlap = 0.0

    @property
    def description(self) -> str:
        return self._model.description if self._model else 'not loaded'

    def load(self, params: Mapping[str, Any]) -> None:
        require_file(params['pose_model'],
                     'export the pose model first (README, section PerceivePeople)')
        self._min_score = params['min_score']
        self._max_overlap = params['max_overlap']
        self._model = OnnxModel(params['pose_model'], params['device'])

    def estimate(self, image: np.ndarray) -> list[BodyPose]:
        """Decode rows of (center, size, score, 17 times x, y and confidence)."""
        (predictions,), scale = self._model.run(image)
        rows = predictions.T[predictions[4] >= self._min_score]
        people = []
        for i, box in best_boxes(rows[:, :4], rows[:, 4], self._min_score, self._max_overlap):
            keypoints = rows[i, 5:].reshape(len(Keypoint), 3)
            people.append(BodyPose(
                score=float(rows[i, 4]), box=clip_box(box, scale, image.shape[:2]),
                pixels=keypoints[:, :2] / scale, confidence=keypoints[:, 2]))
        return people

    def unload(self) -> None:
        self._model = None  # ONNX Runtime frees the weights with the session
