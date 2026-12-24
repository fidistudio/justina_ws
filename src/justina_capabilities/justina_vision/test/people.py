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

"""People made of keypoints, for the tests; metres, z up, facing +x."""

from justina_vision.body3d import Body3D
from justina_vision.pose_estimator import Keypoint as Kp
import numpy as np

_STANDING = {
    Kp.NOSE: (0.1, 0.0, 1.6), Kp.LEFT_EYE: (0.1, 0.03, 1.65), Kp.RIGHT_EYE: (0.1, -0.03, 1.65),
    Kp.LEFT_EAR: (0.0, 0.08, 1.62), Kp.RIGHT_EAR: (0.0, -0.08, 1.62),
    Kp.LEFT_SHOULDER: (0.0, 0.2, 1.4), Kp.RIGHT_SHOULDER: (0.0, -0.2, 1.4),
    Kp.LEFT_ELBOW: (0.0, 0.25, 1.1), Kp.RIGHT_ELBOW: (0.0, -0.25, 1.1),
    Kp.LEFT_WRIST: (0.05, 0.25, 0.85), Kp.RIGHT_WRIST: (0.05, -0.25, 0.85),
    Kp.LEFT_HIP: (0.0, 0.12, 0.95), Kp.RIGHT_HIP: (0.0, -0.12, 0.95),
    Kp.LEFT_KNEE: (0.0, 0.12, 0.5), Kp.RIGHT_KNEE: (0.0, -0.12, 0.5),
    Kp.LEFT_ANKLE: (0.0, 0.12, 0.08), Kp.RIGHT_ANKLE: (0.0, -0.12, 0.08),
}
NOT_SEEN = (np.nan, np.nan, np.nan)


def body(**moved) -> Body3D:
    """Return somebody standing, with some keypoints (by name) somewhere else."""
    points = np.array([_STANDING[keypoint] for keypoint in Kp], float)
    for name, position in moved.items():
        points[Kp[name.upper()]] = position
    return from_points(points)


def from_points(points: np.ndarray) -> Body3D:
    torso = [Kp.LEFT_SHOULDER, Kp.RIGHT_SHOULDER, Kp.LEFT_HIP, Kp.RIGHT_HIP]
    return Body3D(points, points[torso].mean(axis=0), points[Kp.NOSE])


def standing_points() -> np.ndarray:
    return body().points
