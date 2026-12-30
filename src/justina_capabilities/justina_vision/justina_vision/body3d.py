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

"""Place the keypoints of a person in the map with the depth of the image."""

from collections.abc import Iterable
from dataclasses import dataclass

from justina_vision.pose_estimator import BodyPose, Keypoint
from justina_vision.rgbd_source import Intrinsics
import numpy as np

TORSO = (Keypoint.LEFT_SHOULDER, Keypoint.RIGHT_SHOULDER, Keypoint.LEFT_HIP, Keypoint.RIGHT_HIP)
FACE = (Keypoint.NOSE, Keypoint.LEFT_EYE, Keypoint.RIGHT_EYE, Keypoint.LEFT_EAR,
        Keypoint.RIGHT_EAR)
_SHOULDERS = TORSO[:2]

_MIN_CONFIDENCE = 0.5
_WINDOW = 2  # pixels around a keypoint where its depth is taken
_REACH = 1.0  # no part of a body is farther than this from its torso, in metres
_HEAD_OVER_SHOULDERS = 0.25  # metres, when the face is not visible


@dataclass(frozen=True, slots=True, eq=False)
class Body3D:
    """A person in the map; a keypoint that was not seen is NaN."""

    points: np.ndarray  # (17, 3), in metres
    torso: np.ndarray  # (3,)
    head: np.ndarray  # (3,)

    def middle(self, *keypoints: Keypoint) -> np.ndarray:
        """Return the mean of the keypoints; NaN if one of them was not seen."""
        return self.points[list(keypoints)].mean(axis=0)


def lift_body(pose: BodyPose, depth: np.ndarray, intrinsics: Intrinsics,
              map_from_camera: np.ndarray) -> Body3D | None:
    """Return the body in the map, or None if there is no depth to place it."""
    z = np.array([
        _depth_at(depth, *pixel) if confidence >= _MIN_CONFIDENCE else np.nan
        for pixel, confidence in zip(pose.pixels, pose.confidence)])
    # The torso is wide and hard to miss; next to an arm, the pixel may be the wall.
    torso_z = _lower_median(z[list(TORSO)])
    if np.isnan(torso_z):
        torso_z = _lower_median(z)
    if np.isnan(torso_z):
        return None
    z[np.abs(z - torso_z) > _REACH] = np.nan

    x = (pose.pixels[:, 0] - intrinsics.cx) * z / intrinsics.fx
    y = (pose.pixels[:, 1] - intrinsics.cy) * z / intrinsics.fy
    points = np.column_stack((x, y, z)) @ map_from_camera[:3, :3].T + map_from_camera[:3, 3]
    torso = _mean_of_seen(points, TORSO)
    if torso is None:
        torso = _mean_of_seen(points, Keypoint)
    return Body3D(points, torso, _head(points, torso))


def _head(points: np.ndarray, torso: np.ndarray) -> np.ndarray:
    face = _mean_of_seen(points, FACE)
    if face is not None:
        return face
    shoulders = _mean_of_seen(points, _SHOULDERS)
    return (torso if shoulders is None else shoulders) + (0.0, 0.0, _HEAD_OVER_SHOULDERS)


def _mean_of_seen(points: np.ndarray, keypoints: Iterable[Keypoint]) -> np.ndarray | None:
    chosen = points[list(keypoints)]
    seen = chosen[~np.isnan(chosen[:, 2])]
    return seen.mean(axis=0) if len(seen) else None


def _median(values: np.ndarray) -> float:
    seen = values[~np.isnan(values)]
    return float(np.median(seen)) if len(seen) else np.nan


def _lower_median(values: np.ndarray) -> float:
    """
    Return the median, or the closest of the two in the middle; NaN if there are none.

    With half of the points on the wall, their mean is a depth where there is nothing.
    """
    seen = np.sort(values[~np.isnan(values)])
    return float(seen[(len(seen) - 1) // 2]) if len(seen) else np.nan


def _depth_at(depth: np.ndarray, x: float, y: float) -> float:
    """Return the depth around a pixel; NaN outside the image or without depth."""
    column, row = round(float(x)), round(float(y))
    height, width = depth.shape
    if not (0 <= column < width and 0 <= row < height):
        return np.nan
    window = depth[max(row - _WINDOW, 0):row + _WINDOW + 1,
                   max(column - _WINDOW, 0):column + _WINDOW + 1]
    return _median(np.where(window > 0.0, window, np.nan)[np.isfinite(window)])
