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

"""From the pixels of an object to its box in the map."""

from dataclasses import dataclass
import math

import cv2
from justina_vision.rgbd_source import Intrinsics
import numpy as np

_MIN_POINTS = 20  # fewer pixels with depth are not enough to place an object
_EDGE = np.ones((3, 3), np.uint8)
_MAX_JUMP = 0.02  # m between neighbor pixels of one surface, up to 1 m away
_SUPPORT_ROWS = 6  # pixels under an object that show what it stands on
_MAX_HIDDEN = 0.05  # m of the lower part of an object that its upper part can hide
_SHADOW = 0.01  # m over the support; lower is the shadow of an object, if it is tall
_TALL = 0.03  # m; lower objects, such as cutlery, may be as flat as a shadow


@dataclass(frozen=True, slots=True)
class Box3D:
    """An upright box: center and size in metres, turned ``yaw`` about the vertical."""

    center: tuple[float, float, float]
    size: tuple[float, float, float]
    yaw: float


def lift(mask: np.ndarray, depth: np.ndarray, intrinsics: Intrinsics,
         map_from_camera: np.ndarray) -> Box3D | None:
    """
    Return the box around what the camera sees of an object, or None without depth.

    The hidden back of the object is not guessed. From above, as the robot
    looks at a table, the top shows how deep it is; at eye level the box is
    only as deep as the visible front. The box does reach down to what is right
    under the object, because from above an apple hides its lower half.
    """
    points = _points(mask, depth, intrinsics)
    if len(points) < _MIN_POINTS:
        return None
    points = points @ map_from_camera[:3, :3].T + map_from_camera[:3, 3]
    bottom, top = np.percentile(points[:, 2], (1, 99))
    support = _support_height(mask, depth, intrinsics, map_from_camera)
    if 0.0 < bottom - support < _MAX_HIDDEN:
        bottom = support
    if top - bottom > _TALL:
        # The mask often takes the shadow too, which would move the object.
        points = points[points[:, 2] > bottom + _SHADOW]
    middle = points[:, :2].mean(axis=0)  # float32 is exact enough only near zero
    (x, y), (length, width), degrees = cv2.minAreaRect((points[:, :2] - middle).astype(np.float32))
    return Box3D(
        center=(float(middle[0] + x), float(middle[1] + y), float(bottom + top) / 2),
        size=(length, width, float(top - bottom)), yaw=math.radians(degrees))


def _points(mask: np.ndarray, depth: np.ndarray, intrinsics: Intrinsics) -> np.ndarray:
    """Return the visible points of the object, (N, 3), in the camera frame."""
    # The edge of a mask often falls on the background: leave it out.
    seen = np.isfinite(depth) & (depth > 0.0)
    inner = _erode(mask & ~_is_jump(depth, seen))
    if np.count_nonzero(inner & seen) < _MIN_POINTS:
        inner = _erode(mask)  # a thin object is all edge
    rows, columns = np.nonzero(inner)
    z = depth[rows, columns]
    valid = seen[rows, columns]
    if valid.sum() >= max(_MIN_POINTS, 0.1 * len(z)):
        rows, columns, z = rows[valid], columns[valid], z[valid]
        # Pixels far from the rest are background seen through or past the object.
        distance = np.abs(z - np.median(z))
        near = distance <= 0.02 + 4.0 * np.median(distance)
        rows, columns, z = rows[near], columns[near], z[near]
    else:
        # Glass and shiny plastic give no depth: use that of what holds them.
        z = np.full(len(rows), _support_depth(mask, depth))
    x = (columns - intrinsics.cx) * z / intrinsics.fx
    y = (rows - intrinsics.cy) * z / intrinsics.fy
    points = np.column_stack((x, y, z))
    return points[np.isfinite(z)]


def _erode(mask: np.ndarray) -> np.ndarray:
    return cv2.erode(mask.astype(np.uint8), _EDGE).astype(bool)


def _is_jump(depth: np.ndarray, seen: np.ndarray) -> np.ndarray:
    """
    Tell which pixels touch an edge between two surfaces, where depth is not reliable.

    It is the morphological gradient: the largest minus the smallest depth
    around each pixel, of those with depth (``seen``). The limit grows with the
    square of the depth, as the noise of the camera and the slope between two
    pixels do.
    """
    farthest = cv2.dilate(np.where(seen, depth, 0.0).astype(np.float32), _EDGE)
    closest = cv2.erode(np.where(seen, depth, np.inf).astype(np.float32), _EDGE)
    return farthest - closest > _MAX_JUMP * np.maximum(farthest, 1.0) ** 2


def _support_height(mask: np.ndarray, depth: np.ndarray, intrinsics: Intrinsics,
                    map_from_camera: np.ndarray) -> float:
    """Return the height in the map of what is right under the object; NaN if unknown."""
    rows, columns = np.nonzero(mask)
    row, column = rows.max() + (1 + _SUPPORT_ROWS) / 2, (columns.min() + columns.max()) / 2
    ray = ((column - intrinsics.cx) / intrinsics.fx, (row - intrinsics.cy) / intrinsics.fy, 1.0)
    below = np.multiply(ray, _support_depth(mask, depth))
    return float(map_from_camera[2, :3] @ below + map_from_camera[2, 3])


def _support_depth(mask: np.ndarray, depth: np.ndarray) -> float:
    """Return the median depth right under the object; NaN if unknown."""
    rows, columns = np.nonzero(mask)
    if len(rows) == 0:
        return math.nan
    below = depth[rows.max() + 1:rows.max() + 1 + _SUPPORT_ROWS,
                  columns.min():columns.max() + 1]
    below = below[np.isfinite(below) & (below > 0.0)]
    return float(np.median(below)) if below.size else math.nan
