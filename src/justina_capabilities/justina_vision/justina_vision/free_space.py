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

"""Where something fits: flat surfaces in the depth image and the room left on them."""

from collections.abc import Sequence
from dataclasses import dataclass
import math

import cv2
from justina_vision.rgbd_source import Intrinsics
import numpy as np

_CELL = 0.02  # metres; at 3 m the camera still hits every cell of a table
_FLAT = 0.015  # points this close to the plane are the surface itself
_BIN = 0.02  # metres of height
_MIN_POINTS = 500  # of a surface; fewer are not worth a look
_MIN_SPREAD = 0.03  # metres, of a surface across its short side; a shelf of 12 cm has it
_MAX_SURFACES = 8
_MAX_SLOPE = 0.09  # about 5 degrees: what the pose of the camera may be off
_COMFORT = 0.05  # metres of extra room worth looking for
_CROWDED_COST = 4.0  # metres of travel that a metre without that room costs
_MIN_DEPTH = 0.10  # metres from the rim to the bottom of a container
_BACK_STEP = 0.05  # metres of height; each step of a back needs some points
_MIN_BACK_POINTS = 20
_TILE = np.ones((3, 3), np.uint8)


@dataclass(frozen=True, slots=True)
class Plane:
    """A nearly horizontal surface: z = a x + b y + c in the map."""

    a: float
    b: float
    c: float

    def height(self, x, y):
        return self.a * x + self.b * y + self.c


@dataclass(frozen=True, slots=True)
class Spot:
    """A place on a surface with room around it; lower cost is better."""

    x: float
    y: float
    z: float
    cost: float


@dataclass(frozen=True, slots=True, eq=False)
class Cloud:
    """What the depth image shows, in the map: (N, 3) points and whether they are of an object."""

    points: np.ndarray
    is_object: np.ndarray


def to_cloud(depth: np.ndarray, intrinsics: Intrinsics, map_from_camera: np.ndarray,
             objects: np.ndarray, max_range: float) -> Cloud:
    """
    Take a depth image to the map.

    ``objects`` marks the pixels of the objects that the detector saw. Without
    it, cutlery is as flat as the table and a glass is not there at all. Farther than
    ``max_range`` metres the depth is too noisy.
    """
    rows, columns = np.nonzero(np.isfinite(depth) & (depth > 0.0) & (depth < max_range))
    z = depth[rows, columns]
    points = np.column_stack(((columns - intrinsics.cx) * z / intrinsics.fx,
                              (rows - intrinsics.cy) * z / intrinsics.fy, z))
    return Cloud(points @ map_from_camera[:3, :3].T + map_from_camera[:3, 3],
                 objects[rows, columns])


def find_surfaces(cloud: Cloud, lowest: float, highest: float) -> list[Plane]:
    """
    Return the horizontal surfaces between two heights, those with most points first.

    A surface puts many points at one height, so it is a peak in a histogram.
    The front of a table may give one too, but seen from above it is a line.
    """
    points = cloud.points[~cloud.is_object]  # the top of a box is no place for another one
    z = points[:, 2]
    bins = max(1, math.ceil((highest - lowest) / _BIN))
    counts, edges = np.histogram(z, bins, (lowest, lowest + bins * _BIN))
    counts = np.convolve(counts, (1, 1, 1), 'same')
    planes = []
    while len(planes) < _MAX_SURFACES and counts.max() >= _MIN_POINTS:
        peak = int(counts.argmax())
        near = points[np.abs(z - edges[peak] - _BIN / 2) < 1.5 * _BIN]
        if _spread(near) >= _MIN_SPREAD:
            planes.append(_fit(near))
        counts[max(0, peak - 2):peak + 3] = 0
    return planes


def _spread(points: np.ndarray) -> float:
    """Return the standard deviation along the short side, seen from above."""
    return math.sqrt(max(0.0, np.linalg.eigvalsh(np.cov(points[:, :2].T))[0]))


def _fit(points: np.ndarray) -> Plane:
    """Fit a plane; the pose of a real camera is never perfectly level."""
    middle = points.mean(axis=0)
    slope = np.zeros(2)
    centered = points - middle
    for _ in range(3):
        level = np.median(centered[:, 2] - centered[:, :2] @ slope)
        inliers = centered[np.abs(centered[:, 2] - centered[:, :2] @ slope - level) < _FLAT]
        columns = np.column_stack((inliers[:, :2], np.ones(len(inliers))))
        (a, b, _), *_ = np.linalg.lstsq(columns, inliers[:, 2], rcond=None)
        if math.hypot(a, b) > _MAX_SLOPE:
            break
        slope = np.array((a, b))
    level = np.median(centered[:, 2] - centered[:, :2] @ slope)
    return Plane(*slope.tolist(), float(middle[2] + level - middle[:2] @ slope))


def _distance(cells: np.ndarray) -> np.ndarray:
    """Return the metres from each cell to the nearest one that is 0."""
    return _CELL * cv2.distanceTransform(cells, cv2.DIST_L2, cv2.DIST_MASK_PRECISE)


def _mouths(rim: np.ndarray, deep: np.ndarray) -> np.ndarray:
    """
    Return the cells inside a closed rim through which something deep was seen.

    What an object hides on a table is also a hole in it, but nothing is seen there.
    """
    _, labels = cv2.connectedComponents(1 - rim, connectivity=4)
    inside = np.setdiff1d(labels[(deep > 0) & (rim == 0)], labels[0, 0])  # the corner is outside
    return np.isin(labels, inside).astype(np.uint8)


class FreeArea:
    """The free part of one surface, or of the mouth of a container, seen from above."""

    def __init__(self, cloud: Cloud, plane: Plane, clear_height: float,
                 is_container: bool = False) -> None:
        """
        Take as free only what the camera saw empty up to ``clear_height`` metres.

        With ``is_container`` the plane is the rim, and what is free is inside it.
        """
        x, y, z = cloud.points.T
        above = z - plane.height(x, y)
        is_surface = np.abs(above) < _FLAT
        self._plane = plane
        self._origin = np.zeros(2)
        self._clearance = np.zeros((1, 1), np.float32)
        self._to_objects = self._clearance
        self._rise = above  # kept for has_back
        self._points = cloud.points
        if not is_surface.any():
            return
        self._origin = cloud.points[is_surface, :2].min(axis=0) - 2 * _CELL
        shape = np.ceil((cloud.points[is_surface, :2].max(axis=0) - self._origin)
                        / _CELL).astype(int)[::-1] + 2
        seen = self._mark(shape, is_surface)
        # Far away, the rows of the image are farther apart than the cells.
        seen = cv2.morphologyEx(seen, cv2.MORPH_CLOSE, _TILE)
        if is_container:
            seen = _mouths(seen, self._mark(shape, above < -_MIN_DEPTH))
        is_taken = (above >= _FLAT) | (cloud.is_object & is_surface)
        taken = self._mark(shape, is_taken & (above < clear_height))
        free = seen & ~taken & 1
        self._clearance = _distance(free)
        self._to_objects = _distance(1 - taken)

    def _mark(self, shape: np.ndarray, chosen: np.ndarray) -> np.ndarray:
        """Return the cells that have any of the chosen points."""
        cells = ((self._points[chosen, :2] - self._origin) / _CELL).astype(int)[:, ::-1]
        cells = cells[((cells >= 0) & (cells < shape)).all(axis=1)]
        grid = np.zeros(shape, np.uint8)
        grid[tuple(cells.T)] = 1
        return grid

    def room(self, radius: float) -> float:
        """Return in how many square metres the center of a circle of ``radius`` fits."""
        return float((self._clearance >= radius).sum()) * _CELL ** 2

    def spots(self, radius: float, target: Sequence[float], spacing: float,
              count: int, comfort: float = _COMFORT) -> list[Spot]:
        """
        Return where a circle of ``radius`` fits, close to ``target`` first.

        A little farther with ``comfort`` metres to spare from the objects is better than
        squeezed in; from the edge, less is enough. Two spots are at least ``spacing`` apart.
        """
        rows, columns = np.nonzero(self._clearance >= radius)
        spare = np.minimum(self._clearance[rows, columns] - _COMFORT,
                           self._to_objects[rows, columns] - comfort) - radius
        xy = self._origin + (np.column_stack((columns, rows)) + 0.5) * _CELL
        cost = (np.linalg.norm(xy - np.asarray(target)[:2], axis=1)
                + _CROWDED_COST * np.clip(-spare, 0.0, None))
        spots = []
        while len(cost) and len(spots) < count:
            best = int(cost.argmin())
            x, y = xy[best].tolist()
            spots.append(Spot(x, y, self._plane.height(x, y), float(cost[best])))
            far = np.linalg.norm(xy - xy[best], axis=1) >= spacing
            xy, cost = xy[far], cost[far]
        return spots

    def has_back(self, spot: Spot, height: float, reach: float) -> bool:
        """
        Tell whether something rises ``height`` metres from the surface beside a spot.

        It has to rise without gaps, as the back of a chair or its posts do. A
        table behind this one starts higher up.
        """
        distance = np.linalg.norm(self._points[:, :2] - (spot.x, spot.y), axis=1)
        counts, _ = np.histogram(self._rise[distance < reach],
                                 math.ceil(height / _BACK_STEP), (2 * _FLAT, height))
        return bool(counts.min() >= _MIN_BACK_POINTS)
