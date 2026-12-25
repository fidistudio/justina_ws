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

"""A depth image of a scene made of boxes, for the tests of free_space."""

import math

from justina_vision.rgbd_source import Intrinsics
import numpy as np

HEIGHT, WIDTH = 240, 320
INTRINSICS = Intrinsics(280.0, 280.0, 160.0, 120.0)


def box(x, y, z, width, depth, height):
    """Return the two corners of a box that stands at (x, y, z)."""
    return ((x - width / 2, y - depth / 2, z), (x + width / 2, y + depth / 2, z + height))


def camera_at(x, y, z, pitch):
    """Return the pose of a camera that looks along x of the map, ``pitch`` radians down."""
    c, s = math.cos(pitch), math.sin(pitch)
    pose = np.eye(4)
    pose[:3, :3] = np.column_stack(((0.0, -1.0, 0.0), (-s, 0.0, -c), (c, 0.0, -s)))
    pose[:3, 3] = (x, y, z)
    return pose


def render(boxes, map_from_camera):
    """Return the depth image and, for each pixel, the index of its box (-1 for none)."""
    rows, columns = np.mgrid[:HEIGHT, :WIDTH]
    rays = np.dstack(((columns - INTRINSICS.cx) / INTRINSICS.fx,
                      (rows - INTRINSICS.cy) / INTRINSICS.fy,
                      np.ones((HEIGHT, WIDTH)))) @ map_from_camera[:3, :3].T
    rays[rays == 0.0] = 1e-9
    depth = np.full((HEIGHT, WIDTH), np.inf)
    owner = np.full((HEIGHT, WIDTH), -1)
    for index, corners in enumerate(boxes):
        first, second = ((np.asarray(corner) - map_from_camera[:3, 3]) / rays
                         for corner in corners)
        enter = np.minimum(first, second).max(axis=2)
        leave = np.maximum(first, second).min(axis=2)
        is_hit = (enter <= leave) & (enter > 0.0) & (enter < depth)
        depth[is_hit] = enter[is_hit]
        owner[is_hit] = index
    return depth.astype(np.float32), owner
