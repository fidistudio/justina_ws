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

"""Lifter3D on depth images of known shapes, seen by a camera above a table."""

import cv2
from justina_vision.lifter3d import lift
from justina_vision.rgbd_source import Intrinsics
import numpy as np
import pytest

INTRINSICS = Intrinsics(fx=577.0, fy=577.0, cx=320.0, cy=240.0)
SHAPE = (480, 640)
TABLE_Z = 0.75


def camera_looking_down(degrees):
    """Return the pose of a camera 1.45 m high, tilted down, looking along +x."""
    tilt = np.radians(degrees)
    forward = np.array([np.cos(tilt), 0.0, -np.sin(tilt)])
    right = np.array([0.0, -1.0, 0.0])
    pose = np.eye(4)
    pose[:3, :3] = np.column_stack((right, np.cross(forward, right), forward))
    pose[:3, 3] = (0.0, 0.0, 1.45)
    return pose


def render_box(map_from_camera, center, size):
    """Return the depth of a box standing on a table, and the mask of the box."""
    v, u = np.indices(SHAPE)
    rays = np.stack(((u - INTRINSICS.cx) / INTRINSICS.fx, (v - INTRINSICS.cy) / INTRINSICS.fy,
                     np.ones(SHAPE)), axis=-1) @ map_from_camera[:3, :3].T
    origin = map_from_camera[:3, 3]
    with np.errstate(divide='ignore'):
        first = (np.subtract(center, np.divide(size, 2)) - origin) / rays
        second = (np.add(center, np.divide(size, 2)) - origin) / rays
        table = (TABLE_Z - origin[2]) / rays[..., 2]
    enter = np.minimum(first, second).max(axis=-1)
    leave = np.maximum(first, second).min(axis=-1)
    mask = (enter < leave) & (enter > 0)
    depth = np.where(mask, enter, np.where(table > 0, table, 0.0))
    return depth.astype(np.float32), mask


def test_a_box_seen_from_above_keeps_its_pose_and_size():
    center, size = (0.8, 0.1, 0.85), (0.08, 0.16, 0.20)
    pose = camera_looking_down(40)
    depth, mask = render_box(pose, center, size)
    box = lift(mask, depth, INTRINSICS, pose)
    assert box.center == pytest.approx(center, abs=0.01)
    assert sorted(box.size[:2]) == pytest.approx([0.08, 0.16], abs=0.01)
    assert box.size[2] == pytest.approx(0.20, abs=0.01)


def test_background_inside_the_mask_does_not_stretch_the_box():
    center, size = (0.8, 0.0, 0.80), (0.07, 0.07, 0.10)
    pose = camera_looking_down(40)
    depth, mask = render_box(pose, center, size)
    rows, columns = np.nonzero(mask)
    depth[rows[::10], columns[::10]] = 3.0  # the wall behind
    box = lift(mask, depth, INTRINSICS, pose)
    assert box.center == pytest.approx(center, abs=0.015)


def test_the_smeared_edge_of_the_depth_does_not_stretch_the_box():
    pose = camera_looking_down(40)
    depth, mask = render_box(pose, (0.8, 0.0, 0.85), (0.07, 0.07, 0.20))
    depth = cv2.blur(depth, (5, 5))  # the camera mixes the depths at both sides of an edge
    box = lift(mask, depth, INTRINSICS, pose)
    assert box.size[:2] == pytest.approx((0.07, 0.07), abs=0.02)  # 0.19 with the edge


def test_the_shadow_in_the_mask_does_not_stretch_the_box():
    center, size = (0.8, 0.1, 0.85), (0.08, 0.05, 0.20)
    pose = camera_looking_down(40)
    depth, mask = render_box(pose, center, size)
    rows, columns = np.nonzero(mask)
    mask[rows.max() - 20:rows.max() + 40, columns.min() - 40:columns.max()] = True
    box = lift(mask, depth, INTRINSICS, pose)
    assert box.center == pytest.approx(center, abs=0.01)
    assert sorted(box.size[:2]) == pytest.approx([0.05, 0.08], abs=0.01)


def test_a_thin_object_is_not_lost_as_an_edge():
    depth = np.full(SHAPE, 1.0, np.float32)
    mask = np.zeros(SHAPE, bool)
    mask[200:260, 318:323] = True
    depth[200:260, 319:322] = 0.9
    assert lift(mask, depth, INTRINSICS, np.eye(4)) is not None


def test_the_box_reaches_down_to_the_table():
    pose = camera_looking_down(40)
    # Its lower 4 cm are not seen, as under the belly of an apple.
    depth, mask = render_box(pose, (0.8, 0.0, 0.81), (0.08, 0.08, 0.04))
    box = lift(mask, depth, INTRINSICS, pose)
    assert box.center[2] - box.size[2] / 2 == pytest.approx(TABLE_Z, abs=0.01)
    assert box.center[2] + box.size[2] / 2 == pytest.approx(0.83, abs=0.01)


def test_glass_takes_the_depth_of_its_support():
    center, size = (0.8, 0.0, 0.80), (0.07, 0.07, 0.10)
    pose = camera_looking_down(40)
    depth, mask = render_box(pose, center, size)
    depth[mask] = 0.0  # the camera sees nothing in it
    box = lift(mask, depth, INTRINSICS, pose)
    assert box.center == pytest.approx(center, abs=0.06)


@pytest.mark.parametrize('blind', [0.0, np.nan, np.inf])
def test_no_depth_at_all_is_no_box(blind):
    mask = np.zeros(SHAPE, bool)
    mask[200:260, 300:340] = True
    assert lift(mask, np.full(SHAPE, blind, np.float32), INTRINSICS, np.eye(4)) is None


def test_an_empty_mask_is_no_box():
    assert lift(np.zeros(SHAPE, bool), np.ones(SHAPE, np.float32), INTRINSICS, np.eye(4)) is None
