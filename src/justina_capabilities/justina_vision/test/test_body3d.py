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

from justina_vision.body3d import lift_body
from justina_vision.pose_estimator import BodyPose, Keypoint
from justina_vision.rgbd_source import Intrinsics
import numpy as np
from people import standing_points
import pytest

CAMERA = Intrinsics(500.0, 500.0, 320.0, 240.0)
HEIGHT = 1.2
# The camera is at (3, 0, HEIGHT) in the map and looks at the person, along -x.
MAP_FROM_CAMERA = np.array([[0, 0, -1, 3.0], [1, 0, 0, 0], [0, -1, 0, HEIGHT], [0, 0, 0, 1.0]])
WALL = 5.0


def picture(points):
    """Draw every keypoint as a patch of depth in front of a wall."""
    camera = (points - MAP_FROM_CAMERA[:3, 3]) @ MAP_FROM_CAMERA[:3, :3]
    pixels = camera[:, :2] / camera[:, 2:] * 500.0 + (320.0, 240.0)
    depth = np.full((480, 640), WALL, np.float32)
    for (x, y), z in zip(pixels.round().astype(int), camera[:, 2]):
        depth[y - 3:y + 4, x - 3:x + 4] = z
    return BodyPose(0.9, (0, 0, 0, 0), pixels, np.ones(len(Keypoint))), depth


def test_places_the_body_in_the_map():
    pose, depth = picture(standing_points())
    body = lift_body(pose, depth, CAMERA, MAP_FROM_CAMERA)
    assert body.points == pytest.approx(standing_points(), abs=0.03)
    assert body.torso == pytest.approx((0.0, 0.0, 1.175), abs=0.03)
    assert body.head == pytest.approx((0.06, 0.0, 1.63), abs=0.05)


def test_the_wall_behind_a_hand_is_not_the_hand():
    pose, depth = picture(standing_points())
    x, y = pose.pixels[Keypoint.LEFT_WRIST].round().astype(int)
    depth[y - 3:y + 4, x - 3:x + 4] = WALL
    body = lift_body(pose, depth, CAMERA, MAP_FROM_CAMERA)
    assert np.isnan(body.points[Keypoint.LEFT_WRIST]).all()
    assert not np.isnan(body.points[Keypoint.RIGHT_WRIST]).any()


def test_from_behind_the_head_is_over_the_shoulders():
    pose, depth = picture(standing_points())
    pose.confidence[:5] = 0.1
    body = lift_body(pose, depth, CAMERA, MAP_FROM_CAMERA)
    assert body.head == pytest.approx((0.0, 0.0, 1.65), abs=0.05)


@pytest.mark.parametrize('nothing', [0.0, np.nan, np.inf])
def test_without_depth_there_is_no_body(nothing):
    pose, depth = picture(standing_points())
    assert lift_body(pose, np.full_like(depth, nothing), CAMERA, MAP_FROM_CAMERA) is None


def test_half_a_torso_on_the_wall_is_still_a_body():
    # Between the person and the wall there is nobody: the depth in the middle is of neither.
    pose, depth = picture(standing_points())
    for keypoint in (Keypoint.LEFT_SHOULDER, Keypoint.LEFT_HIP):
        x, y = pose.pixels[keypoint].round().astype(int)
        depth[y - 3:y + 4, x - 3:x + 4] = WALL + 1.0
    body = lift_body(pose, depth, CAMERA, MAP_FROM_CAMERA)
    assert body.torso[0] == pytest.approx(0.0, abs=0.05)
    assert np.isnan(body.points[Keypoint.LEFT_SHOULDER]).all()
