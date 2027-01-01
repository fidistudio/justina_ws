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

"""Free places in scenes made of boxes, whose answers are known."""

import math

from justina_vision.free_space import find_surfaces, FreeArea, to_cloud
import numpy as np
import pytest
from scene import box, camera_at, INTRINSICS, render

TABLE = box(1.2, 0.0, 0.0, 0.8, 1.2, 0.75)
FLOOR = box(0.0, 0.0, -0.1, 10.0, 10.0, 0.1)
CAMERA = camera_at(0.0, 0.0, 1.4, 0.55)
CAN = (0.07, 0.07, 0.12)
RADIUS = 0.07
MAX_RANGE = 4.0


def cloud_of(boxes, camera=CAMERA, objects=()):
    """Return the cloud of a scene; the detector saw the boxes whose index is in objects."""
    depth, owner = render(boxes, camera)
    return to_cloud(depth, INTRINSICS, camera, np.isin(owner, objects), MAX_RANGE)


def spots_on_table(boxes, target=(0.0, 0.0), clear_height=0.2, comfort=0.05, **kwargs):
    cloud = cloud_of([TABLE, FLOOR, *boxes], **kwargs)
    plane = find_surfaces(cloud, 0.15, 1.8)[0]
    return FreeArea(cloud, plane, clear_height).spots(
        RADIUS, target, 2 * RADIUS, 5, comfort)


def gap(spot, corners):
    """Return the metres between a spot and a box, seen from above."""
    lowest, highest = np.array(corners)[:, :2]
    outside = np.maximum(np.maximum(lowest - (spot.x, spot.y), (spot.x, spot.y) - highest), 0.0)
    return float(np.linalg.norm(outside))


def test_finds_every_surface_and_its_height():
    shelf = box(1.4, 0.0, 1.1, 0.3, 1.0, 0.02)
    cloud = cloud_of([TABLE, FLOOR, shelf], camera_at(0.0, 0.0, 1.5, 0.4))
    heights = [plane.height(1.3, 0.0) for plane in find_surfaces(cloud, 0.15, 1.8)]
    assert sorted(heights) == pytest.approx([0.75, 1.12], abs=0.005)
    floor, *_ = find_surfaces(cloud, -0.1, 0.1)
    assert floor.height(2.0, 0.0) == pytest.approx(0.0, abs=0.005)


def test_a_wall_or_an_empty_view_has_no_surface():
    wall = box(2.0, 0.0, 0.0, 0.1, 6.0, 3.0)
    assert find_surfaces(cloud_of([wall]), 0.15, 1.8) == []
    assert find_surfaces(cloud_of([]), 0.15, 1.8) == []


def test_follows_a_surface_that_looks_tilted():
    # The robot believes its camera looks 2 degrees less down than it does.
    depth, owner = render([TABLE], CAMERA)
    believed = camera_at(0.0, 0.0, 1.4, 0.55 - math.radians(2.0))
    cloud = to_cloud(depth, INTRINSICS, believed, np.zeros(depth.shape, bool), MAX_RANGE)
    plane = max(find_surfaces(cloud, 0.15, 1.8),
                key=lambda plane: FreeArea(cloud, plane, 0.2).room(RADIUS))
    assert plane.a == pytest.approx(math.tan(math.radians(2.0)), abs=0.005)
    assert FreeArea(cloud, plane, 0.2).room(RADIUS) > 0.5


def test_a_spot_is_on_the_table_and_clear_of_everything():
    rng = np.random.default_rng(1)
    things = [box(x, y, 0.75, *CAN) for x, y in zip(rng.uniform(0.9, 1.5, 8),
                                                    rng.uniform(-0.5, 0.5, 8))]
    spots = spots_on_table(things)
    assert len(spots) == 5
    for spot in spots:
        assert spot.z == pytest.approx(0.75, abs=0.005)
        assert 0.8 + RADIUS <= spot.x + 0.02 and spot.x - 0.02 <= 1.6 - RADIUS
        assert abs(spot.y) <= 0.6 - RADIUS + 0.02
        assert min(gap(spot, thing) for thing in things) >= RADIUS - 0.02


def test_goes_as_close_to_the_target_as_it_fits():
    can = box(1.1, 0.2, 0.75, *CAN)
    best, *others = spots_on_table([can], target=(1.1, 0.2))
    assert RADIUS - 0.02 <= gap(best, can) < RADIUS + 0.08
    assert best.cost <= min(spot.cost for spot in others)


def test_goes_farther_from_things_if_the_hand_needs_room():
    can = box(1.0, 0.0, 0.75, *CAN)
    close, *_ = spots_on_table([can], target=(1.0, 0.1))
    roomy, *_ = spots_on_table([can], target=(1.0, 0.1), comfort=0.10)
    assert gap(roomy, can) > gap(close, can) + 0.03


def test_what_hides_behind_an_object_is_not_free():
    cereal = box(1.0, 0.0, 0.75, 0.08, 0.3, 0.3)
    behind = [spot for spot in spots_on_table([cereal], target=(1.2, 0.0))
              if 1.04 < spot.x < 1.25 and abs(spot.y) < 0.1]
    assert behind == []


def test_an_object_as_flat_as_the_table_needs_the_detector():
    fork = box(1.1, 0.0, 0.75, 0.2, 0.1, 0.005)
    assert gap(spots_on_table([fork], target=(1.1, 0.0))[0], fork) == 0.0
    best = spots_on_table([fork], target=(1.1, 0.0), objects=[2])[0]
    assert gap(best, fork) >= RADIUS - 0.02


def test_under_a_shelf_only_what_is_low_enough_fits():
    camera = camera_at(0.0, 0.0, 0.95, 0.3)
    shelf = box(1.2, 0.0, 1.0, 0.8, 1.2, 0.02)
    assert spots_on_table([shelf], clear_height=0.2, camera=camera)
    assert spots_on_table([shelf], clear_height=0.3, camera=camera) == []


def test_a_full_table_has_no_space():
    things = [box(x, y, 0.75, *CAN) for x in np.arange(0.85, 1.6, 0.15)
              for y in np.arange(-0.55, 0.6, 0.15)]
    assert spots_on_table(things) == []


def bin_at(x, y, height=0.4, side=0.28):
    """Return the bottom and the four walls, of 1 cm, of a bin without a lid."""
    wall = (side - 0.01) / 2
    return [box(x, y, 0.0, side, side, 0.01),
            box(x - wall, y, 0.0, 0.01, side, height), box(x + wall, y, 0.0, 0.01, side, height),
            box(x, y - wall, 0.0, side, 0.01, height), box(x, y + wall, 0.0, side, 0.01, height)]


def spots_in_bin(boxes):
    cloud = cloud_of([FLOOR, *boxes], camera_at(0.0, 0.0, 1.3, 0.9))
    areas = [FreeArea(cloud, plane, 0.2, is_container=True)
             for plane in find_surfaces(cloud, 0.2, 0.9)]
    return [spot for area in areas for spot in area.spots(RADIUS, (0.0, 0.0), 1.0, 1, comfort=1.0)]


def test_the_middle_of_the_mouth_of_a_bin():
    # The walls inside look like a mouth at any height: the rim is the highest one.
    spot = max(spots_in_bin(bin_at(0.6, 0.05)), key=lambda spot: spot.z)
    assert (spot.x, spot.y, spot.z) == pytest.approx((0.6, 0.05, 0.4), abs=0.025)


def test_a_box_or_a_full_bin_is_not_a_mouth():
    assert spots_in_bin([box(0.6, 0.0, 0.0, 0.28, 0.28, 0.4)]) == []
    assert spots_in_bin([*bin_at(0.6, 0.0), box(0.6, 0.0, 0.0, 0.12, 0.12, 0.5)]) == []


def test_what_an_object_hides_on_a_table_is_not_a_mouth():
    cloud = cloud_of([TABLE, FLOOR, box(1.0, 0.0, 0.75, 0.08, 0.3, 0.3)])
    plane = find_surfaces(cloud, 0.2, 0.9)[0]
    assert FreeArea(cloud, plane, 0.2, is_container=True).room(RADIUS) == 0.0


def test_a_chair_has_a_back_and_a_low_table_does_not():
    seat = box(1.5, 0.0, 0.0, 0.45, 0.45, 0.45)
    back = box(1.7, 0.0, 0.45, 0.05, 0.45, 0.45)
    desk = box(1.9, 0.0, 0.65, 0.3, 1.0, 0.1)  # rises beside it, but not from it
    for boxes, expected in (([seat, back], True), ([seat], False), ([seat, desk], False)):
        cloud = cloud_of([*boxes, FLOOR])
        plane = find_surfaces(cloud, 0.35, 0.6)[0]
        area = FreeArea(cloud, plane, 0.5)
        spot = area.spots(0.14, (0.0, 0.0), 0.5, 1)[0]
        assert area.has_back(spot, 0.3, 0.45) is expected
