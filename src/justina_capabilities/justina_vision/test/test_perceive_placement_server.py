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

"""The PerceivePlacement Skill through its lifecycle, with a fake detector and camera."""

import math
import threading

from action_msgs.msg import GoalStatus
from fake_camera import done, FakeCamera, wait_for
from fake_detector import FakeDetector, publish_catalog
from justina_interfaces.action import PerceivePlacement
from justina_interfaces.msg import Arm
from justina_vision import shared_detector
from justina_vision.perceive_placement_server import PerceivePlacementServer
from justina_vision.result_view import ResultView
from justina_vision.rgbd_source import RgbdSource
from justina_vision.shared_detector import SharedDetector
import numpy as np
import pytest
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.lifecycle import TransitionCallbackReturn
from rclpy.parameter import Parameter

Result, Goal = PerceivePlacement.Result, PerceivePlacement.Goal


class Harness:
    """
    The Skill over a table 1 m high with a coke in the middle and chips beside it.

    The camera sees 1.6 x 1.2 m of it: image right is x, image up is y.
    """

    def __init__(self, monkeypatch):
        monkeypatch.setattr(shared_detector, 'load_plugin', lambda group, name: FakeDetector)
        self.source = RgbdSource()
        self.detector = SharedDetector()
        self.skill = PerceivePlacementServer(
            self.source, self.detector, ResultView(self.source),
            parameter_overrides=[Parameter('frame_timeout_s', value=1.0)])
        self.peer = rclpy.create_node('perceive_placement_test_peer')
        self.client = ActionClient(self.peer, PerceivePlacement, 'perceive_placement')
        publish_catalog(self.peer)
        self.camera = FakeCamera(self.peer)
        self.camera.depth[50:70, 70:90] = 0.9  # the coke
        self.camera.depth[50:70, 120:140] = 0.9  # the chips
        self.executor = MultiThreadedExecutor()
        self.nodes = (self.source, self.detector, self.skill, self.peer)
        for node in self.nodes:
            self.executor.add_node(node)
        threading.Thread(target=self.executor.spin, daemon=True).start()
        assert self.skill.trigger_configure() == TransitionCallbackReturn.SUCCESS
        assert self.skill.trigger_activate() == TransitionCallbackReturn.SUCCESS
        assert self.client.wait_for_server(timeout_sec=5.0)

    def send(self, **fields):
        return done(self.client.send_goal_async(Goal(**fields)))

    def run(self, **fields):
        return done(self.send(**fields).get_result_async())

    def close(self):
        self.executor.shutdown()
        self.client.destroy()
        for node in reversed(self.nodes):
            node.destroy_node()


@pytest.fixture
def harness(monkeypatch):
    rclpy.init()
    harness = Harness(monkeypatch)
    yield harness
    harness.close()
    rclpy.shutdown()


def positions(result):
    return [(pose.pose.position.x, pose.pose.position.y) for pose in result.candidates]


@pytest.mark.parametrize('category, x', [('drinks', 0.0), ('snacks', 0.45)])
def test_next_to_a_category(harness, category, x):
    response = harness.run(mode=Goal.NEXT_TO_CATEGORY, category=category)
    assert response.status == GoalStatus.STATUS_SUCCEEDED
    assert response.result.code == Result.OK
    assert response.result.surface_height == pytest.approx(1.0, abs=0.01)
    pose = response.result.candidates[0]
    assert pose.header.frame_id == 'map'
    assert pose.pose.position.z == pytest.approx(1.0, abs=0.01)
    distance = math.dist(positions(response.result)[0], (x, 0.0))
    assert 0.15 < distance < 0.28  # beside the 20 cm object, not on it


def test_without_that_category_anywhere_will_do(harness):
    response = harness.run(mode=Goal.NEXT_TO_CATEGORY, category='fruits')
    assert response.result.code == Result.OK
    assert len(response.result.candidates) == 5


def test_free_space_is_never_on_an_object(harness):
    spots = positions(harness.run(mode=Goal.FREE_SPACE).result)
    assert spots
    for x, y in spots:
        for left in (-0.1, 0.4):
            assert not (left - 0.05 < x < left + 0.25 and abs(y) < 0.15)


def test_free_space_is_in_front_of_the_arm(harness):
    left, right = (
        positions(harness.run(mode=Goal.FREE_SPACE, arm=Arm(value=arm)).result)[0][0]
        for arm in (Arm.LEFT, Arm.RIGHT))
    assert left < 0.0 < right


def test_a_footprint_that_does_not_fit_has_no_space(harness):
    goal = Goal(mode=Goal.FREE_SPACE)
    goal.footprint.x = goal.footprint.y = goal.footprint.z = 1.3
    response = done(done(harness.client.send_goal_async(goal)).get_result_async())
    assert response.status == GoalStatus.STATUS_SUCCEEDED
    assert response.result.code == Result.NO_SPACE


def test_without_a_surface_there_is_no_place(harness):
    harness.camera.depth[:] = 2.0  # only the floor
    assert harness.run(mode=Goal.FREE_SPACE).result.code == Result.NO_SURFACE
    on_floor = harness.run(mode=Goal.FREE_SPACE, location_id='floor_here').result
    assert on_floor.code == Result.OK
    assert on_floor.surface_height == pytest.approx(0.0, abs=0.01)


def test_looks_only_at_the_surface_of_that_height(harness):
    harness.camera.depth[:, 80:] = 1.4  # another shelf, 60 cm high, to the right
    for height in (1.0, 0.6):
        result = harness.run(mode=Goal.FREE_SPACE, height=height + 0.05).result
        assert result.surface_height == pytest.approx(height, abs=0.01)
    assert harness.run(mode=Goal.FREE_SPACE, height=0.3).result.code == Result.NO_SURFACE


def test_lets_go_over_the_middle_of_a_container(harness):
    assert harness.run(mode=Goal.INTO_CONTAINER).result.code != Result.OK  # only a table
    harness.camera.depth[:] = 1.95  # the floor, or the bottom
    harness.camera.depth[30:90, 50:110] = 1.5  # the rim, 50 cm high
    harness.camera.depth[36:84, 56:104] = 1.95
    result = harness.run(mode=Goal.INTO_CONTAINER).result
    assert result.code == Result.OK
    assert positions(result)[0] == pytest.approx((0.0, 0.0), abs=0.05)
    assert result.candidates[0].pose.position.z == pytest.approx(0.70, abs=0.01)
    assert harness.run(mode=Goal.INTO_CONTAINER, height=0.45).result.code == Result.OK
    assert harness.run(mode=Goal.INTO_CONTAINER, height=0.8).result.code != Result.OK


def test_a_free_seat_needs_a_back(harness):
    harness.camera.depth[:] = 1.55  # as high as a seat
    assert harness.run(mode=Goal.FREE_SEAT).result.code == Result.NO_SPACE
    harness.camera.depth[30:40] = np.linspace(1.15, 1.51, 10)[:, np.newaxis]
    result = harness.run(mode=Goal.FREE_SEAT).result
    assert result.code == Result.OK
    assert result.surface_height == pytest.approx(0.45, abs=0.01)


def test_other_modes_and_no_camera_are_unavailable(harness):
    assert harness.run(mode=Goal.STACK).result.code == Result.UNAVAILABLE
    harness.camera.stop()
    response = harness.run(mode=Goal.FREE_SPACE)
    assert response.status == GoalStatus.STATUS_ABORTED
    assert response.result.code == Result.UNAVAILABLE


def test_the_detector_is_loaded_while_someone_holds_it(harness):
    harness.detector.acquire()
    assert harness.skill.trigger_deactivate() == TransitionCallbackReturn.SUCCESS
    assert harness.skill.trigger_cleanup() == TransitionCallbackReturn.SUCCESS
    wait_for(lambda: harness.detector.match(['drinks']) == {'coke', 'water'})
    harness.detector.release()
    assert harness.skill.trigger_configure() == TransitionCallbackReturn.SUCCESS
