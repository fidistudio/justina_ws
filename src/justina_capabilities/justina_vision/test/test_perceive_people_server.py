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

"""The PerceivePeople Skill through its lifecycle, with a fake estimator and camera."""

import threading

from action_msgs.msg import GoalStatus
from fake_camera import done, FakeCamera, HEIGHT, wait_for, WIDTH
from justina_interfaces.action import PerceivePeople
from justina_interfaces.msg import PersonArray
from justina_vision import perceive_people_server
from justina_vision.perceive_people_server import PerceivePeopleServer
from justina_vision.pose_estimator import BodyPose, Keypoint
from justina_vision.result_view import RESULT_TOPIC, ResultView
from justina_vision.rgbd_source import COLOR_TOPIC, RgbdSource
import numpy as np
import pytest
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.lifecycle import TransitionCallbackReturn
from rclpy.qos import qos_profile_sensor_data

Result, Goal = PerceivePeople.Result, PerceivePeople.Goal


class FakeEstimator:
    """Sees two people as points: one in the middle of the image and one on its right."""

    description = 'fake'
    columns = (80, 150)

    def load(self, params):
        pass

    def estimate(self, image):
        assert image.shape == (HEIGHT, WIDTH, 3)
        people = []
        for column in self.columns:
            pixels = np.full((len(Keypoint), 2), (column, 60.0))
            corners = [Keypoint.LEFT_SHOULDER, Keypoint.RIGHT_SHOULDER,
                       Keypoint.RIGHT_HIP, Keypoint.LEFT_HIP]
            pixels[corners] += ((5, -5), (-5, -5), (-5, 5), (5, 5))
            people.append(BodyPose(0.9, (column - 5, 50, column + 5, 70), pixels,
                                   np.ones(len(Keypoint))))
        return people

    def unload(self):
        pass


class Harness:
    """The Skill, a camera 2 m above the map looking down and a client."""

    def __init__(self, monkeypatch):
        monkeypatch.setattr(perceive_people_server, 'load_plugin',
                            lambda group, name: FakeEstimator)
        self.source = RgbdSource()
        self.skill = PerceivePeopleServer(self.source, ResultView(self.source))
        self.peer = rclpy.create_node('perceive_people_test_peer')
        self.client = ActionClient(self.peer, PerceivePeople, 'perceive_people')
        self.published = []
        self.peer.create_subscription(PersonArray, 'people', self.published.append,
                                      qos_profile_sensor_data)
        self.camera = FakeCamera(self.peer)
        self.executor = MultiThreadedExecutor()
        for node in (self.source, self.skill, self.peer):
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
        for node in (self.peer, self.skill, self.source):
            node.destroy_node()


@pytest.fixture
def harness(monkeypatch):
    rclpy.init()
    harness = Harness(monkeypatch)
    yield harness
    harness.close()
    rclpy.shutdown()


def test_publishes_people_in_the_map_while_active(harness):
    wait_for(lambda: len(harness.published) >= 3)
    first, last = harness.published[0], harness.published[-1]
    assert last.header.frame_id == 'map'
    closest, other = last.people
    position = closest.pose.pose.position
    assert (position.x, position.y, position.z) == pytest.approx((0.0, 0.0, 1.0), abs=0.01)
    assert other.pose.pose.position.x == pytest.approx(0.7, abs=0.01)
    assert closest.head.z == pytest.approx(1.0, abs=0.01)
    assert len(closest.keypoints) == len(Keypoint)
    assert [person.track_id for person in last.people] == [
        person.track_id for person in first.people]


def test_finds_the_closest_person_first(harness):
    response = harness.run(want_attributes=True)
    assert response.status == GoalStatus.STATUS_SUCCEEDED
    assert response.result.code == Result.OK
    closest, _ = response.result.people
    assert closest.pose.pose.position.x == pytest.approx(0.0, abs=0.01)
    assert [(item.key, item.value) for item in closest.attributes] == [('shirt_color', 'red')]
    assert harness.peer.count_publishers(RESULT_TOPIC) == 1


def test_finds_one_person_by_number(harness):
    wait_for(lambda: harness.published)
    wanted = harness.published[-1].people[1].track_id
    person, = harness.run(track_id=wanted).result.people
    assert person.track_id == wanted


def test_nobody_is_an_answer(harness, monkeypatch):
    monkeypatch.setattr(FakeEstimator, 'columns', ())
    response = harness.run(track_id=99, timeout_s=0.5)
    assert response.status == GoalStatus.STATUS_SUCCEEDED
    assert response.result.code == Result.NOT_FOUND
    wait_for(lambda: harness.published and not harness.published[-1].people)


def test_waits_for_somebody_to_come(harness, monkeypatch):
    monkeypatch.setattr(FakeEstimator, 'columns', ())
    goal_handle = harness.send(timeout_s=5.0)
    monkeypatch.setattr(FakeEstimator, 'columns', (80,))
    assert done(goal_handle.get_result_async()).result.code == Result.OK


def test_without_camera_it_is_unavailable(harness):
    harness.camera.stop()
    response = harness.run(timeout_s=0.5)
    assert response.status == GoalStatus.STATUS_ABORTED
    assert response.result.code == Result.UNAVAILABLE


def test_a_goal_can_be_canceled(harness):
    goal_handle = harness.send(track_id=99, timeout_s=30.0)
    done(goal_handle.cancel_goal_async())
    assert done(goal_handle.get_result_async()).status == GoalStatus.STATUS_CANCELED


def test_the_other_modes_are_not_ready(harness):
    response = harness.run(mode=Goal.REGISTER)
    assert response.status == GoalStatus.STATUS_ABORTED
    assert response.result.code == Result.UNAVAILABLE


def test_works_again_after_a_pause(harness):
    assert harness.skill.trigger_deactivate() == TransitionCallbackReturn.SUCCESS
    wait_for(lambda: harness.peer.count_subscribers(COLOR_TOPIC) == 0)
    assert not harness.send().accepted
    assert harness.skill.trigger_activate() == TransitionCallbackReturn.SUCCESS
    assert harness.run().result.code == Result.OK
