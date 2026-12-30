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

import itertools
import threading

from action_msgs.msg import GoalStatus
from fake_camera import done, FakeCamera, HEIGHT, wait_for, WIDTH
from justina_interfaces.action import PerceivePeople
from justina_interfaces.msg import Person, PersonArray
from justina_interfaces.srv import MatchPerson
from justina_vision import perceive_people_server
from justina_vision.face_recognizer import Face
from justina_vision.perceive_people_server import (
    _give_names, _in_words, _trousers_color, ESTIMATOR_GROUP, MATCH_SERVICE, PerceivePeopleServer,
    RECOGNIZER_GROUP, SeenPerson, Sighting)
from justina_vision.person_tracker import Track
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


class FakeRecognizer:
    """Tells the faces apart by their column in the image."""

    description = 'fake'
    columns = (80, 150)  # who shows the face

    def load(self, params):
        pass

    def find_faces(self, image):
        return [Face((x - 4, 56, x + 4, 64), np.array([x])) for x in self.columns]

    def embed(self, image, face):
        return np.array([1.0, 0.0] if face.landmarks[0] == 80 else [0.0, 1.0])

    def unload(self):
        pass


class Harness:
    """The Skill, a camera 2 m above the map looking down and a client."""

    def __init__(self, monkeypatch):
        monkeypatch.setattr(perceive_people_server, 'load_plugin',
                            lambda group, name: {ESTIMATOR_GROUP: FakeEstimator,
                                                 RECOGNIZER_GROUP: FakeRecognizer}[group])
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

    def know(self, **faces):
        """Serve a knowledge base with one embedding per name."""
        def match(request, response):
            scores = {name: float(np.dot(face, request.face_embedding))
                      for name, face in faces.items()}
            name = max(scores, key=scores.get)
            response.code = MatchPerson.Response.NOT_FOUND
            if scores[name] > 0.4:
                response.code = MatchPerson.Response.OK
                response.person_id, response.score = name, scores[name]
            return response

        self.peer.create_service(MatchPerson, MATCH_SERVICE, match)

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


def test_goes_on_after_an_image_that_it_cannot_read(harness, monkeypatch):
    estimate, images = FakeEstimator.estimate, itertools.count()

    def fail_first(self, image):
        if next(images) == 0:
            raise ValueError('a bad image')
        return estimate(self, image)

    monkeypatch.setattr(FakeEstimator, 'estimate', fail_first)
    assert harness.run(mode=Goal.FIND, timeout_s=3.0).result.code == Result.OK
    assert next(images) > 1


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


def test_registers_the_face_of_the_closest_person(harness):
    result = harness.run(mode=Goal.REGISTER).result
    assert result.code == Result.OK
    assert result.face_embedding.tolist() == pytest.approx([1.0, 0.0])
    person, = result.people
    assert person.pose.pose.position.x == pytest.approx(0.0, abs=0.01)


def test_registers_the_person_it_is_told(harness):
    wait_for(lambda: harness.published)
    other = harness.published[-1].people[1].track_id
    result = harness.run(mode=Goal.REGISTER, track_id=other).result
    assert result.face_embedding.tolist() == pytest.approx([0.0, 1.0])


def test_moved_photos_do_not_count_in_the_registered_face(harness, monkeypatch):
    sharp = itertools.cycle((1.0, 0.2))
    last = []

    def measure(image, face):
        last[:] = [next(sharp)]
        return last[0]

    monkeypatch.setattr(perceive_people_server, 'sharpness', measure)
    monkeypatch.setattr(FakeRecognizer, 'embed', lambda self, image, face: np.array(
        [1.0, 0.0] if last[0] == 1.0 else [0.0, 1.0]))
    result = harness.run(mode=Goal.REGISTER).result
    assert result.face_embedding.tolist() == pytest.approx([1.0, 0.0])


@pytest.mark.parametrize('mode', [Goal.REGISTER, Goal.MATCH])
def test_somebody_from_behind_has_no_face(harness, monkeypatch, mode):
    monkeypatch.setattr(FakeRecognizer, 'columns', ())
    response = harness.run(mode=mode, timeout_s=0.5)
    assert response.status == GoalStatus.STATUS_SUCCEEDED
    assert response.result.code == Result.NO_FACE


def test_a_recognized_person_keeps_the_name(harness):
    harness.know(jane=(0.0, 1.0))
    result = harness.run(mode=Goal.MATCH).result
    assert result.code == Result.OK
    assert [(person.person_id, person.id_score) for person in result.people] == [('jane', 1.0)]
    harness.published.clear()
    wait_for(lambda: harness.published)
    assert [person.person_id for person in harness.published[-1].people] == ['', 'jane']
    assert harness.run(who='jane').result.people[0].person_id == 'jane'


def test_looks_for_one_person_among_the_known_ones(harness):
    harness.know(alex=(1.0, 0.0), jane=(0.0, 1.0))
    person, = harness.run(mode=Goal.MATCH, who='jane').result.people
    assert person.person_id == 'jane'
    assert harness.run(mode=Goal.MATCH, who='robin', timeout_s=0.5).result.code == Result.NOT_FOUND


def test_a_stranger_is_not_found(harness):
    harness.know(alex=(-1.0, -1.0))
    assert harness.run(mode=Goal.MATCH, timeout_s=0.5).result.code == Result.NOT_FOUND


def test_without_knowledge_base_nobody_is_recognized(harness):
    response = harness.run(mode=Goal.MATCH)
    assert response.status == GoalStatus.STATUS_ABORTED
    assert response.result.code == Result.UNAVAILABLE


def test_two_people_are_not_the_same_one():
    before, alex, twin = (
        SeenPerson(Person(), None, Track(number, np.zeros(2), 0.0)) for number in range(3))
    before.track.person_id = 'alex'
    sighting = Sighting(None, [before, alex, twin])
    assert _give_names(sighting, [(0.5, 'alex', twin), (0.9, 'alex', alex)]) == [alex]
    assert [person.track.person_id for person in sighting.people] == ['', 'alex', '']
    assert [person.message.person_id for person in sighting.people] == ['', 'alex', '']


def test_describes_the_clothes_of_a_person(harness):
    result = harness.run(mode=Goal.DESCRIBE).result
    assert result.code == Result.OK
    assert result.description == 'a red shirt and red trousers'
    person, = result.people
    assert person.pose.pose.position.x == pytest.approx(0.0, abs=0.01)


def test_hidden_clothes_are_not_described(harness, monkeypatch):
    monkeypatch.setattr(perceive_people_server, '_clothes', lambda image, pose: {})
    result = harness.run(mode=Goal.DESCRIBE).result
    assert (result.code, result.description) == (Result.NOT_FOUND, '')


@pytest.mark.parametrize('knees_y, knees_confidence, expected', [
    (400, 0.9, 'red'),    # in the image
    (479, 0.1, 'red'),    # somebody close: they are below the image
    (400, 0.1, None),     # behind a table
    (250, 0.9, None),     # nearly as high as the hips: there is nothing between them
])
def test_the_clothes_of_somebody_who_does_not_fit_are_seen(
        knees_y, knees_confidence, expected):
    pixels, confidence = np.zeros((len(Keypoint), 2)), np.ones(len(Keypoint))
    knees = [Keypoint.LEFT_KNEE, Keypoint.RIGHT_KNEE]
    pixels[[Keypoint.LEFT_HIP, Keypoint.RIGHT_HIP]] = [[360, 240], [240, 240]]
    pixels[knees] = [[360, knees_y], [240, knees_y]]
    confidence[knees] = knees_confidence
    image = np.full((480, 640, 3), (200, 200, 200), np.uint8)
    image[240:, 200:400] = (200, 20, 20)
    pose = BodyPose(score=0.9, box=(200, 0, 400, 480), pixels=pixels, confidence=confidence)
    assert _trousers_color(image, pose) == expected


def test_only_the_colors_of_most_images_are_said():
    looks = [{'shirt': 'red', 'trousers': 'blue'}, {'shirt': 'red', 'trousers': 'black'},
             {'shirt': 'pink'}]
    assert _in_words(looks) == 'a red shirt'
    assert _in_words([{'trousers': 'blue'}]) == 'blue trousers'


def test_a_mode_that_is_not_ready(harness):
    response = harness.run(mode=Goal.HANDS)
    assert response.status == GoalStatus.STATUS_ABORTED
    assert response.result.code == Result.UNAVAILABLE


def test_works_again_after_a_pause(harness):
    assert harness.skill.trigger_deactivate() == TransitionCallbackReturn.SUCCESS
    wait_for(lambda: harness.peer.count_subscribers(COLOR_TOPIC) == 0)
    assert not harness.send().accepted
    assert harness.skill.trigger_activate() == TransitionCallbackReturn.SUCCESS
    assert harness.run().result.code == Result.OK
