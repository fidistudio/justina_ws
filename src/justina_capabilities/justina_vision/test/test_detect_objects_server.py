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

"""The DetectObjects Skill through its lifecycle, with a fake detector and camera."""

import threading
import time

from action_msgs.msg import GoalStatus
import cv2
from geometry_msgs.msg import TransformStamped
from justina_interfaces.action import DetectObjects
from justina_interfaces.msg import KnowledgeChanged, VocabularyEntry
from justina_interfaces.srv import GetVocabulary
from justina_vision import detect_objects_server
from justina_vision.detect_objects_server import DetectObjectsServer
from justina_vision.detector import Segment
from justina_vision.result_view import RESULT_TOPIC, ResultView
from justina_vision.rgbd_source import COLOR_TOPIC, DEPTH_TOPIC, INFO_TOPIC, RgbdSource
import numpy as np
import pytest
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.lifecycle import TransitionCallbackReturn
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import CameraInfo, CompressedImage, Image
from tf2_ros import StaticTransformBroadcaster

HEIGHT, WIDTH = 120, 160
LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
Result, Goal = DetectObjects.Result, DetectObjects.Goal


class FakeDetector:
    """Sees a coke in the middle of every image and chips on its right."""

    description = 'fake'
    class_ids = ('coke', 'chips', 'water')

    def load(self, params):
        pass

    def detect(self, image):
        segments = []
        for class_id, score, left in (('coke', 0.9, 70), ('chips', 0.6, 120)):
            mask = np.zeros(image.shape[:2], bool)
            mask[50:70, left:left + 20] = True
            segments.append(Segment(class_id, score, (left, 50.0, left + 20.0, 70.0), mask))
        return segments

    def unload(self):
        pass


def wait_for(condition, timeout=10.0):
    deadline = time.monotonic() + timeout
    while not condition():
        assert time.monotonic() < deadline, 'timed out'
        time.sleep(0.01)


def done(future):
    wait_for(future.done)
    return future.result()


class Harness:
    """The Skill, a camera 2 m above the map looking down, a knowledge base and a client."""

    def __init__(self, monkeypatch):
        monkeypatch.setattr(detect_objects_server, 'load_plugin', lambda group, name: FakeDetector)
        self.source = RgbdSource()
        self.skill = DetectObjectsServer(
            self.source, ResultView(self.source),
            parameter_overrides=[Parameter('frame_timeout_s', value=1.0)])
        self.peer = rclpy.create_node('detect_objects_test_peer')
        self.client = ActionClient(self.peer, DetectObjects, 'detect_objects')
        self.publishers = [self.peer.create_publisher(message_type, topic, 1)
                           for message_type, topic in (
                               (Image, COLOR_TOPIC), (Image, DEPTH_TOPIC),
                               (CameraInfo, INFO_TOPIC))]
        self.peer.create_service(GetVocabulary, '/knowledge/get_vocabulary', self._vocabulary)
        self.changed = self.peer.create_publisher(KnowledgeChanged, '/knowledge/changed', LATCHED)
        self.changed.publish(KnowledgeChanged(kinds=['objects']))
        self.tf = StaticTransformBroadcaster(self.peer)
        self.tf.sendTransform(self._camera_pose())
        self.camera = self.peer.create_timer(0.05, self._publish_images)
        self.feedback = []
        self.executor = MultiThreadedExecutor()
        for node in (self.source, self.skill, self.peer):
            self.executor.add_node(node)
        threading.Thread(target=self.executor.spin, daemon=True).start()
        assert self.skill.trigger_configure() == TransitionCallbackReturn.SUCCESS
        assert self.skill.trigger_activate() == TransitionCallbackReturn.SUCCESS
        assert self.client.wait_for_server(timeout_sec=5.0)

    @staticmethod
    def _vocabulary(request, response):
        if request.kind == 'objects':
            response.entries = [
                VocabularyEntry(id='coke', display_name='coke', category='drinks'),
                VocabularyEntry(id='water', display_name='water', category='drinks'),
                VocabularyEntry(id='chips', display_name='chips', category='snacks')]
        return response

    @staticmethod
    def _camera_pose():
        pose = TransformStamped(child_frame_id='camera')
        pose.header.frame_id = 'map'
        pose.transform.translation.z = 2.0
        pose.transform.rotation.x = 1.0  # half a turn: z points to the floor
        pose.transform.rotation.w = 0.0
        return pose

    def _publish_images(self):
        color = np.zeros((HEIGHT, WIDTH, 3), np.uint8)
        color[..., 0] = 200  # everything is red
        depth = np.full((HEIGHT, WIDTH), 1.0, np.float32)
        messages = (
            Image(height=HEIGHT, width=WIDTH, encoding='rgb8', step=WIDTH * 3,
                  data=color.tobytes()),
            Image(height=HEIGHT, width=WIDTH, encoding='32FC1', step=WIDTH * 4,
                  data=depth.tobytes()),
            CameraInfo(k=[100.0, 0.0, 80.0, 0.0, 100.0, 60.0, 0.0, 0.0, 1.0]))
        stamp = self.peer.get_clock().now().to_msg()
        for publisher, message in zip(self.publishers, messages):
            message.header.stamp = stamp
            message.header.frame_id = 'camera'
            publisher.publish(message)

    def send(self, **fields):
        return done(self.client.send_goal_async(
            Goal(**fields), feedback_callback=lambda message: self.feedback.append(
                message.feedback)))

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


def ids(detections):
    return [detection.detection.results[0].hypothesis.class_id for detection in detections]


def test_finds_every_object_in_the_map(harness):
    response = harness.run(want_attributes=True)
    assert response.status == GoalStatus.STATUS_SUCCEEDED
    assert response.result.code == Result.OK
    coke, chips = response.result.detections
    assert ids([coke, chips]) == ['coke', 'chips']
    assert (coke.category, chips.category) == ('drinks', 'snacks')
    assert coke.detection.header.frame_id == 'map'
    center = coke.detection.bbox.center.position
    assert (center.x, center.y, center.z) == pytest.approx((0.0, 0.0, 1.0), abs=0.01)
    assert (coke.box.center.position.x, coke.box.size_x) == (80.0, 20.0)
    assert [(item.key, item.value) for item in coke.attributes] == [('color', 'red')]


def test_looks_only_for_what_is_asked(harness):
    assert ids(harness.run(queries=['snacks']).result.detections) == ['chips']
    assert ids(harness.run(max_results=1).result.detections) == ['coke']


def test_nothing_found_is_an_answer(harness):
    response = harness.run(queries=['water'])
    assert response.status == GoalStatus.STATUS_SUCCEEDED
    assert response.result.code == Result.NOT_FOUND


def test_an_unknown_object_is_unavailable(harness):
    response = harness.run(queries=['unicorn'])
    assert response.status == GoalStatus.STATUS_ABORTED
    assert response.result.code == Result.UNAVAILABLE


def test_without_camera_it_gives_up(harness):
    harness.camera.cancel()
    response = harness.run()
    assert response.status == GoalStatus.STATUS_ABORTED
    assert response.result.code == Result.UNAVAILABLE


def test_shows_the_last_result_to_a_late_screen(harness):
    harness.run(queries=['snacks'])
    pictures = []
    harness.peer.create_subscription(CompressedImage, RESULT_TOPIC, pictures.append, LATCHED)
    wait_for(lambda: pictures)
    picture = cv2.imdecode(np.frombuffer(pictures[0].data, np.uint8), cv2.IMREAD_COLOR_RGB)
    assert picture.shape == (HEIGHT, WIDTH, 3)
    red, green, _ = np.moveaxis(picture.astype(int), -1, 0)
    is_green = green > red + 50  # the image itself is red
    assert is_green[:, 110:].any()  # the chips, the chosen one
    assert not is_green[:, :100].any()  # the coke, only seen


def test_watch_reports_until_canceled(harness):
    goal_handle = harness.send(mode=Goal.WATCH, queries=['coke'])
    wait_for(lambda: len(harness.feedback) >= 3)
    assert ids(harness.feedback[-1].detections) == ['coke']
    done(goal_handle.cancel_goal_async())
    response = done(goal_handle.get_result_async())
    assert response.status == GoalStatus.STATUS_CANCELED
    assert ids(response.result.detections) == ['coke']


def test_a_new_goal_replaces_the_running_one(harness):
    watch = harness.send(mode=Goal.WATCH)
    assert ids(harness.run(queries=['coke']).result.detections) == ['coke']
    assert done(watch.get_result_async()).status == GoalStatus.STATUS_ABORTED


def test_listens_to_the_camera_only_while_active(harness):
    assert harness.peer.count_subscribers(COLOR_TOPIC) == 1
    assert harness.skill.trigger_deactivate() == TransitionCallbackReturn.SUCCESS
    wait_for(lambda: harness.peer.count_subscribers(COLOR_TOPIC) == 0)
    assert not harness.send().accepted
