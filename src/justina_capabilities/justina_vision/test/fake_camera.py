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

"""A head camera for the tests of the servers, and helpers to wait for them."""

import time

from geometry_msgs.msg import TransformStamped
from justina_vision.rgbd_source import COLOR_TOPIC, DEPTH_TOPIC, INFO_TOPIC
import numpy as np
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import StaticTransformBroadcaster

HEIGHT, WIDTH = 120, 160


def wait_for(condition, timeout=10.0):
    deadline = time.monotonic() + timeout
    while not condition():
        assert time.monotonic() < deadline, 'timed out'
        time.sleep(0.01)


def done(future):
    wait_for(future.done)
    return future.result()


class FakeCamera:
    """Publishes a red surface 1 m away, 2 m above the map and looking down."""

    def __init__(self, node):
        self._node = node
        self.depth = np.full((HEIGHT, WIDTH), 1.0, np.float32)  # tests may change it
        self._publishers = [node.create_publisher(message_type, topic, 1)
                            for message_type, topic in (
                                (Image, COLOR_TOPIC), (Image, DEPTH_TOPIC),
                                (CameraInfo, INFO_TOPIC))]
        self._tf = StaticTransformBroadcaster(node)
        self._tf.sendTransform(self._pose())
        self._timer = node.create_timer(0.05, self._publish)

    def stop(self):
        self._timer.cancel()

    @staticmethod
    def _pose():
        pose = TransformStamped(child_frame_id='camera')
        pose.header.frame_id = 'map'
        pose.transform.translation.z = 2.0
        pose.transform.rotation.x = 1.0  # half a turn: z points to the floor
        pose.transform.rotation.w = 0.0
        return pose

    def _publish(self):
        color = np.zeros((HEIGHT, WIDTH, 3), np.uint8)
        color[..., 0] = 200  # everything is red
        messages = (
            Image(height=HEIGHT, width=WIDTH, encoding='rgb8', step=WIDTH * 3,
                  data=color.tobytes()),
            Image(height=HEIGHT, width=WIDTH, encoding='32FC1', step=WIDTH * 4,
                  data=self.depth.tobytes()),
            CameraInfo(k=[100.0, 0.0, 80.0, 0.0, 100.0, 60.0, 0.0, 0.0, 1.0]))
        stamp = self._node.get_clock().now().to_msg()
        for publisher, message in zip(self._publishers, messages):
            message.header.stamp = stamp
            message.header.frame_id = 'camera'
            publisher.publish(message)
