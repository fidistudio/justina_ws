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

"""The head camera for every Skill of the process: color, depth and where it was."""

from collections.abc import Callable
from dataclasses import dataclass
import threading

from message_filters import ApproximateTimeSynchronizer, Subscriber
import numpy as np
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformException, TransformListener

COLOR_TOPIC = '/camera/color/image_raw'
DEPTH_TOPIC = '/camera/depth/image_raw'
INFO_TOPIC = '/camera/color/camera_info'
_POLL_S = 0.1  # how often wait_frame checks whether to give up


@dataclass(frozen=True, slots=True)
class Intrinsics:
    """Pinhole camera model, in pixels."""

    fx: float
    fy: float
    cx: float
    cy: float


@dataclass(frozen=True, slots=True, eq=False)
class RgbdFrame:
    """One picture: color (H, W, 3) in RGB and its aligned depth (H, W) in metres."""

    stamp: Time
    frame_id: str
    color: np.ndarray
    depth: np.ndarray  # 0 or not finite where the camera saw nothing
    intrinsics: Intrinsics


class RgbdSource(Node):
    """
    The only subscriber to the camera in the process; the Skills ask it for frames.

    Color and depth are some 30 MB/s, so Python receives them once and only
    while a Skill holds the source. The callback just keeps the newest
    pair; turning it into arrays is up to the thread that asks for a frame.
    """

    def __init__(self, **kwargs) -> None:
        super().__init__('rgbd_source', **kwargs)
        self.declare_parameter('sync_slop_s', 0.02)  # color and depth of one picture
        self.declare_parameter('tf_timeout_s', 0.3)
        self._lock = threading.Lock()
        self._users = 0
        self._subscribers: list[Subscriber] = []
        self._tf_listener: TransformListener | None = None
        self._tf = Buffer()
        self._arrived = threading.Condition()
        self._newest: tuple[Image, Image, CameraInfo] | None = None

    def acquire(self) -> None:
        """Start receiving images; each user calls release when it no longer needs them."""
        with self._lock:
            self._users += 1
            if self._users > 1:
                return
            self._tf_listener = TransformListener(self._tf, self)
            self._subscribers = [
                Subscriber(self, message_type, topic, qos_profile=qos_profile_sensor_data)
                for message_type, topic in (
                    (Image, COLOR_TOPIC), (Image, DEPTH_TOPIC), (CameraInfo, INFO_TOPIC))
            ]
            sync = ApproximateTimeSynchronizer(
                self._subscribers, queue_size=5, slop=self.get_parameter('sync_slop_s').value)
            sync.registerCallback(self._on_images)

    def release(self) -> None:
        """Stop receiving images once nobody uses them."""
        with self._lock:
            self._users -= 1
            if self._users > 0:
                return
            for subscriber in self._subscribers:
                self.destroy_subscription(subscriber.sub)
            self._subscribers = []
            self._tf_listener.unregister()
            self._tf_listener = None
        with self._arrived:
            self._newest = None

    def wait_frame(self, after: Time, timeout_s: float,
                   should_stop: Callable[[], bool] = lambda: False) -> RgbdFrame | None:
        """Return the newest frame taken later than ``after``; None if none comes."""
        def is_ready() -> bool:
            return self._newest is not None and Time.from_msg(
                self._newest[0].header.stamp) > after

        with self._arrived:
            while not is_ready():
                if timeout_s <= 0.0 or should_stop():
                    return None
                self._arrived.wait(_POLL_S)
                timeout_s -= _POLL_S
            images = self._newest
        return to_frame(*images)

    def camera_pose(self, frame: RgbdFrame, target_frame: str) -> np.ndarray | None:
        """Return the 4x4 transform from the camera to ``target_frame`` when it saw the frame."""
        timeout = Duration(seconds=self.get_parameter('tf_timeout_s').value)
        try:
            transform = self._tf.lookup_transform(
                target_frame, frame.frame_id, frame.stamp, timeout).transform
        except TransformException as error:
            self.get_logger().warning(f'no camera pose: {error}', throttle_duration_sec=5.0)
            return None
        return to_matrix(transform)

    def _on_images(self, color: Image, depth: Image, info: CameraInfo) -> None:
        with self._arrived:
            self._newest = (color, depth, info)
            self._arrived.notify_all()


def to_frame(color: Image, depth: Image, info: CameraInfo) -> RgbdFrame:
    """Turn the messages of one picture into arrays; ValueError if it cannot read them."""
    fx, _, cx, _, fy, cy, *_ = info.k
    return RgbdFrame(
        stamp=Time.from_msg(color.header.stamp), frame_id=color.header.frame_id,
        color=_color_array(color), depth=_depth_array(depth),
        intrinsics=Intrinsics(fx, fy, cx, cy))


def _color_array(image: Image) -> np.ndarray:
    if image.encoding not in ('rgb8', 'bgr8'):
        raise ValueError(f'unknown color encoding: {image.encoding}')
    rows = np.frombuffer(image.data, np.uint8).reshape(image.height, image.step)
    pixels = rows[:, :image.width * 3].reshape(image.height, image.width, 3)
    return pixels if image.encoding == 'rgb8' else pixels[:, :, ::-1]


def _depth_array(image: Image) -> np.ndarray:
    match image.encoding:
        case '32FC1':  # metres
            dtype, metres_per_unit = np.float32, 1.0
        case '16UC1' | 'mono16':  # millimetres, as most real cameras
            dtype, metres_per_unit = np.uint16, 0.001
        case _:
            raise ValueError(f'unknown depth encoding: {image.encoding}')
    rows = np.frombuffer(image.data, np.uint8).reshape(image.height, image.step)
    pixels = rows[:, :image.width * np.dtype(dtype).itemsize]
    return np.ascontiguousarray(pixels).view(dtype) * np.float32(metres_per_unit)


def to_matrix(transform) -> np.ndarray:
    """Return a geometry_msgs/Transform as a 4x4 matrix."""
    q, t = transform.rotation, transform.translation
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w), t.x],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w), t.y],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y), t.z],
        [0.0, 0.0, 0.0, 1.0],
    ])
