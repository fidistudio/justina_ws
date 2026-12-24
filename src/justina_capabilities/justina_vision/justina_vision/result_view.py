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

"""The picture that shows what a Skill saw and what it chose."""

from collections.abc import Iterable
from dataclasses import dataclass

import cv2
from justina_vision.rgbd_source import RgbdFrame
import numpy as np
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import CompressedImage

RESULT_TOPIC = 'result_image/compressed'
_LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)

# Colors in RGB, line widths and text for an image 640 pixels wide.
_CHOSEN_COLOR, _CHOSEN_WIDTH = (0, 220, 0), 3
_OTHER_COLOR, _OTHER_WIDTH = (190, 190, 190), 2
_TEXT_COLOR = (0, 0, 0)
_FONT, _FONT_SCALE = cv2.FONT_HERSHEY_SIMPLEX, 0.5


@dataclass(frozen=True, slots=True)
class Mark:
    """One box to draw, with its text."""

    text: str
    box: tuple[float, float, float, float]  # left, top, right, bottom
    is_chosen: bool = False


class ResultView:
    """
    Publishes one picture per result, for RViz and the screen of the robot.

    Every Skill of the process shares it, so the topic always has the last
    result, whoever it came from. The topic is latched: a screen that connects
    later still gets it. JPEG, because that screen is on the other side of the
    network.
    """

    def __init__(self, node: Node) -> None:
        self._publisher = node.create_publisher(CompressedImage, RESULT_TOPIC, _LATCHED)

    def show(self, frame: RgbdFrame, marks: Iterable[Mark]) -> None:
        """Publish the whole image of ``frame`` with the marks on it."""
        picture = draw(frame.color, marks)
        _, jpeg = cv2.imencode('.jpg', cv2.cvtColor(picture, cv2.COLOR_RGB2BGR))
        message = CompressedImage(format='jpeg', data=jpeg.tobytes())
        message.header.stamp = frame.stamp.to_msg()
        message.header.frame_id = frame.frame_id
        self._publisher.publish(message)


def draw(image: np.ndarray, marks: Iterable[Mark]) -> np.ndarray:
    """Return a copy of an RGB image with the marks, the chosen ones on top."""
    picture = np.ascontiguousarray(image).copy()
    scale = picture.shape[1] / 640
    for mark in sorted(marks, key=lambda mark: mark.is_chosen):
        color, width = ((_CHOSEN_COLOR, _CHOSEN_WIDTH) if mark.is_chosen
                        else (_OTHER_COLOR, _OTHER_WIDTH))
        left, top, right, bottom = map(round, mark.box)
        cv2.rectangle(picture, (left, top), (right, bottom), color, max(1, round(width * scale)))
        _draw_label(picture, mark.text, left, top, color, _FONT_SCALE * scale)
    return picture


def _draw_label(picture: np.ndarray, text: str, left: int, bottom: int,
                color: tuple[int, int, int], font_scale: float) -> None:
    """Write on a filled box over (left, bottom), moved inside the image if needed."""
    (width, height), baseline = cv2.getTextSize(text, _FONT, font_scale, 1)
    height += 2 * baseline
    left = max(0, min(left, picture.shape[1] - width))
    bottom = max(height, bottom)
    cv2.rectangle(picture, (left, bottom - height), (left + width, bottom), color, cv2.FILLED)
    cv2.putText(picture, text, (left, bottom - baseline), _FONT, font_scale, _TEXT_COLOR, 1,
                cv2.LINE_AA)
