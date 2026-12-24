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

"""Camera messages into arrays, whatever the driver sends."""

from geometry_msgs.msg import Transform
from justina_vision.rgbd_source import to_frame, to_matrix
import numpy as np
import pytest
from sensor_msgs.msg import CameraInfo, Image

HEIGHT, WIDTH = 4, 6


def image(encoding, pixels, padding=0):
    """Return an Image whose rows end with some unused bytes."""
    rows = pixels.reshape(HEIGHT, -1).view(np.uint8)
    rows = np.hstack((rows, np.zeros((HEIGHT, padding), np.uint8)))
    message = Image(height=HEIGHT, width=WIDTH, encoding=encoding, step=rows.shape[1],
                    data=rows.tobytes())
    message.header.frame_id = 'camera'
    return message


COLOR = np.arange(HEIGHT * WIDTH * 3, dtype=np.uint8).reshape(HEIGHT, WIDTH, 3)
METRES = np.linspace(0.5, 3.0, HEIGHT * WIDTH, dtype=np.float32).reshape(HEIGHT, WIDTH)
INFO = CameraInfo(k=[577.0, 0.0, 320.0, 0.0, 578.0, 240.0, 0.0, 0.0, 1.0])


def test_metres_and_rgb_go_through():
    frame = to_frame(image('rgb8', COLOR, padding=2), image('32FC1', METRES, padding=8), INFO)
    assert np.array_equal(frame.color, COLOR)
    assert np.array_equal(frame.depth, METRES)
    assert frame.frame_id == 'camera'
    assert (frame.intrinsics.fx, frame.intrinsics.fy) == (577.0, 578.0)
    assert (frame.intrinsics.cx, frame.intrinsics.cy) == (320.0, 240.0)


def test_millimetres_and_bgr_are_converted():
    millimetres = (METRES * 1000).astype(np.uint16)
    frame = to_frame(image('bgr8', COLOR), image('16UC1', millimetres), INFO)
    assert np.array_equal(frame.color, COLOR[:, :, ::-1])
    assert frame.depth == pytest.approx(METRES, abs=0.001)


def test_other_encodings_are_an_error():
    with pytest.raises(ValueError):
        to_frame(image('mono8', COLOR), image('32FC1', METRES), INFO)


def test_to_matrix_turns_a_quarter_about_z():
    transform = Transform()
    transform.translation.x = 1.0
    transform.rotation.z = transform.rotation.w = np.sqrt(0.5)
    assert to_matrix(transform) @ [1.0, 0.0, 0.0, 1.0] == pytest.approx([1.0, 1.0, 0.0, 1.0])
