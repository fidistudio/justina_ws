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

from functools import partial
import math

from justina_vision import gesture_rules
from justina_vision.gesture_rules import Gesture, Posture, WaveDetector
import numpy as np
from people import body, from_points, NOT_SEEN, standing_points
import pytest

read_posture = partial(gesture_rules.read_posture, low_head=0.9, standing_head=1.45)
read_arms = partial(gesture_rules.read_arms, low_head=0.9)


def turned(points, about, angle):
    """Turn the points about a horizontal axis through the origin."""
    c, s = math.cos(angle), math.sin(angle)
    matrix = {'x': [[1, 0, 0], [0, c, -s], [0, s, c]],
              'y': [[c, 0, s], [0, 1, 0], [-s, 0, c]]}[about]
    return points @ np.array(matrix).T


def test_standing():
    assert read_posture(body()) is Posture.STANDING


def test_sitting():
    level_thighs = body(left_knee=(0.45, 0.12, 0.95), right_knee=(0.45, -0.12, 0.95))
    assert read_posture(from_points(level_thighs.points - (0.0, 0.0, 0.45))) is Posture.SITTING


def test_a_high_head_is_standing_whatever_the_knees_look_like():
    behind_a_table = body(left_knee=(0.45, 0.12, 0.95), right_knee=(0.45, -0.12, 0.95))
    assert read_posture(behind_a_table) is Posture.STANDING


@pytest.mark.parametrize('about', ['x', 'y'])
def test_lying_on_any_side(about):
    points = turned(standing_points(), about, math.pi / 2) + (0.0, 0.0, 0.4)
    assert read_posture(from_points(points)) is Posture.LYING
    assert read_arms(from_points(points)) is Gesture.NONE


def test_level_thighs_on_the_floor_are_not_a_chair():
    points = turned(standing_points(), 'y', math.pi / 2) + (0.0, 0.0, 0.4)
    points[5:11] = NOT_SEEN
    assert read_posture(from_points(points)) is Posture.UNKNOWN


def test_bending_over_is_not_lying():
    points = standing_points()
    points[:11] = turned(points[:11] - (0, 0, 0.95), 'y', math.radians(80)) + (0, 0, 0.95)
    assert read_posture(from_points(points)) is Posture.STANDING


def test_behind_a_table_the_height_tells():
    hidden = {'left_knee': NOT_SEEN, 'right_knee': NOT_SEEN}
    assert read_posture(body(**hidden)) is Posture.STANDING
    low = body(**hidden).points - (0.0, 0.0, 0.4)
    assert read_posture(from_points(low)) is Posture.UNKNOWN


@pytest.mark.parametrize('moved, expected', [
    ({}, Gesture.NONE),
    ({'left_elbow': (0, 0.3, 1.6), 'left_wrist': (0, 0.3, 1.85)}, Gesture.RAISING_LEFT_ARM),
    ({'right_elbow': (0, -0.3, 1.6), 'right_wrist': (0, -0.3, 1.85)},
     Gesture.RAISING_RIGHT_ARM),
    ({'left_elbow': (0.3, 0.2, 1.4), 'left_wrist': (0.55, 0.2, 1.4)}, Gesture.POINTING_LEFT),
    ({'right_elbow': (0.2, -0.4, 1.3), 'right_wrist': (0.35, -0.55, 1.2)},
     Gesture.POINTING_RIGHT),
    # Holding a cup: the elbow is bent.
    ({'right_elbow': (0, -0.25, 1.1), 'right_wrist': (0.25, -0.2, 1.15)}, Gesture.NONE),
    ({'left_wrist': NOT_SEEN, 'right_shoulder': NOT_SEEN}, Gesture.NONE),
])
def test_arms(moved, expected):
    assert read_arms(body(**moved)) is expected


def waves(swing, seconds=3.0, rate=10.0):
    """Tell what the detector says of a raised forearm that swings once per second."""
    detector = WaveDetector()
    answers = []
    for step in range(int(seconds * rate)):
        time_s = step / rate
        side = -0.3 + swing * math.sin(2 * math.pi * time_s)
        answers.append(detector.update(
            time_s, body(right_elbow=(0, -0.3, 1.3), right_wrist=(0.1, side, 1.55))))
    return answers


def test_a_hand_that_swings_is_waving():
    assert waves(swing=0.12)[-1]


def test_a_still_hand_is_not_waving():
    assert not any(waves(swing=0.02))


def test_the_wave_ends_with_the_hand_down():
    detector = WaveDetector()
    for step in range(20):
        side = -0.3 + 0.12 * math.sin(step * 0.6)
        detector.update(step / 10, body(right_elbow=(0, -0.3, 1.3),
                                        right_wrist=(0.1, side, 1.55)))
    assert not detector.update(5.0, body())


def test_a_hand_that_comes_down_each_time_is_not_waving():
    detector = WaveDetector()
    for step in range(30):
        phase = 2 * math.pi * step / 10  # one throw per second
        hand = (0.1, -0.3 + 0.2 * math.sin(phase), 1.4 + 0.3 * math.cos(phase))
        assert not detector.update(
            step / 10, body(right_elbow=(0, -0.3, 1.2), right_wrist=hand))
