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

"""The words that describe a person."""

from justina_interfaces.msg import Keypoint3D, Person
from justina_vision.descriptions import clothes_colors, describe
from justina_vision.pose_estimator import BodyPose, Keypoint as Kp
import numpy as np
import pytest


def standing_person() -> BodyPose:
    pixels = np.zeros((len(Kp), 2))
    for keypoint, position in {
            Kp.LEFT_SHOULDER: (60, 20), Kp.RIGHT_SHOULDER: (40, 20),
            Kp.LEFT_HIP: (57, 50), Kp.RIGHT_HIP: (43, 50),
            Kp.LEFT_KNEE: (57, 80), Kp.RIGHT_KNEE: (43, 80)}.items():
        pixels[keypoint] = position
    return BodyPose(0.9, (40, 0, 60, 100), pixels, np.ones(len(Kp)))


def picture() -> np.ndarray:
    image = np.full((100, 100, 3), 255, np.uint8)
    image[:50] = (200, 0, 0)
    image[50:] = (0, 0, 200)
    return image


def test_the_color_of_each_garment():
    assert clothes_colors(picture(), standing_person()) == {
        'shirt_color': 'red', 'trousers_color': 'blue'}


def test_says_nothing_of_hidden_legs():
    pose = standing_person()
    pose.confidence[Kp.LEFT_KNEE] = 0.1
    assert clothes_colors(picture(), pose) == {'shirt_color': 'red'}


@pytest.mark.parametrize('clothes, posture, expected', [
    ({'shirt_color': 'red', 'trousers_color': 'blue'}, Person.POSTURE_STANDING,
     'wearing a red shirt and blue trousers, about 1.7 meters tall'),
    ({'shirt_color': 'orange'}, Person.POSTURE_SITTING, 'wearing an orange shirt, sitting'),
    ({}, Person.POSTURE_UNKNOWN, ''),
])
def test_describe(clothes, posture, expected):
    person = Person(posture=posture, keypoints=[Keypoint3D(score=0.9)] * len(Kp))
    person.head.z = 1.58
    assert describe(clothes, person) == expected


def test_says_no_height_without_seeing_the_face():
    person = Person(posture=Person.POSTURE_STANDING, keypoints=[Keypoint3D()] * len(Kp))
    assert describe({'shirt_color': 'red'}, person) == 'wearing a red shirt'
