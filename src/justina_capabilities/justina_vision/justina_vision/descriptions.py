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

"""What a person looks like, in words: only what simple rules can tell for sure."""

from collections.abc import Mapping

import cv2
from justina_interfaces.msg import Person
from justina_vision.attributes import dominant_color
from justina_vision.body3d import FACE
from justina_vision.pose_estimator import BodyPose, Keypoint
import numpy as np

# The corners of each garment in the image, in order around it.
CLOTHES = {
    'shirt_color': (Keypoint.LEFT_SHOULDER, Keypoint.RIGHT_SHOULDER,
                    Keypoint.RIGHT_HIP, Keypoint.LEFT_HIP),
    'trousers_color': (Keypoint.LEFT_HIP, Keypoint.RIGHT_HIP,
                       Keypoint.RIGHT_KNEE, Keypoint.LEFT_KNEE),
}
_MIN_CONFIDENCE = 0.5
_FACE_TO_TOP = 0.12  # metres from the eyes and ears to the top of the head


def clothes_colors(image: np.ndarray, pose: BodyPose) -> dict[str, str]:
    """Return the color of each garment of CLOTHES whose corners are all visible."""
    colors = {}
    for garment, corners in CLOTHES.items():
        if pose.confidence[list(corners)].min() < _MIN_CONFIDENCE:
            continue
        mask = np.zeros(image.shape[:2], np.uint8)
        cv2.fillConvexPoly(mask, pose.pixels[list(corners)].round().astype(np.int32), 1)
        pixels = image[mask.astype(bool)]
        if len(pixels):
            colors[garment] = dominant_color(pixels)
    return colors


def describe(clothes: Mapping[str, str], person: Person) -> str:
    """Say it after a name: "wearing a red shirt and blue trousers, sitting"."""
    garments = []
    if 'shirt_color' in clothes:
        color = clothes['shirt_color']
        garments.append(f'{"an" if color[0] in "aeiou" else "a"} {color} shirt')
    if 'trousers_color' in clothes:
        garments.append(f'{clothes["trousers_color"]} trousers')
    parts = [f'wearing {" and ".join(garments)}'] if garments else []
    if person.posture == Person.POSTURE_SITTING:
        parts.append('sitting')
    elif (person.posture == Person.POSTURE_STANDING
          and any(person.keypoints[i].score > 0.0 for i in FACE)):
        parts.append(f'about {person.head.z + _FACE_TO_TOP:.1f} meters tall')
    return ', '.join(parts)
