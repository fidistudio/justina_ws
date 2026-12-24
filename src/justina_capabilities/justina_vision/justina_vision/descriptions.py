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

from collections import Counter
from collections.abc import Mapping
from dataclasses import dataclass, field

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
_FOREARMS = ((Keypoint.LEFT_ELBOW, Keypoint.LEFT_WRIST),
             (Keypoint.RIGHT_ELBOW, Keypoint.RIGHT_WRIST))
_MIN_CONFIDENCE = 0.5
_MIN_VOTES = 3  # images of each garment
_FACE_TO_TOP = 0.12  # metres from the eyes and ears to the top of the head


def clothes_colors(image: np.ndarray, pose: BodyPose) -> dict[str, str]:
    """Return the color of each garment of CLOTHES whose corners are all visible."""
    colors = {}
    skin = _forearms(image.shape[:2], pose)
    for garment, corners in CLOTHES.items():
        if pose.confidence[list(corners)].min() < _MIN_CONFIDENCE:
            continue
        mask = np.zeros(image.shape[:2], np.uint8)
        cv2.fillConvexPoly(mask, pose.pixels[list(corners)].round().astype(np.int32), 1)
        pixels = image[mask.astype(bool) & ~skin]
        if len(pixels):
            colors[garment] = dominant_color(pixels)
    return colors


def _forearms(shape: tuple[int, int], pose: BodyPose) -> np.ndarray:
    """Mark the forearms and the hands, which hang in front of the clothes."""
    mask = np.zeros(shape, np.uint8)
    for corners in _FOREARMS:
        if pose.confidence[list(corners)].min() < _MIN_CONFIDENCE:
            continue
        elbow, wrist = pose.pixels[list(corners)]
        fingers = wrist + 0.7 * (wrist - elbow)
        width = max(1, round(0.5 * float(np.linalg.norm(wrist - elbow))))
        cv2.line(mask, elbow.round().astype(int).tolist(),
                 fingers.round().astype(int).tolist(), 1, width)
    return mask.astype(bool)


@dataclass
class Description:
    """What has been seen of a person so far: one image rarely shows all of it."""

    colors: dict[str, Counter[str]] = field(
        default_factory=lambda: {garment: Counter() for garment in CLOTHES})
    is_sitting: bool = False
    height: float | None = None  # metres; of somebody who stands

    def add(self, clothes: Mapping[str, str], person: Person) -> None:
        """Take what is clear in one more image."""
        for garment, color in clothes.items():
            self.colors[garment][color] += 1
        if person.posture != Person.POSTURE_UNKNOWN:
            self.is_sitting = person.posture == Person.POSTURE_SITTING
        if (person.posture == Person.POSTURE_STANDING
                and any(person.keypoints[i].score > 0.0 for i in FACE)):
            self.height = person.head.z + _FACE_TO_TOP

    @property
    def is_complete(self) -> bool:
        return (all(votes.total() >= _MIN_VOTES for votes in self.colors.values())
                and (self.is_sitting or self.height is not None))

    def __str__(self) -> str:
        """Say it after a name: "wearing a red shirt and blue trousers, sitting"."""
        # One image may be blurred or badly lit, so the most seen color wins.
        clothes = {garment: votes.most_common(1)[0][0]
                   for garment, votes in self.colors.items() if votes}
        garments = []
        if color := clothes.get('shirt_color'):
            garments.append(f'{"an" if color[0] in "aeiou" else "a"} {color} shirt')
        if color := clothes.get('trousers_color'):
            garments.append(f'{color} trousers')
        parts = [f'wearing {" and ".join(garments)}'] if garments else []
        if self.is_sitting:
            parts.append('sitting')
        elif self.height is not None:
            parts.append(f'about {self.height:.1f} meters tall')
        return ', '.join(parts)
