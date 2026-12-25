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

"""Give each person a number that stays the same while the robot looks around."""

from collections.abc import Sequence
from dataclasses import dataclass, field

from justina_vision.gesture_rules import WaveDetector
import numpy as np

_BASE_DISTANCE = 0.5  # metres that the torso may seem to jump between two images
_MAX_SPEED = 1.5  # m/s, a person who walks fast


@dataclass(slots=True, eq=False)
class Track:
    """A person that was seen and may be seen again."""

    track_id: int
    position: np.ndarray  # x and y in the map
    last_seen: float  # seconds
    person_id: str = ''  # who it is in the knowledge base, once recognized
    id_score: float = 0.0
    wave: WaveDetector = field(default_factory=WaveDetector)


class PersonTracker:
    """
    Matches the people of each image with those of the previous ones.

    It compares positions in the map and not in the image: when the head
    turns, the whole image moves but nobody moves in the map.
    """

    def __init__(self, forget_s: float) -> None:
        self._forget_s = forget_s
        self._tracks: list[Track] = []
        self._next_id = 1  # 0 means "no person" in the goals

    def update(self, time_s: float, positions: Sequence[np.ndarray]) -> list[Track]:
        """Return the track of each position (x, y), in the same order."""
        self._tracks = [track for track in self._tracks
                        if time_s - track.last_seen <= self._forget_s]
        pairs = sorted(
            ((float(np.linalg.norm(position - track.position)), i, track)
             for i, position in enumerate(positions) for track in self._tracks),
            key=lambda pair: pair[0])
        matched: dict[int, Track] = {}
        for distance, i, track in pairs:  # the closest pairs first
            reach = _BASE_DISTANCE + _MAX_SPEED * (time_s - track.last_seen)
            if distance <= reach and i not in matched and track not in matched.values():
                matched[i] = track
        for i, position in enumerate(positions):
            if i not in matched:
                matched[i] = self._start_track(position)
            matched[i].position = position
            matched[i].last_seen = time_s
        return [matched[i] for i in range(len(positions))]

    def _start_track(self, position: np.ndarray) -> Track:
        track = Track(self._next_id, position, 0.0)
        self._next_id += 1
        self._tracks.append(track)
        return track
