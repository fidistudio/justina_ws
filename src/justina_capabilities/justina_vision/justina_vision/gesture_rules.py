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

"""Rules that read the posture and the gesture of a person from the keypoints."""

from collections import deque
import enum
import math

from justina_vision.body3d import Body3D
from justina_vision.pose_estimator import Keypoint as Kp
import numpy as np


class Posture(enum.Enum):
    """How the person is; UNKNOWN when the legs or the trunk are hidden."""

    UNKNOWN = enum.auto()
    STANDING = enum.auto()
    SITTING = enum.auto()
    LYING = enum.auto()


class Gesture(enum.Enum):
    """What the person does with the arms; left and right are those of the person."""

    NONE = enum.auto()
    WAVING = enum.auto()
    RAISING_LEFT_ARM = enum.auto()
    RAISING_RIGHT_ARM = enum.auto()
    POINTING_LEFT = enum.auto()
    POINTING_RIGHT = enum.auto()


_LYING_TRUNK = math.radians(60)  # from the vertical
_LOW_HEAD_HEIGHT = 0.9  # metres; lower than somebody on a chair
_SITTING_THIGH = math.radians(45)  # from the vertical
_STANDING_HEAD_HEIGHT = 1.45  # metres; higher than somebody on a chair

_STRAIGHT_ELBOW = math.radians(145)
_POINTING_ARM = (math.radians(40), math.radians(120))  # from hanging down

_ARMS = (
    (Kp.LEFT_SHOULDER, Kp.LEFT_ELBOW, Kp.LEFT_WRIST,
     Gesture.RAISING_LEFT_ARM, Gesture.POINTING_LEFT),
    (Kp.RIGHT_SHOULDER, Kp.RIGHT_ELBOW, Kp.RIGHT_WRIST,
     Gesture.RAISING_RIGHT_ARM, Gesture.POINTING_RIGHT),
)


def read_posture(body: Body3D) -> Posture:
    """Tell whether the person is standing, sitting or lying."""
    trunk = (body.middle(Kp.LEFT_SHOULDER, Kp.RIGHT_SHOULDER)
             - body.middle(Kp.LEFT_HIP, Kp.RIGHT_HIP))
    if body.head[2] < _LOW_HEAD_HEIGHT:
        # Without the trunk, the thighs alone may be those of somebody lying.
        return Posture.LYING if _tilt(trunk) > _LYING_TRUNK else Posture.UNKNOWN
    if body.head[2] > _STANDING_HEAD_HEIGHT:
        return Posture.STANDING  # even if a table hides the legs
    thighs = [_tilt(body.points[hip] - body.points[knee])
              for hip, knee in ((Kp.LEFT_HIP, Kp.LEFT_KNEE), (Kp.RIGHT_HIP, Kp.RIGHT_KNEE))]
    seen = [tilt for tilt in thighs if not math.isnan(tilt)]
    if seen:
        return Posture.SITTING if max(seen) > _SITTING_THIGH else Posture.STANDING
    return Posture.UNKNOWN


def read_arms(body: Body3D) -> Gesture:
    """Tell whether an arm is raised or points at something; see WaveDetector for waving."""
    pointing = Gesture.NONE
    if body.head[2] < _LOW_HEAD_HEIGHT:
        return pointing  # the arms of somebody lying are level, but do not point
    for shoulder, elbow, wrist, raising, pointing_side in _ARMS:
        upper = body.points[elbow] - body.points[shoulder]
        lower = body.points[wrist] - body.points[elbow]
        # Comparisons with NaN are false: an arm that is not seen does nothing.
        if lower[2] > 0.0 and body.points[wrist][2] > body.head[2]:
            return raising
        lift = math.pi - _tilt(body.points[wrist] - body.points[shoulder])
        if (math.pi - _angle(upper, lower) > _STRAIGHT_ELBOW
                and _POINTING_ARM[0] < lift < _POINTING_ARM[1]):
            pointing = pointing_side
    return pointing


class WaveDetector:
    """
    Tells whether a person waves, from the last moments of the forearms.

    A hand waves when it goes from side to side over its elbow and its
    shoulder, without coming down: that tells it from a throw or a punch. It
    needs several images per second: with the detector on the CPU, a wave may
    look like a raised arm.
    """

    _WINDOW_S = 2.0
    _MIN_SWING = 0.08  # metres between the ends of a swing
    _MIN_TURNS = 2

    def __init__(self) -> None:
        self._swings: dict[Kp, deque[tuple[float, float]]] = {
            Kp.LEFT_WRIST: deque(), Kp.RIGHT_WRIST: deque()}

    def update(self, time_s: float, body: Body3D) -> bool:
        """Add what was seen at ``time_s`` and tell whether the person is waving."""
        sideways = body.points[Kp.LEFT_SHOULDER] - body.points[Kp.RIGHT_SHOULDER]
        sideways = sideways / np.linalg.norm(sideways)
        for shoulder, elbow, wrist, *_ in _ARMS:
            forearm = body.points[wrist] - body.points[elbow]
            height = min(forearm[2], body.points[wrist][2] - body.points[shoulder][2])
            position = float(forearm @ sideways)
            swing = self._swings[wrist]
            # Comparisons with NaN are false: a hand that is lost for a moment changes nothing.
            if height <= 0.0:
                swing.clear()
            elif not math.isnan(position):
                swing.append((time_s, position))
            while swing and time_s - swing[0][0] > self._WINDOW_S:
                swing.popleft()
        return any(self._turns(swing) >= self._MIN_TURNS for swing in self._swings.values())

    def _turns(self, swing: deque[tuple[float, float]]) -> int:
        """Count the changes of direction, without those smaller than a swing."""
        turns, direction = 0, 0
        end = None
        for _, position in swing:
            if end is None:
                end = position
            elif (position - end) * direction > 0:
                end = position  # still going the same way
            elif abs(position - end) >= self._MIN_SWING:
                turns += direction != 0
                direction = 1 if position > end else -1
                end = position
        return turns


def _angle(a: np.ndarray, b: np.ndarray) -> float:
    norms = float(np.linalg.norm(a) * np.linalg.norm(b))
    if not norms:  # NaN goes on, as "not seen"
        return math.nan
    return math.acos(np.clip(a @ b / norms, -1.0, 1.0))


def _tilt(vector: np.ndarray) -> float:
    """Return the angle from pointing up; NaN if an end was not seen."""
    return _angle(vector, np.array([0.0, 0.0, 1.0]))
