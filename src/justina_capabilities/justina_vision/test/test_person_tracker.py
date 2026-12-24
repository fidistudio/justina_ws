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

from justina_vision.person_tracker import PersonTracker
import numpy as np


def ids(tracker, time_s, *positions):
    return [track.track_id for track in tracker.update(time_s, [np.array(p) for p in positions])]


def test_people_keep_their_number_in_any_order():
    tracker = PersonTracker(forget_s=3.0)
    assert ids(tracker, 0.0, (1.0, 0.0), (1.0, 2.0)) == [1, 2]
    assert ids(tracker, 0.1, (1.1, 2.0), (1.0, 0.1)) == [2, 1]


def test_somebody_who_walks_keeps_the_number():
    tracker = PersonTracker(forget_s=3.0)
    assert {ids(tracker, step / 5, (step * 0.3, 0.0))[0] for step in range(20)} == {1}


def test_somebody_new_gets_a_new_number():
    tracker = PersonTracker(forget_s=3.0)
    ids(tracker, 0.0, (0.0, 0.0))
    assert ids(tracker, 0.1, (0.0, 0.0), (0.0, 1.0)) == [1, 2]
    assert ids(tracker, 0.2, (5.0, 0.0)) == [3]


def test_a_number_survives_a_short_absence_only():
    tracker = PersonTracker(forget_s=3.0)
    ids(tracker, 0.0, (0.0, 0.0))
    assert ids(tracker, 1.0) == []
    assert ids(tracker, 2.0, (0.3, 0.0)) == [1]
    assert ids(tracker, 6.0, (0.3, 0.0)) == [2]
