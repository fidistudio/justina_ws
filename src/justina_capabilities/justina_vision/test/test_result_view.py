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

from justina_vision.result_view import draw, Mark
import numpy as np

GREEN = [0, 220, 0]


def test_the_chosen_object_stands_out():
    image = np.zeros((480, 640, 3), np.uint8)
    picture = draw(image, [Mark('coke 90%', (100.0, 100.0, 200.0, 300.0), True),
                           Mark('chips 60%', (200.0, 100.0, 300.0, 300.0))])
    assert picture[200, 100].tolist() == GREEN
    assert picture[200, 200].tolist() == GREEN  # on top of its neighbor
    assert picture[200, 300].tolist() == [190, 190, 190]
    assert not image.any()  # the original stays as it was


def test_a_label_at_the_border_stays_inside():
    picture = draw(np.zeros((480, 640, 3), np.uint8), [Mark('coke 90%', (620, 0, 640, 60), True)])
    assert (picture[:10, 580:620] == GREEN).all(axis=-1).any()
