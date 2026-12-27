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

"""Which objects a query means, and the colors people see."""

from justina_vision.attributes import dominant_color, light_gains
from justina_vision.object_catalog import ObjectCatalog, ObjectEntry
import numpy as np
import pytest

WHITE_LIGHT = np.ones(3)
CLASSES = ('coke', 'orange_juice', 'chips')
CATALOG = ObjectCatalog({
    'coke': ObjectEntry(frozenset({'coke', 'coca cola'}), 'drinks'),
    'orange_juice': ObjectEntry(frozenset({'orange juice'}), 'drinks'),
    'chips': ObjectEntry(frozenset({'chips', 'crisps'}), 'snacks'),
})


@pytest.mark.parametrize('queries, expected', [
    ([], set(CLASSES)),
    (['coke'], {'coke'}),
    (['Coca Cola'], {'coke'}),
    (['orange juice'], {'orange_juice'}),
    (['drinks'], {'coke', 'orange_juice'}),
    (['coke', 'snacks'], {'coke', 'chips'}),
    (['red cup'], set()),
])
def test_queries(queries, expected):
    assert CATALOG.match(queries, CLASSES) == expected


def test_without_knowledge_only_ids_match():
    empty = ObjectCatalog()
    assert empty.match(['orange_juice'], CLASSES) == {'orange_juice'}
    assert empty.match(['drinks'], CLASSES) == set()
    assert empty.category('coke') == ''


@pytest.mark.parametrize('rgb, name', [
    ((200, 10, 10), 'red'), ((200, 10, 40), 'red'), ((240, 130, 10), 'orange'),
    ((230, 220, 20), 'yellow'), ((20, 160, 40), 'green'), ((20, 40, 200), 'blue'),
    ((250, 250, 250), 'white'), ((120, 120, 120), 'gray'), ((10, 10, 10), 'black'),
])
def test_plain_colors(rgb, name):
    assert dominant_color(np.full((50, 3), rgb, np.uint8), WHITE_LIGHT) == name


def test_a_white_print_does_not_hide_the_color_of_a_can():
    can = np.array([(200, 10, 10)] * 40 + [(250, 250, 250)] * 60, np.uint8)
    assert dominant_color(can, WHITE_LIGHT) == 'red'


@pytest.mark.parametrize('light', [(1.0, 1.0, 1.0), (1.0, 0.7, 0.45), (0.5, 0.7, 1.0)])
def test_the_color_of_the_light_does_not_change_the_name(light):
    image = np.full((40, 40, 3), 0.4) * light
    image[:10, :10] = np.multiply((0.8, 0.8, 0.8), light)  # a white cup
    image[:10, 10:20] = np.multiply((0.6, 0.02, 0.02), light)  # a red can
    image = (255.0 * image ** (1.0 / 2.2)).astype(np.uint8)
    gains = light_gains(image)
    assert dominant_color(image[:10, :10].reshape(-1, 3), gains) in ('white', 'gray')
    assert dominant_color(image[:10, 10:20].reshape(-1, 3), gains) == 'red'


def test_a_black_image_has_finite_gains():
    assert np.isfinite(light_gains(np.zeros((4, 4, 3), np.uint8))).all()
