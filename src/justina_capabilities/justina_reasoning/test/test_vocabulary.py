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

"""How a spoken name becomes an id of the knowledge base."""

from justina_reasoning.vocabulary import find_entity, normalize
import pytest


@pytest.mark.parametrize(('spoken', 'expected'), [
    ('The White_Table!', 'white table'), ('a coke', 'coke'), ('theatre', 'theatre'), ('', '')])
def test_normalize(spoken, expected):
    assert normalize(spoken) == expected


@pytest.mark.parametrize(('spoken', 'expected'), [
    ('white_table', 'white_table'),  # the id
    ('The refrigerator', 'fridge'),  # an alias
    ('frige', 'fridge'),  # almost
    ('kitchen table', None),  # contains 'table', but it is another place
    ('bathroom', None),
    ('', None)])
def test_find_entity(vocabulary, spoken, expected):
    assert find_entity(spoken, vocabulary['location'], 0.85) == expected
