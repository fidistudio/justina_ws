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


"""VocabularyMatcher: names inside sentences, near misses, yes and no."""

from justina_hri.vocabulary_matcher import (
    match_phrase, match_yes_no, normalize, VocabEntry, VocabularyMatcher)
import pytest

LOCATIONS = [
    VocabEntry('white_table', ('white table', 'table')),
    VocabEntry('fridge', ('fridge', 'refrigerator')),
    VocabEntry('entrance', ('entrance', 'door')),
]


@pytest.fixture
def matcher():
    matcher = VocabularyMatcher(threshold=0.75)
    matcher.update('locations', LOCATIONS)
    return matcher


def test_normalize_drops_case_and_punctuation():
    assert normalize('The White-Table, please!') == 'the white table please'


@pytest.mark.parametrize('heard, expected', [
    ('Go to the fridge, please.', 'fridge'),
    ('the refrigerator', 'fridge'),
    ('To the white table.', 'white_table'),
    ('the table', 'white_table'),
    ('Go to the frige', 'fridge'),  # Whisper's near miss
])
def test_finds_the_place_in_the_sentence(matcher, heard, expected):
    assert matcher.match(heard, 'locations').entity_id == expected


def test_a_name_inside_a_longer_one_is_not_that_one(matcher):
    matcher.update('drinks', [VocabEntry(name, (name,)) for name in ('tonic water', 'water')])
    assert matcher.match('Water.', 'drinks').entity_id == 'water'
    assert matcher.match('tonic water', 'drinks').entity_id == 'tonic water'


def test_unknown_words_or_kinds_do_not_match(matcher):
    assert matcher.match('the kitchen', 'locations') is None
    assert matcher.match('', 'locations') is None
    assert matcher.match('fridge', 'drinks') is None


def test_forget_drops_a_vocabulary(matcher):
    assert 'locations' in matcher
    matcher.forget(['locations', 'persons'])
    assert 'locations' not in matcher


def test_prompt_lists_every_name_with_the_display_names_last(matcher):
    matcher.update('drinks', [VocabEntry('coke', ('coke', 'cola'))])
    assert matcher.prompt(['locations', 'drinks', 'planets']) == (
        'table, refrigerator, door, cola, white table, fridge, entrance, coke')


@pytest.mark.parametrize('heard, expected', [
    ('Yes, please.', 'yes'),
    ('Nope', 'no'),
    ('yes no', None),
    ('maybe', None),
    ('That is not right.', None),
])
def test_yes_or_no(heard, expected):
    match = match_yes_no(heard, ('yes', 'right'), ('no', 'nope', 'not'))
    assert (match.entity_id if match else None) == expected


@pytest.mark.parametrize('heard, expected', [
    ('Justina!', 'justina'),
    ('Hey, Gustina, come here.', 'justina'),  # Whisper's near miss
    ('Excuse me.', 'excuse me'),
    ('just in a minute', None),
    ('Dustin and Tina are here.', None),
    ('Christina is in the kitchen.', None),
    ('', None),
])
def test_phrases_are_whole_words(heard, expected):
    match = match_phrase(heard, ['justina', 'excuse me'], threshold=0.8)
    assert (match.entity_id if match else None) == expected
