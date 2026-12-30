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

"""The names of the knowledge base, and how to find the entity somebody named."""

from collections.abc import Iterable, Mapping
from dataclasses import dataclass
import re

from rapidfuzz import fuzz

_NOT_A_LETTER = re.compile(r"[^a-z0-9' ]+")
_ARTICLE = re.compile(r'^(the|a|an|some) ')
_ANYBODY = re.compile(  # words that do not tell one person from another
    r'\b(the|a|an|me|persons?|people|men|man|women|woman|guests?|somebody|someone|anybody|anyone'
    r'|who|that|is|are|their|his|her)\b')
_COLORS = ('red', 'orange', 'yellow', 'green', 'blue', 'purple', 'pink', 'black', 'gray', 'white')
_CLOTHES = ('shirt', 't shirt', 'sweater', 'blouse', 'jacket', 'coat')


@dataclass(frozen=True, slots=True)
class Entity:
    """One entity and the ways to say it; the first name is the one to use."""

    entity_id: str
    names: tuple[str, ...]


# The entities of each argument kind of the TaskCatalog: 'location' and 'object'.
Vocabulary = Mapping[str, tuple[Entity, ...]]


# What PerceivePeople can tell of a person. NextPerson (justina_bt_nodes) compares a person
# with these ids, and Justina says them after 'the person'.
DESCRIPTIONS = (
    Entity('waving', ('waving',)),
    Entity('raising_the_left_arm', ('raising the left arm', 'raising left arm')),
    Entity('raising_the_right_arm', ('raising the right arm', 'raising right arm')),
    Entity('pointing_to_the_left', ('pointing to the left', 'pointing left')),
    Entity('pointing_to_the_right', ('pointing to the right', 'pointing right')),
    Entity('standing', ('standing', 'standing up')),
    Entity('sitting', ('sitting', 'sitting down', 'seated')),
    Entity('lying_down', ('lying down', 'lying')),
    *(Entity(f'wearing_{color}', (
        f'wearing {color}', f'in {color}',
        *(f'{verb}{color} {garment}' for garment in _CLOTHES
          for verb in ('', 'in ', 'with ', 'wearing '))))
      for color in _COLORS))


# The kinds whose words do not come from the knowledge base. It compares two objects by these
# ids (/knowledge/compare_objects), and the tree of DescribePerson finds out these traits.
FIXED_WORDS: Vocabulary = {
    'comparison': (
        Entity('biggest', ('biggest', 'largest')), Entity('smallest', ('smallest',)),
        Entity('thinnest', ('thinnest',)), Entity('heaviest', ('heaviest',)),
        Entity('lightest', ('lightest',))),
    'trait': (
        Entity('name', ('name',)), Entity('pose', ('pose', 'posture')),
        Entity('gesture', ('gesture',)))}


def normalize(text: str) -> str:
    """Lower case, no punctuation nor article: 'The White_Table!' -> 'white table'."""
    return _ARTICLE.sub('', plain_words(text))


def plain_words(text: str) -> str:
    """Lower case and no punctuation: 'What day is it?' -> 'what day is it'."""
    return ' '.join(_NOT_A_LETTER.sub(' ', text.lower()).split())


def describe_person(spoken: str) -> str:
    """Leave only what tells a person from another: 'the person who is waving' -> 'waving'."""
    return ' '.join(_ANYBODY.sub(' ', plain_words(spoken)).split())


def find_description(spoken: str) -> str | None:
    """
    Return the id of a description of a person, or None.

    It has to be the same: 'brown jacket' is very much like 'green jacket'.
    """
    words = describe_person(spoken)
    return next((entity.entity_id for entity in DESCRIPTIONS
                 if words in map(describe_person, entity.names)), None)


def find_entity(spoken: str, entities: Iterable[Entity], min_similarity: float) -> str | None:
    """
    Return the id of the entity with that name, or None.

    The whole name has to be alike, from 0 to 1, so that 'self' is the shelf
    but 'kitchen table' is not the table.
    """
    heard = normalize(spoken)
    best_id, best = None, min_similarity
    for entity in entities:
        for name in (entity.entity_id, *entity.names):
            similarity = fuzz.ratio(heard, normalize(name)) / 100.0
            if similarity == 1.0:
                return entity.entity_id
            if similarity >= best:
                best_id, best = entity.entity_id, similarity
    return best_id
