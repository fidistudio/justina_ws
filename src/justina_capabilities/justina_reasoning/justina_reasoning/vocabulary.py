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


@dataclass(frozen=True, slots=True)
class Entity:
    """One entity and the ways to say it; the first name is the one to use."""

    entity_id: str
    names: tuple[str, ...]


# The entities of each argument kind of the TaskCatalog: 'location' and 'object'.
Vocabulary = Mapping[str, tuple[Entity, ...]]


def normalize(text: str) -> str:
    """Lower case, no punctuation nor article: 'The White_Table!' -> 'white table'."""
    text = ' '.join(_NOT_A_LETTER.sub(' ', text.lower()).split())
    return _ARTICLE.sub('', text)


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
