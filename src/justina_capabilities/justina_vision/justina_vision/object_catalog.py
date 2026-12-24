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

"""What the knowledge base says about the objects the detector can find."""

from collections.abc import Iterable, Mapping
from dataclasses import dataclass


@dataclass(frozen=True, slots=True)
class ObjectEntry:
    """One object of the arena: the names people give it and its category."""

    names: frozenset[str]
    category: str


class ObjectCatalog:
    """Finds which objects a query means: an id, a name or a whole category."""

    def __init__(self, entries: Mapping[str, ObjectEntry] | None = None) -> None:
        self._entries = dict(entries or {})

    def __contains__(self, object_id: str) -> bool:
        return object_id in self._entries

    def __iter__(self):
        return iter(self._entries)

    def category(self, object_id: str) -> str:
        """Return the category of an object, or '' if the arena does not have it."""
        entry = self._entries.get(object_id)
        return entry.category if entry else ''

    def match(self, queries: Iterable[str], class_ids: Iterable[str]) -> set[str]:
        """Return the classes that any query means; every class without queries."""
        wanted = {normalize(query) for query in queries}
        if not wanted:
            return set(class_ids)
        return {class_id for class_id in class_ids if wanted & self._terms(class_id)}

    def _terms(self, object_id: str) -> set[str]:
        terms = {object_id}
        if entry := self._entries.get(object_id):
            terms |= {entry.category, *entry.names}
        return {normalize(term) for term in terms if term}


def normalize(text: str) -> str:
    return ' '.join(text.lower().replace('_', ' ').split())
