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


"""Map what was heard to a knowledge base entity: 'the fridge' -> fridge."""

from collections.abc import Collection, Iterable
from dataclasses import dataclass
import re

from rapidfuzz import fuzz

YES = 'yes'
NO = 'no'
_NOT_A_LETTER = re.compile(r"[^a-z0-9' ]+")


@dataclass(frozen=True, slots=True)
class VocabEntry:
    """One entity and every way to say it (display name and aliases)."""

    entity_id: str
    names: tuple[str, ...]


@dataclass(frozen=True, slots=True)
class Match:
    entity_id: str
    confidence: float  # from 0 to 1


def normalize(text: str) -> str:
    """Lower case, no punctuation, single spaces: 'The White-Table!' -> 'the white table'."""
    text = text.lower().replace('_', ' ').replace('-', ' ')
    return ' '.join(_NOT_A_LETTER.sub(' ', text).split())


class VocabularyMatcher:
    """
    Compares a transcription with the vocabulary of one kind.

    A name may appear anywhere in the sentence ("go to the fridge please"),
    so the score is rapidfuzz's partial ratio. When two names score the same,
    the longer one wins: "white table" beats "table". But a name longer than
    what was heard goes after the others: "water" is not "tonic water".
    """

    def __init__(self, threshold: float) -> None:
        self._threshold = threshold
        self._vocabularies: dict[str, list[VocabEntry]] = {}

    def __contains__(self, kind: str) -> bool:
        return kind in self._vocabularies

    def update(self, kind: str, entries: Iterable[VocabEntry]) -> None:
        self._vocabularies[kind] = list(entries)

    def forget(self, kinds: Iterable[str]) -> None:
        for kind in kinds:
            self._vocabularies.pop(kind, None)

    def prompt(self, kinds: Iterable[str]) -> str:
        """
        Return every name of the kinds, as a hint for the recognizer.

        Whisper keeps only the end of a long hint (some 220 tokens), so the
        display names go last, after the other ways to say them.
        """
        entries = [entry for kind in kinds for entry in self._vocabularies.get(kind, ())]
        display_names = dict.fromkeys(entry.names[0] for entry in entries)
        others = dict.fromkeys(name for entry in entries for name in entry.names[1:]
                               if name not in display_names)
        return ', '.join((*others, *display_names))

    def match(self, text: str, kind: str) -> Match | None:
        """Return the best entity above the threshold, or None."""
        heard = normalize(text)
        if not heard:
            return None
        best: tuple[float, int, str] | None = None
        for entry in self._vocabularies.get(kind, []):
            for name in map(normalize, entry.names):
                score = fuzz.partial_ratio(name, heard) / 100.0
                fit = len(name) if len(name) <= len(heard) else -len(name)
                candidate = (score, fit, entry.entity_id)
                if best is None or candidate[:2] > best[:2]:
                    best = candidate
        if best is None or best[0] < self._threshold:
            return None
        return Match(best[2], best[0])


def match_phrase(text: str, phrases: Iterable[str], threshold: float) -> Match | None:
    """
    Return the phrase that sounds most like some words of the text, or None.

    It compares whole words: 'just in a minute' is not 'justina'.
    """
    words = normalize(text).split()
    best = Match('', 0.0)
    for phrase in phrases:
        size = len(phrase.split())
        for start in range(len(words) - size + 1):
            score = fuzz.ratio(phrase, ' '.join(words[start:start + size])) / 100.0
            if score > best.confidence:
                best = Match(phrase, score)
    return best if best.confidence >= threshold else None


def match_yes_no(text: str, yes_words: Collection[str],
                 no_words: Collection[str]) -> Match | None:
    """
    Return yes or no when only words of one of them were said.

    'Not right' has a word of each: it is unclear, and never a yes.
    """
    words = set(normalize(text).split())
    said_yes, said_no = not words.isdisjoint(yes_words), not words.isdisjoint(no_words)
    if said_yes == said_no:
        return None
    return Match(YES if said_yes else NO, 1.0)
