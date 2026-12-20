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


"""The predefined sentences of one language, with no ROS in sight."""

from collections.abc import Mapping, Sequence
from pathlib import Path
import random
from string import Formatter

import yaml


class PhraseError(ValueError):
    """The phrases file is malformed."""


def _check_variant(key: str, variant: object) -> str:
    if not isinstance(variant, str) or not variant.strip():
        raise PhraseError(f'{key}: every variant must be a non-empty string')
    try:
        fields = [field for _, field, _, _ in Formatter().parse(variant) if field is not None]
    except ValueError as error:
        raise PhraseError(f'{key}: {error} in {variant!r}') from error
    for field in fields:
        if not field.isidentifier():
            raise PhraseError(f'{key}: slot {{{field}}} must be a name in {variant!r}')
    return variant


class PhraseBank:
    """
    Sentence templates by key, each with one or more variants.

    A variant names its slots like ``'I am going to the {location}.'``.
    ``render`` picks a variant at random so the robot does not sound canned.
    """

    def __init__(self, templates: Mapping[str, Sequence[str]]) -> None:
        if not isinstance(templates, Mapping) or not templates:
            raise PhraseError('expected a mapping of keys to lists of variants')
        self._templates: dict[str, tuple[str, ...]] = {}
        for key, variants in templates.items():
            if isinstance(variants, str) or not isinstance(variants, Sequence) or not variants:
                raise PhraseError(f'{key}: expected a non-empty list of variants')
            self._templates[key] = tuple(_check_variant(key, v) for v in variants)

    @classmethod
    def from_yaml(cls, path: str | Path) -> 'PhraseBank':
        with open(path, encoding='utf-8') as stream:
            try:
                return cls(yaml.safe_load(stream))
            except yaml.YAMLError as error:
                raise PhraseError(f'{path}: {error}') from error

    def __contains__(self, key: object) -> bool:
        return key in self._templates

    def __len__(self) -> int:
        return len(self._templates)

    def render(self, key: str, slots: Mapping[str, str],
               rng: random.Random | None = None) -> str:
        """Fill a random variant of ``key``; KeyError if the key or a slot is missing."""
        variant = (rng or random).choice(self._templates[key])
        return variant.format_map(slots)
