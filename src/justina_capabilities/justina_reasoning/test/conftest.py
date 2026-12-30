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

"""What the tests share: a small catalog, a small vocabulary and a scripted model."""

import json

from justina_reasoning.llm_backend import Generation
from justina_reasoning.vocabulary import Entity
import pytest

_KINDS = {'object': 'object', 'person': 'person', 'comparison': 'comparison', 'trait': 'trait',
          'question': 'text'}


def make_tool(name, required=(), optional=(), examples=()):
    """One Task as TaskCatalog::toJsonSchema() writes it; 'object' is the only object."""
    args = [*required, *optional]
    return {
        'name': name, 'description': f'Do {name}.', 'examples': list(examples),
        'parameters': {
            'type': 'object', 'required': list(required),
            'properties': {arg: {'type': 'string', 'kind': _KINDS.get(arg, 'location')}
                           for arg in args}}}


@pytest.fixture
def tool():
    return make_tool


class ScriptedLlm:
    """A model that answers what the test says and keeps what it was asked."""

    description = 'scripted'

    def __init__(self):
        self.answer = ''
        self.requests = []
        self.is_loaded = False

    def load(self, params):
        self.is_loaded = True

    def generate(self, messages, schema, max_tokens):
        self.requests.append((messages, schema))
        return Generation(self.answer, 100, 20, 0.1)

    def unload(self):
        self.is_loaded = False

    def will_plan(self, *steps):
        self.answer = json.dumps({'plan': steps})


@pytest.fixture
def tools():
    return [
        make_tool(
            'GoTo', required=['location'],
            examples=[{'say': 'go to the entrance', 'args': {'location': 'entrance'}}]),
        make_tool(
            'BringObject', required=['object', 'destination'], optional=['source'],
            examples=[{'say': 'take the coke to the desk',
                       'args': {'object': 'coke', 'destination': 'desk'}}])]


@pytest.fixture
def vocabulary():
    return {
        'location': (Entity('fridge', ('fridge', 'refrigerator')),
                     Entity('white_table', ('white table', 'table')),
                     Entity('desk', ('computer desk',))),
        'object': (Entity('coke', ('coke', 'coca cola')), Entity('drinks', ('drinks',))),
        'person': (Entity('Alex', ('Alex',)), Entity('Jane', ('Jane',)))}


@pytest.fixture
def llm():
    return ScriptedLlm()
