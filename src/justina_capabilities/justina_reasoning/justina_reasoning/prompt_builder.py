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

"""Prompts of the language model, from the files of prompts/. No ROS here."""

from collections import defaultdict
from collections.abc import Iterable, Mapping, Sequence
import json
from pathlib import Path
from typing import Any

from justina_reasoning.llm_backend import Message
from justina_reasoning.vocabulary import DESCRIPTIONS, Entity, Vocabulary
import yaml

# Not in the catalog: how the model says that it cannot do it, or that the person wants
# nothing else.
UNSUPPORTED = 'Unsupported'
FINISH = 'Finish'
_MAX_TASKS = 12
_MAX_NAME_CHARS = 60

# One Task as TaskCatalog::toJsonSchema() writes it: name, description,
# parameters (a JSON Schema) and examples.
Tool = Mapping[str, Any]
# One Task of a plan as the model writes it: 'task' and its arguments, None if not said.
Step = Mapping[str, str | None]
# What she is doing, by the number of each order.
Orders = Mapping[int, Sequence[Step]]


class PromptBuilder:
    """Joins the instructions, the Tasks, the vocabulary and the examples."""

    def __init__(self, prompts_dir: Path) -> None:
        self._plan_system = (prompts_dir / 'plan_system.md').read_text()
        self._plan_examples = yaml.safe_load((prompts_dir / 'plan_examples.yaml').read_text())
        self._amend_system = (prompts_dir / 'amend_system.md').read_text()
        self._amend_examples = yaml.safe_load((prompts_dir / 'amend_examples.yaml').read_text())

    def plan_messages(self, order: str, tools: Sequence[Tool],
                      vocabulary: Vocabulary) -> list[Message]:
        """
        Return the conversation whose next answer is the plan of the order.

        The order goes last: everything before it is the same for every order,
        so the backend reads it only once.
        """
        messages = [_message('system', self._plan_system.format(
            tasks='\n'.join(map(_signature, tools)), **_known_names(vocabulary)))]
        for say, plan in self._examples(tools):
            messages.append(_message('user', say))
            messages.append(_message('assistant', json.dumps({'plan': plan})))
        messages.append(_message('user', order))
        return messages

    def amend_messages(self, said: str, orders: Orders,
                       vocabulary: Vocabulary) -> list[Message]:
        """Return the conversation whose next answer is what to change of the orders."""
        messages = [_message('system', self._amend_system.format(**_known_names(vocabulary)))]
        for example in self._amend_examples:
            messages.append(_message('user', _interruption(
                dict(enumerate(example['orders'], 1)), example['say'])))
            messages.append(_message('assistant', json.dumps(example['answer'])))
        messages.append(_message('user', _interruption(orders, said)))
        return messages

    def _examples(self, tools: Sequence[Tool]) -> Iterable[tuple[str, list[dict[str, Any]]]]:
        for tool in tools:
            for example in tool['examples']:
                yield example['say'], [_step(tool, example['args'])]
        by_name = {
            FINISH: {'name': FINISH, 'parameters': {'properties': {}}},
            **{tool['name']: tool for tool in tools}}
        for example in self._plan_examples:
            steps = example['plan']
            if all(step['task'] in (UNSUPPORTED, *by_name) for step in steps):
                yield example['say'], [
                    step if step['task'] == UNSUPPORTED else _step(by_name[step['task']], step)
                    for step in steps]


def plan_schema(tools: Sequence[Tool]) -> dict[str, Any]:
    """
    Return the JSON Schema of a plan: a list of Tasks with their arguments.

    Names are free text on purpose. If the schema only let the model write
    names of the knowledge base, it would have to change an unknown place for
    a known one, and nobody would notice.
    """
    name = {'type': 'string', 'maxLength': _MAX_NAME_CHARS}
    tasks = [_task_schema(UNSUPPORTED, {'reason': name}), _task_schema(FINISH, {})]
    for tool in tools:
        required = tool['parameters']['required']
        tasks.append(_task_schema(tool['name'], {
            arg: name if arg in required else {'anyOf': [name, {'type': 'null'}]}
            for arg in tool['parameters']['properties']}))
    return _object({'plan': {'type': 'array', 'minItems': 1, 'maxItems': _MAX_TASKS,
                             'items': {'anyOf': tasks}}})


def amend_schema(orders: Orders) -> dict[str, Any]:
    """
    Return the JSON Schema of a change: one argument of an order and its new value.

    The model chooses among what the orders have, so it cannot change anything else. The new
    value is free text, for the same reason as in plan_schema(). With several orders it says
    first which one, or null if two have the same value and the person did not say which.
    """
    name = {'type': 'string', 'maxLength': _MAX_NAME_CHARS}
    owners = defaultdict(set)  # the orders that have each argument with its value
    for number, steps in orders.items():
        for step in steps:
            for arg, value in step.items():
                if arg != 'task':
                    owners[arg, value].add(number)
    changes = []
    for (arg, value), numbers in sorted(owners.items(), key=str):
        change = {'change': {'const': arg}, 'from': {'const': value}, 'to': name}
        if len(orders) == 1:
            changes.append(_object(change))
            continue
        which = [*sorted(numbers), *([None] if len(numbers) > 1 else [])]
        changes.append(_object({'order': {'enum': which}, **change}))
    return {'anyOf': [
        *changes,
        _object({'change': {'const': UNSUPPORTED}, 'reason': name}),
        _object({'change': {'const': FINISH}})]}


def _task_schema(task: str, args: Mapping[str, Any]) -> dict[str, Any]:
    return _object({'task': {'const': task}, **args})


def _object(properties: Mapping[str, Any]) -> dict[str, Any]:
    return {'type': 'object', 'properties': properties, 'required': list(properties),
            'additionalProperties': False}


def _message(role: str, content: str) -> Message:
    return {'role': role, 'content': content}


def _signature(tool: Tool) -> str:
    """Describe a Task: '- GoTo(location): Go to a place.'."""
    required = tool['parameters']['required']
    args = ', '.join(arg if arg in required else f'{arg} (optional)'
                     for arg in tool['parameters']['properties'])
    return f"- {tool['name']}({args}): {tool['description']}"


def _step(tool: Tool, args: Mapping[str, str]) -> dict[str, str | None]:
    """One Task of an example, with its arguments in order and null for the missing ones."""
    return {'task': tool['name'],
            **{arg: args.get(arg) for arg in tool['parameters']['properties']}}


def _interruption(orders: Orders, said: str) -> str:
    if len(orders) == 1:
        (steps,) = orders.values()
        return f'Order: {json.dumps(steps)}\nPerson: {said}'
    doing = '\n'.join(f'Order {number}: {json.dumps(steps)}' for number, steps in orders.items())
    return f'{doing}\nPerson: {said}'


def _known_names(vocabulary: Vocabulary) -> dict[str, str]:
    return {'locations': _names(vocabulary['location']),
            'objects': _names(vocabulary['object']),
            'people': _names(vocabulary['person']),
            'descriptions': ', '.join(entity.names[0] for entity in DESCRIPTIONS)}


def _names(entities: Iterable[Entity]) -> str:
    """List the names, with the other ways to say them: 'fridge (refrigerator), desk'."""
    return ', '.join(
        f"{first} ({', '.join(others)})" if others else first
        for first, *others in (entity.names for entity in entities))
