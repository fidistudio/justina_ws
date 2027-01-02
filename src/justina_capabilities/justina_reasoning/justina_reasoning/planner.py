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

"""From an order to a plan of catalog Tasks. No ROS node here, only its messages."""

from collections import defaultdict
from collections.abc import Sequence
import json
from pathlib import Path

from diagnostic_msgs.msg import KeyValue
from justina_interfaces.action import Interpret
from justina_interfaces.msg import ParamPatch, PlannedTask
from justina_reasoning.llm_backend import Generation, LlmBackend
from justina_reasoning.prompt_builder import (
    amend_schema, FINISH, plan_schema, PromptBuilder, Step, Tool, UNSUPPORTED)
from justina_reasoning.vocabulary import (
    describe_person, DESCRIPTIONS, find_description, find_entity, FIXED_WORDS, normalize,
    plain_words, Vocabulary)

_ANY_OBJECT = ('object', 'objects', 'thing', 'things', 'item', 'items')
_MAX_TOKENS = 500  # a Task takes 15 to 30


class Planner:
    """Asks the model for a plan, or a change to it, and checks every name that it writes."""

    def __init__(self, backend: LlmBackend, prompts_dir: Path, min_similarity: float) -> None:
        self._backend = backend
        self._prompts = PromptBuilder(prompts_dir)
        self._min_similarity = min_similarity
        self.last_generation: Generation | None = None  # for the log and the measurements

    def plan(self, order: str, tools: Sequence[Tool], vocabulary: Vocabulary) -> Interpret.Result:
        """Return the answer of Interpret; raise LlmError if the model does not answer."""
        self.last_generation = self._backend.generate(
            self._prompts.plan_messages(order, tools, vocabulary), plan_schema(tools), _MAX_TOKENS)
        try:
            steps = json.loads(self.last_generation.text)['plan']
        except (ValueError, KeyError):  # cut before the end
            return Interpret.Result(code=Interpret.Result.PARSE_ERROR)
        return self._check(steps, {tool['name']: tool for tool in tools}, vocabulary)

    def amend(self, said: str, plan: Sequence[PlannedTask], tools: Sequence[Tool],
              vocabulary: Vocabulary) -> Interpret.Result:
        """
        Return the only argument of an order that changes; raise LlmError like plan().

        command_id tells the orders of the plan apart.
        """
        tools_by_name = {tool['name']: tool for tool in tools}
        steps = [_to_step(task, tools_by_name[task.task], vocabulary) for task in plan]
        orders = defaultdict(list)
        for task, step in zip(plan, steps):
            orders[task.command_id].append(step)
        self.last_generation = self._backend.generate(
            self._prompts.amend_messages(said, orders, vocabulary), amend_schema(orders),
            _MAX_TOKENS)
        try:
            answer = json.loads(self.last_generation.text)
        except ValueError:  # cut before the end
            return Interpret.Result(code=Interpret.Result.PARSE_ERROR)
        if answer['change'] == FINISH:
            return Interpret.Result(code=Interpret.Result.FINISHED)
        if answer['change'] == UNSUPPORTED:
            return _failure(Interpret.Result.UNSUPPORTED, answer['reason'])
        return self._patch(answer, plan, steps, tools_by_name, vocabulary)

    def _patch(self, answer: dict[str, str | None], plan: Sequence[PlannedTask],
               steps: Sequence[Step], tools: dict[str, Tool],
               vocabulary: Vocabulary) -> Interpret.Result:
        arg, said, order = answer['change'], answer['to'], answer.get('order')
        task = next(task for task, step in zip(plan, steps)
                    if arg in step and step[arg] == answer['from']
                    and order in (None, task.command_id))
        kind = tools[task.task]['parameters']['properties'][arg]['kind']
        if not _tells_something(said, kind):
            return Interpret.Result(code=Interpret.Result.PARSE_ERROR)
        old = next((given.value for given in task.args if given.key == arg), '')
        new = self._find(said, kind, vocabulary)
        if new is None:
            return _failure(Interpret.Result.UNKNOWN_ENTITY, said)
        if new == old:
            return Interpret.Result(code=Interpret.Result.FINISHED)
        return Interpret.Result(
            code=Interpret.Result.OK, amend_mode=Interpret.Result.AMEND_PATCH,
            patch=ParamPatch(
                parameter=arg, old_value=old, new_value=new, command_id=order or 0))

    def _check(self, steps: Sequence[dict[str, str | None]], tools: dict[str, Tool],
               vocabulary: Vocabulary) -> Interpret.Result:
        """Turn names into ids; one step that cannot be done spoils the whole plan."""
        steps = [step for step in steps if step['task'] != FINISH]
        if not steps:
            return Interpret.Result(code=Interpret.Result.FINISHED)
        plan = []
        for step in steps:
            if step['task'] == UNSUPPORTED:
                return _failure(Interpret.Result.UNSUPPORTED, step['reason'])
            args = []
            for arg, spec in tools[step['task']]['parameters']['properties'].items():
                said = step[arg]
                if arg == 'object' and normalize(said or '') in _ANY_OBJECT:
                    said = None
                if spec['kind'] == 'person' and _is_place_of(step, said):
                    said = None
                if not _tells_something(said, spec['kind']):
                    if arg in tools[step['task']]['parameters']['required']:
                        return Interpret.Result(code=Interpret.Result.PARSE_ERROR)
                    continue
                value = self._find(said, spec['kind'], vocabulary)
                if value is None:
                    return _failure(Interpret.Result.UNKNOWN_ENTITY, said)
                args.append(KeyValue(key=arg, value=value))
            plan.append(PlannedTask(task=step['task'], args=args))
        return Interpret.Result(code=Interpret.Result.OK, plan=plan)

    def _find(self, said: str, kind: str, vocabulary: Vocabulary) -> str | None:
        """Return the value of an argument of that kind, or None if nobody knows it."""
        if kind == 'text':
            return plain_words(said)
        if kind == 'description':
            return find_description(said)
        if kind == 'person':
            return find_description(said) or find_entity(
                describe_person(said), vocabulary['person'], self._min_similarity)
        names = FIXED_WORDS.get(kind) or vocabulary[kind]
        return find_entity(said, names, self._min_similarity)


def _to_step(task: PlannedTask, tool: Tool, vocabulary: Vocabulary) -> Step:
    """Write a Task as the model does: with names, not ids, and None for what nobody said."""
    given = {arg.key: arg.value for arg in task.args}
    return {'task': task.task,
            **{arg: _name_of(given[arg], spec['kind'], vocabulary) if arg in given else None
               for arg, spec in tool['parameters']['properties'].items()}}


def _name_of(value: str, kind: str, vocabulary: Vocabulary) -> str:
    """Return how a person says a value of the plan: 'white_table' -> 'white table'."""
    entities = (*DESCRIPTIONS, *FIXED_WORDS.get(kind, ()), *vocabulary.get(kind, ()))
    return next((entity.names[0] for entity in entities if entity.entity_id == value), value)


def _tells_something(said: str | None, kind: str) -> bool:
    """Tell null from an answer; 'a person' is not one either: it is anybody."""
    if said in (None, 'null'):
        return False
    return bool(describe_person(said) if kind in ('person', 'description') else plain_words(said))


def _is_place_of(step: dict[str, str | None], person: str | None) -> bool:
    """Tell 'the person in the lab' of a step that already has the lab: it is anybody there."""
    words = describe_person(person or '')
    return any(words in (f'in {place}', f'at {place}')
               for place in (describe_person(said or '') for arg, said in step.items()
                             if arg in ('location', 'source')))


def _failure(code: int, what: str) -> Interpret.Result:
    # normalize: plain words, that Say can take as a slot.
    return Interpret.Result(code=code, explanation=normalize(what))
