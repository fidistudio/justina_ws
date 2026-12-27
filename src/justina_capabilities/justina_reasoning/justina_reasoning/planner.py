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

from collections.abc import Sequence
import json
from pathlib import Path

from diagnostic_msgs.msg import KeyValue
from justina_interfaces.action import Interpret
from justina_interfaces.msg import PlannedTask
from justina_reasoning.llm_backend import Generation, LlmBackend
from justina_reasoning.prompt_builder import plan_schema, PromptBuilder, Tool, UNSUPPORTED
from justina_reasoning.vocabulary import find_entity, normalize, Vocabulary

_MAX_TOKENS = 500  # a Task takes 15 to 30


class Planner:
    """Asks the model for a plan and checks every name against the knowledge base."""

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

    def _check(self, steps: Sequence[dict[str, str | None]], tools: dict[str, Tool],
               vocabulary: Vocabulary) -> Interpret.Result:
        """Turn names into ids; one step that cannot be done spoils the whole plan."""
        plan = []
        for step in steps:
            if step['task'] == UNSUPPORTED:
                return _failure(Interpret.Result.UNSUPPORTED, step['reason'])
            args = []
            for arg, spec in tools[step['task']]['parameters']['properties'].items():
                if step[arg] in (None, '', 'null'):
                    if arg in tools[step['task']]['parameters']['required']:
                        return Interpret.Result(code=Interpret.Result.PARSE_ERROR)
                    continue
                entity_id = find_entity(step[arg], vocabulary[spec['kind']], self._min_similarity)
                if entity_id is None:
                    return _failure(Interpret.Result.UNKNOWN_ENTITY, step[arg])
                args.append(KeyValue(key=arg, value=entity_id))
            plan.append(PlannedTask(task=step['task'], args=args))
        return Interpret.Result(code=Interpret.Result.OK, plan=plan)


def _failure(code: int, what: str) -> Interpret.Result:
    # normalize: plain words, that Say can take as a slot.
    return Interpret.Result(code=code, explanation=normalize(what))
