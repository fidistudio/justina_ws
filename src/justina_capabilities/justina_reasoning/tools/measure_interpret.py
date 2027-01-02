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

"""
Measure Interpret: how many orders it gets right, how long it takes and its VRAM.

It uses the model, the prompts and the checks of llm_server, without running
any node. From the root of the workspace, once built and sourced:

    python3 src/justina_capabilities/justina_reasoning/tools/measure_interpret.py

To compare another model, add --model <file.gguf>. The changes to an order (mode AMEND) are
in another file: add --orders <package>/tools/changes_biorobotics_lab.yaml.
"""

import argparse
from pathlib import Path
import statistics
import tempfile

from diagnostic_msgs.msg import KeyValue
from justina_interfaces.action import Interpret
from justina_interfaces.msg import PlannedTask
from justina_reasoning.llm_backend import LlamaCppBackend
from justina_reasoning.planner import Planner
from justina_reasoning.vocabulary import Entity
from justina_skill_utils import used_vram
import yaml

_PACKAGE = Path(__file__).resolve().parents[1]
_SRC = _PACKAGE.parents[1]
_CODES = {Interpret.Result.UNSUPPORTED: 'unsupported', Interpret.Result.PARSE_ERROR: 'no plan',
          Interpret.Result.FINISHED: 'finished'}


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    params = yaml.safe_load((_PACKAGE / 'config/reasoning.yaml').read_text())
    params = params['/reasoning/llm_server']['ros__parameters']
    parser.add_argument('--model', default=params['model_path'])
    parser.add_argument('--server', default=params['server_path'])
    parser.add_argument('--orders', type=Path,
                        default=_PACKAGE / 'tools/orders_biorobotics_lab.yaml')
    parser.add_argument('--arena', type=Path,
                        default=_SRC / 'justina_knowledge/config/arenas/biorobotics_lab.yaml')
    parser.add_argument('--tasks', type=Path,
                        default=_SRC / 'justina_behavior/justina_executive/config/tasks.yaml')
    options = parser.parse_args()

    tools = read_tools(options.tasks)
    vocabulary = read_vocabulary(options.arena)
    orders = yaml.safe_load(options.orders.read_text())
    backend = LlamaCppBackend()
    with tempfile.TemporaryDirectory() as folder:
        backend.load({**params, 'model_path': options.model, 'server_path': options.server,
                      'log_file': Path(folder) / 'llama_server.log'})
        try:
            measure(backend, orders, tools, vocabulary, params['min_similarity'])
        finally:
            backend.unload()


def measure(backend, orders, tools, vocabulary, min_similarity) -> None:
    texts = {arg for tool in tools for arg, spec in tool['parameters']['properties'].items()
             if spec['kind'] == 'text'}  # any words will do
    planner = Planner(backend, _PACKAGE / 'prompts', min_similarity)
    print(f'{backend.description}, {len(orders)} orders')
    hits, seconds = 0, []
    for order in orders:
        if 'doing' in order:
            result = planner.amend(order['say'], to_plan(order['doing']), tools, vocabulary)
        else:
            result = planner.plan(order['say'], tools, vocabulary)
        got, expected = describe(result, texts), describe_expected(order, texts)
        seconds.append(planner.last_generation.seconds)
        hits += got == expected
        if got != expected:
            print(f"\n{order['say']}\n  expected {expected}\n  got      {got}", flush=True)
    print(f'\nright: {hits} of {len(orders)} ({100 * hits / len(orders):.0f} %)')
    print(f'time: median {statistics.median(seconds[1:]):.2f} s, longest {max(seconds[1:]):.2f} s;'
          f' the first, which reads the whole prompt, {seconds[0]:.2f} s')
    print(f'VRAM: {used_vram(backend.pid)}')


def describe(result: Interpret.Result, texts: set[str]) -> str:
    if result.patch.parameter:
        return describe_patch(
            result.patch.parameter, result.patch.new_value, texts, result.patch.command_id)
    if result.code == Interpret.Result.OK:
        return '; '.join(' '.join([task.task, *(f'{arg.key}={arg.value}' for arg in task.args
                                                if arg.key not in texts)])
                         for task in result.plan)
    if result.code == Interpret.Result.UNKNOWN_ENTITY:
        return f'unknown {result.explanation}'
    return _CODES[result.code]


def describe_patch(arg: str, value: str, texts: set[str], order: int) -> str:
    change = f'change {arg}' if arg in texts else f'change {arg}={value}'
    return f'{change} of order {order}' if order else change


def describe_expected(order: dict, texts: set[str]) -> str:
    if 'change' in order:
        (arg, value), = order['change'].items()
        return describe_patch(arg, value, texts, order.get('order', 0))
    if 'plan' in order:
        return '; '.join(' '.join([step['task'], *(f'{arg}={value}' for arg, value in step.items()
                                                   if arg != 'task')])
                         for step in order['plan'])
    if 'unknown' in order:
        return f"unknown {order['unknown']}"
    return 'finished' if 'finished' in order else 'unsupported'


def to_plan(steps: list[dict[str, str | int]]) -> list[PlannedTask]:
    return [PlannedTask(task=step['task'], command_id=step.get('order', 0), args=[
        KeyValue(key=arg, value=value) for arg, value in step.items()
        if arg not in ('task', 'order')])
        for step in steps]


def read_tools(tasks_file: Path) -> list[dict]:
    """Read the enabled Tasks as TaskCatalog::toJsonSchema() writes them."""
    return [
        {'name': name, 'description': task['description'], 'examples': task['examples'],
         'parameters': {
             'type': 'object', 'properties': task['args'],
             'required': [arg for arg, spec in task['args'].items()
                          if not spec.get('optional')]}}
        for name, task in yaml.safe_load(tasks_file.read_text()).items() if task['enabled']]


def read_vocabulary(arena_file: Path) -> dict[str, tuple[Entity, ...]]:
    """Read the names that llm_server gets from /knowledge/get_vocabulary."""
    arena = yaml.safe_load(arena_file.read_text())

    def entities(kind):
        return tuple(Entity(item['id'], (item['display_name'], *item.get('aliases', ())))
                     for item in arena[kind])

    categories = sorted({item['category'] for item in arena['objects']})
    people = tuple(Entity(name, (name,)) for name in arena['person_names'])
    return {'person': people,
            'location': entities('locations') + entities('rooms'),
            'object': entities('objects') + tuple(Entity(name, (name,)) for name in categories)}


if __name__ == '__main__':
    main()
