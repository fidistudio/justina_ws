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

To compare another model, add --model <file.gguf>.
"""

import argparse
from pathlib import Path
import statistics
import subprocess
import tempfile

from justina_interfaces.action import Interpret
from justina_reasoning.llm_backend import LlamaCppBackend
from justina_reasoning.planner import Planner
from justina_reasoning.vocabulary import Entity
import yaml

_PACKAGE = Path(__file__).resolve().parents[1]
_SRC = _PACKAGE.parents[1]
_CODES = {Interpret.Result.UNSUPPORTED: 'unsupported', Interpret.Result.PARSE_ERROR: 'no plan'}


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
    planner = Planner(backend, _PACKAGE / 'prompts', min_similarity)
    print(f'{backend.description}, {len(orders)} orders')
    hits, seconds = 0, []
    for order in orders:
        got = describe(planner.plan(order['say'], tools, vocabulary))
        expected = describe_expected(order)
        seconds.append(planner.last_generation.seconds)
        hits += got == expected
        if got != expected:
            print(f"\n{order['say']}\n  expected {expected}\n  got      {got}", flush=True)
    print(f'\nright: {hits} of {len(orders)} ({100 * hits / len(orders):.0f} %)')
    print(f'time: median {statistics.median(seconds[1:]):.2f} s, longest {max(seconds[1:]):.2f} s;'
          f' the first, which reads the whole prompt, {seconds[0]:.2f} s')
    print(f'VRAM: {used_vram(backend.pid)}')


def describe(result: Interpret.Result) -> str:
    if result.code == Interpret.Result.OK:
        return '; '.join(' '.join([task.task, *(f'{arg.key}={arg.value}' for arg in task.args)])
                         for task in result.plan)
    if result.code == Interpret.Result.UNKNOWN_ENTITY:
        return f'unknown {result.explanation}'
    return _CODES[result.code]


def describe_expected(order: dict) -> str:
    if 'plan' in order:
        return '; '.join(' '.join([step['task'], *(f'{arg}={value}' for arg, value in step.items()
                                                   if arg != 'task')])
                         for step in order['plan'])
    return f"unknown {order['unknown']}" if 'unknown' in order else 'unsupported'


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
    return {'location': entities('locations') + entities('rooms'),
            'object': entities('objects') + tuple(Entity(name, (name,)) for name in categories)}


def used_vram(pid: int) -> str:
    """Ask nvidia-smi for the memory of that process, or of the whole GPU inside a container."""
    def query(what: str) -> list[str]:
        return subprocess.run(['nvidia-smi', f'--query-{what}', '--format=csv,noheader'],
                              capture_output=True, text=True, check=True).stdout.splitlines()
    try:
        for line in query('compute-apps=pid,used_memory'):
            if line.split(',')[0] == str(pid):
                return line.split(',')[1].strip()
        return f"{query('gpu=memory.used')[0]} in the whole GPU (other programs included)"
    except (OSError, subprocess.CalledProcessError, IndexError):
        return 'unknown, there is no nvidia-smi'


if __name__ == '__main__':
    main()
