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
Ask the model of AskImage about some photos: what it answers, how long it takes and its VRAM.

It needs no node. From the root of the workspace, once built and sourced:

    python3 src/justina_capabilities/justina_reasoning/tools/ask_image.py photo.jpg [...]

It asks what the hri mission asks about a guest; --question changes it.
"""

import argparse
from pathlib import Path
import statistics
import tempfile
from xml.etree import ElementTree

from justina_reasoning.answerer import Answerer
from justina_reasoning.llm_backend import LlamaCppBackend
from justina_skill_utils import used_vram
import yaml

_PACKAGE = Path(__file__).resolve().parents[1]
_GUEST_TREE = (_PACKAGE.parents[1]
               / 'justina_behavior/justina_executive/trees/subtrees/meet_guest.xml')


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    params = yaml.safe_load((_PACKAGE / 'config/reasoning.yaml').read_text())
    params = params['/reasoning/llm_server']['ros__parameters']
    parser.add_argument('photos', type=Path, nargs='+')
    parser.add_argument('--question', default=guest_question())
    parser.add_argument('--model', default=params['model_path'])
    parser.add_argument('--vision-model', default=params['vision_model_path'])
    parser.add_argument('--server', default=params['server_path'])
    options = parser.parse_args()

    backend = LlamaCppBackend()
    with tempfile.TemporaryDirectory() as folder:
        backend.load({**params, 'model_path': options.model, 'server_path': options.server,
                      'vision_model_path': options.vision_model,
                      'log_file': Path(folder) / 'llama_server.log'})
        try:
            answerer = Answerer(backend, _PACKAGE / 'prompts')
            seconds = []
            for photo in options.photos:
                answer = answerer.answer_about(photo.read_bytes(), options.question)
                seconds.append(answerer.last_generation.seconds)
                print(f'{photo.name}: {answer}', flush=True)
            print(f'time: median {statistics.median(seconds):.2f} s, longest {max(seconds):.2f} s')
            print(f'VRAM: {used_vram(backend.pid)}')
        finally:
            backend.unload()


def guest_question() -> str:
    """Read the question from the tree of the hri mission."""
    return ElementTree.parse(_GUEST_TREE).find('.//AskImage').get('question')


if __name__ == '__main__':
    main()
