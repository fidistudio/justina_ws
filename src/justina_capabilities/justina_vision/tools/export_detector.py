#!/usr/bin/env python3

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
Export the object detector of a venue: arena.yaml -> detector.onnx.

It fixes the classes of a YOLOE model to the objects of the arena, so nothing
is retrained: run it again whenever the list of objects changes. It needs
Ultralytics (with PyTorch) and is meant for a laptop; the robot only needs the
ONNX file:

    python3 -m venv ~/yoloe && ~/yoloe/bin/pip install ultralytics pyyaml onnx onnxslim \
        git+https://github.com/ultralytics/CLIP.git
    ~/yoloe/bin/python export_detector.py <arena>.yaml --output detector.onnx

Each class is an object id of the arena, and detector_phrase (or display_name)
is the text the model looks for. Ultralytics models are AGPL-3.0: do not
commit the weights to this repository.
"""

import argparse
import os
from pathlib import Path
import shutil

from ultralytics import YOLOE
import yaml


def read_classes(arena: Path) -> dict[str, str]:
    """Return the phrase to look for by object id."""
    objects = yaml.safe_load(arena.read_text())['objects']
    return {
        item['id']: item.get('detector_phrase') or item.get('display_name') or item['id']
        for item in objects
    }


def main() -> None:
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('arena', type=Path, help='arena YAML of justina_knowledge')
    parser.add_argument('--weights', default='yoloe-26m-seg.pt',
                        help='YOLOE model; downloaded next to the output the first time '
                        '(default: %(default)s)')
    parser.add_argument('--image-size', type=int, nargs=2, default=(480, 640),
                        metavar=('HEIGHT', 'WIDTH'),
                        help='model input, multiples of 32 (default: 480 640, as the camera)')
    parser.add_argument('--output', type=Path, default=Path('detector.onnx'))
    options = parser.parse_args()

    classes = read_classes(options.arena)
    output = options.output.resolve()
    weights = Path(options.weights)
    if weights.is_file():
        weights = weights.resolve()
    # Ultralytics downloads into the current folder: keep it all by the output.
    output.parent.mkdir(parents=True, exist_ok=True)
    os.chdir(output.parent)
    model = YOLOE(weights)
    model.set_classes(list(classes.values()))
    # The phrases are already inside the model; the robot reads the ids.
    model.model.names = dict(enumerate(classes))
    exported = model.export(format='onnx', imgsz=list(options.image_size), simplify=True)
    shutil.move(exported, output)
    print(f'{output}: ' + ', '.join(f'{id_} ({text})' for id_, text in classes.items()))


if __name__ == '__main__':
    main()
