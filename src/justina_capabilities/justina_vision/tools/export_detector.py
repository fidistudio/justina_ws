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
is the text the model looks for.

Photos of an object work better than a phrase. With --photos, every object
that has a folder with its id there is shown to the model instead of described:

    <photos>/coke/1.png, 2.png...   about 8, with the camera of the robot

The first time it asks for the box around the object in each photo, with the
mouse, and writes it to boxes.yaml in the same folder. The objects without
photos keep their phrase.

Ultralytics models are AGPL-3.0: do not commit the weights to this repository.
"""

import argparse
import os
from pathlib import Path
import shutil

import cv2
import numpy as np
import torch
from ultralytics import YOLOE
from ultralytics.models.yolo.yoloe import YOLOEVPSegPredictor
import yaml

_PHOTO_SUFFIXES = {'.jpg', '.jpeg', '.png'}
_BOXES_FILE = 'boxes.yaml'


def read_classes(arena: Path) -> dict[str, str]:
    """Return the phrase to look for by object id."""
    objects = yaml.safe_load(arena.read_text())['objects']
    return {
        item['id']: item.get('detector_phrase') or item.get('display_name') or item['id']
        for item in objects
    }


def list_photos(folder: Path) -> list[Path]:
    """Return the photos of an object; none if it has no folder."""
    return sorted(path for path in folder.glob('*') if path.suffix.lower() in _PHOTO_SUFFIXES)


def ask_box(photo: Path) -> list[int]:
    """Let the person draw the box around the object: left, top, right, bottom."""
    title = f'{photo.parent.name}: drag a box around the object and press ENTER'
    left, top, width, height = cv2.selectROI(title, cv2.imread(str(photo)))
    cv2.destroyAllWindows()
    if not width or not height:
        raise SystemExit(f'{photo} has no box: delete the photo or draw one')
    return [left, top, left + width, top + height]


def read_boxes(folder: Path) -> dict[Path, list[int]]:
    """Return the box of each photo of an object; ask for the missing ones and keep them."""
    file = folder / _BOXES_FILE
    boxes = (yaml.safe_load(file.read_text()) or {}) if file.is_file() else {}
    photos = list_photos(folder)
    for photo in photos:
        if photo.name not in boxes:
            boxes[photo.name] = ask_box(photo)
            file.write_text(yaml.safe_dump(boxes, default_flow_style=None))  # a line each
    return {photo: boxes[photo.name] for photo in photos}


def embed_photos(predictor: YOLOEVPSegPredictor, boxes: dict[Path, list[int]]) -> torch.Tensor:
    """Return what the model sees in common in the photos of one object."""
    seen = []
    for photo, box in boxes.items():
        predictor.set_prompts({'bboxes': np.array([box], float), 'cls': np.array([0])})
        seen.append(predictor.get_vpe(cv2.imread(str(photo)))[0, 0])
    return torch.nn.functional.normalize(torch.stack(seen).mean(dim=0), dim=0)


def embed_classes(weights: Path, classes: dict[str, str], photos: Path | None,
                  image_size: list[int]) -> torch.Tensor:
    """Return what the model looks for, a row per class: from its photos or its phrase."""
    model = YOLOE(weights)
    embeddings = model.get_text_pe(list(classes.values())).clone()
    if photos is None:
        return embeddings
    if unknown := {path.name for path in photos.iterdir() if path.is_dir()} - set(classes):
        raise SystemExit(f'the arena does not have {sorted(unknown)}, but {photos} does')
    predictor = YOLOEVPSegPredictor(overrides={
        'task': 'segment', 'mode': 'predict', 'imgsz': image_size, 'batch': 1,
        'save': False, 'verbose': False})
    predictor.setup_model(model=model.model)
    for row, id_ in enumerate(classes):
        if boxes := read_boxes(photos / id_):
            embeddings[0, row] = embed_photos(predictor, boxes)
    return embeddings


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
    parser.add_argument('--photos', type=Path,
                        help='folder with a folder of photos per object id; '
                        'without it, every object is looked for by its phrase')
    options = parser.parse_args()

    classes = read_classes(options.arena)
    output = options.output.resolve()
    photos = options.photos and options.photos.resolve()
    weights = Path(options.weights)
    if weights.is_file():
        weights = weights.resolve()
    # Ultralytics downloads into the current folder: keep it all by the output.
    output.parent.mkdir(parents=True, exist_ok=True)
    os.chdir(output.parent)
    image_size = list(options.image_size)
    embeddings = embed_classes(weights, classes, photos, image_size)
    model = YOLOE(weights)  # a clean one: the predictor changes the model it uses
    model.set_classes(list(classes), embeddings)  # the robot reads the ids
    exported = model.export(format='onnx', imgsz=image_size, simplify=True)
    shutil.move(exported, output)
    print(f'{output}: ' + ', '.join(
        f'{id_} (photos)' if photos and list_photos(photos / id_) else f'{id_} ({text})'
        for id_, text in classes.items()))


if __name__ == '__main__':
    main()
