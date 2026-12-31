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
Turn an object of the YCB dataset into a Gazebo model.

    curl -O https://ycb-benchmarks.s3.amazonaws.com/data/google/025_mug_google_16k.tgz
    tar xzf 025_mug_google_16k.tgz
    python3 tools/import_ycb.py 025_mug/google_16k mug --mass 0.118

The origin of the model is the center of the object, as config/objects.yaml of
justina_gazebo expects. Its collision is the box around it, or a cylinder with
--round. It needs Pillow. The dataset is CC BY 4.0: https://www.ycbbenchmarks.com
"""

import argparse
from pathlib import Path

from PIL import Image

_MODELS = Path(__file__).resolve().parents[1] / 'models'
_TEXTURE_SIDE = 1024  # px; the original is 4096 and weighs 9 MB

_CONFIG = """<?xml version="1.0"?>
<model>
  <name>{name}</name>
  <version>1.0</version>
  <sdf version="1.9">model.sdf</sdf>
  <author><name>YCB Object and Model Set (CC BY 4.0)</name></author>
  <description>{name}, made by tools/import_ycb.py</description>
</model>
"""

_SDF = """<?xml version="1.0"?>
<sdf version="1.9">
  <model name="{name}">
    <link name="link">
      <inertial>
        <mass>{mass:.3f}</mass>
        <inertia>
          <ixx>{ixx:.3e}</ixx><iyy>{iyy:.3e}</iyy><izz>{izz:.3e}</izz>
          <ixy>0</ixy><ixz>0</ixz><iyz>0</iyz>
        </inertia>
      </inertial>
      <visual name="visual">
        <geometry><mesh><uri>model://{name}/meshes/{name}.obj</uri></mesh></geometry>
      </visual>
      <collision name="collision">
        <geometry>{shape}</geometry>
      </collision>
    </link>
  </model>
</sdf>
"""


def center_mesh(source: Path, target: Path) -> tuple[float, float, float]:
    """Copy an OBJ with its origin in the center of the object; return its size [m]."""
    lines = source.read_text().splitlines()
    vertices = [tuple(map(float, line.split()[1:4])) for line in lines if line.startswith('v ')]
    lows, highs = (tuple(map(pick, zip(*vertices))) for pick in (min, max))
    center = [(low + high) / 2 for low, high in zip(lows, highs)]
    moved = iter(
        'v ' + ' '.join(f'{value - middle:.5f}' for value, middle in zip(vertex, center))
        for vertex in vertices)
    target.write_text('\n'.join(
        next(moved) if line.startswith('v ')
        else f'mtllib {target.stem}.mtl' if line.startswith('mtllib') else line
        for line in lines) + '\n')
    return tuple(high - low for low, high in zip(lows, highs))


def write_model(source: Path, name: str, mass: float, is_round: bool) -> None:
    meshes = _MODELS / name / 'meshes'
    meshes.mkdir(parents=True, exist_ok=True)
    x, y, z = center_mesh(source / 'textured.obj', meshes / f'{name}.obj')
    (meshes / f'{name}.mtl').write_text(f'newmtl material_0\nKd 1 1 1\nmap_Kd {name}.png\n')
    with Image.open(source / 'texture_map.png') as texture:
        texture.convert('RGB').resize((_TEXTURE_SIDE, _TEXTURE_SIDE)).save(
            meshes / f'{name}.png', optimize=True)

    shape = (
        f'<cylinder><radius>{(x + y) / 4:.4f}</radius><length>{z:.4f}</length></cylinder>'
        if is_round else f'<box><size>{x:.4f} {y:.4f} {z:.4f}</size></box>')
    (meshes.parent / 'model.config').write_text(_CONFIG.format(name=name))
    (meshes.parent / 'model.sdf').write_text(_SDF.format(
        name=name, mass=mass, shape=shape,
        # A solid box is close enough for objects this small.
        ixx=mass * (y * y + z * z) / 12, iyy=mass * (x * x + z * z) / 12,
        izz=mass * (x * x + y * y) / 12))
    print(f'{name}: {100 * x:.1f} x {100 * y:.1f} x {100 * z:.1f} cm')


def main() -> None:
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('source', type=Path, help='folder google_16k of the object')
    parser.add_argument('name', help='name of the model')
    parser.add_argument('--mass', type=float, required=True, help='kg')
    parser.add_argument('--round', action='store_true', help='cylinder instead of a box')
    options = parser.parse_args()
    write_model(options.source, options.name, options.mass, options.round)


if __name__ == '__main__':
    main()
