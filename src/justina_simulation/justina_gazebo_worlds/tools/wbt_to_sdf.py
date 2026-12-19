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

"""Convert the static scenery of a Webots world (.wbt) into a Gazebo SDF world.

Only Solid nodes inside the group given by --group are converted. Mesh URLs are kept
as written in the .wbt, so the SDF must live next to the same ../models folder.
Every Solid becomes a static model: Webots Solids without physics do not move either.
"""

import argparse
import math
import re
from dataclasses import dataclass, field
from pathlib import Path

TOKEN = re.compile(r'#[^\n]*|"(?:[^"\\]|\\.)*"|[{}\[\]]|[^\s{}\[\]"]+')


@dataclass
class Node:
    type: str
    def_name: str = ""
    fields: dict = field(default_factory=dict)


class Parser:
    def __init__(self, text: str):
        self.tokens = [t for t in TOKEN.findall(text) if not t.startswith("#")]
        self.pos = 0

    def peek(self) -> str | None:
        return self.tokens[self.pos] if self.pos < len(self.tokens) else None

    def take(self) -> str:
        token = self.peek()

        if token is None:
            raise ValueError("Unexpected end of file")

        self.pos += 1
        return token

    @staticmethod
    def is_number(token: str | None) -> bool:
        if token is None:
            return False

        try:
            float(token)
            return True
        except ValueError:
            return False

    def parse_file(self):
        nodes = []

        while self.peek() is not None:
            if self.peek() == "EXTERNPROTO":
                self.take()
                self.take()
            else:
                nodes.append(self.parse_node())

        return nodes

    def parse_node(self):
        def_name = ""

        if self.peek() == "DEF":
            self.take()
            def_name = self.take()

        node = Node(self.take(), def_name)

        if self.take() != "{":
            raise ValueError(f'Expected "{{" after node type {node.type}')

        while self.peek() != "}":
            if self.peek() is None:
                raise ValueError(f"Unexpected end of file inside node {node.type}")

            name = self.take()
            node.fields[name] = self.parse_value()

        self.take()
        return node

    def parse_value(self):
        token = self.peek()

        if token is None:
            raise ValueError("Unexpected end of file while parsing value")

        if token == "[":
            self.take()
            items = []

            while self.peek() != "]":
                if self.peek() is None:
                    raise ValueError("Unexpected end of file inside list")

                items.append(self.parse_value())

            self.take()
            return items

        if token.startswith('"'):
            return self.take()[1:-1]

        if self.is_number(token):
            numbers = []

            while self.is_number(self.peek()):
                numbers.append(float(self.take()))

            return numbers

        if token in ("TRUE", "FALSE"):
            return self.take() == "TRUE"

        return self.parse_node()


def find_group(nodes, name):
    stack = list(nodes)

    while stack:
        node = stack.pop()

        if isinstance(node, Node):
            if node.def_name == name:
                return node

            stack += list(node.fields.values())

        elif isinstance(node, list):
            stack += node

    raise SystemExit(f"Group {name} not found")


def solids(node):
    for child in node.fields.get("children", []):
        if child.type == "Solid":
            yield child

        elif child.type == "Group":
            yield from solids(child)


def rotation_to_rpy(axis_angle):
    x, y, z, angle = axis_angle

    norm = math.sqrt(x * x + y * y + z * z)

    if norm == 0:
        return 0.0, 0.0, 0.0

    x, y, z = x / norm, y / norm, z / norm

    c, s = math.cos(angle), math.sin(angle)

    r31 = x * z * (1 - c) - y * s
    r32 = y * z * (1 - c) + x * s
    r33 = c + z * z * (1 - c)

    r21 = x * y * (1 - c) + z * s
    r11 = c + x * x * (1 - c)

    return (
        math.atan2(r32, r33),
        -math.asin(max(-1.0, min(1.0, r31))),
        math.atan2(r21, r11),
    )


def mesh_geometry(url):
    return f"<geometry><mesh><uri>{url}</uri></mesh></geometry>"


def convert_solid(solid, used_names):
    fields = solid.fields

    name = re.sub(r"\W", "_", fields["name"])

    while name in used_names:
        name += "_"

    used_names.add(name)

    x, y, z = fields.get("translation", [0.0, 0.0, 0.0])

    rpy = rotation_to_rpy(fields.get("rotation", [0.0, 0.0, 1.0, 0.0]))

    pose = f"{x:.6g} {y:.6g} {z:.6g} {rpy[0]:.6g} {rpy[1]:.6g} {rpy[2]:.6g}"

    visual = ""
    collision = ""

    for child in fields.get("children", []):
        if child.type == "CadShape":
            visual = mesh_geometry(child.fields["url"][0])

        elif child.type == "Shape" and child.fields["geometry"].type == "Plane":
            sx, sy = child.fields["geometry"].fields["size"]

            color = (
                " ".join(
                    f"{c:g}" for c in child.fields["appearance"].fields["baseColor"]
                )
                + " 1"
            )

            visual = (
                f"<geometry><plane><normal>0 0 1</normal>"
                f"<size>{sx:g} {sy:g}</size></plane></geometry>"
                f"<material><ambient>{color}</ambient>"
                f"<diffuse>{color}</diffuse></material>"
            )

    bounding = fields.get("boundingObject")

    if bounding is not None and bounding.type == "Mesh" and bounding.fields["url"][0]:
        collision = (
            f'<collision name="collision">'
            f"{mesh_geometry(bounding.fields['url'][0])}"
            f"</collision>"
        )

    elif bounding is not None and bounding.type == "Plane":
        sx, sy = bounding.fields["size"]

        # Webots hides the plane 1 cm under the floor mesh;
        # here the collision is the floor.
        collision = (
            f'<collision name="collision">'
            f"<pose>0 0 {-z:g} 0 0 0</pose>"
            f"<geometry><plane>"
            f"<normal>0 0 1</normal>"
            f"<size>{sx:g} {sy:g}</size>"
            f"</plane></geometry>"
            f"</collision>"
        )

    visual_xml = f'<visual name="visual">{visual}</visual>' if visual else ""

    return f'''    <model name="{name}">
      <static>true</static>
      <pose>{pose}</pose>
      <link name="link">
        {visual_xml}
        {collision}
      </link>
    </model>
'''


HEADER = """<?xml version="1.0"?>
<!-- Generated by tools/wbt_to_sdf.py from {source}. Edit the .wbt or the script, not this file. -->
<sdf version="1.9">
  <world name="{world}">
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>

    <scene>
      <ambient>0.6 0.6 0.6 1</ambient>
      <background>0.8 0.85 0.9 1</background>
    </scene>

    <light type="directional" name="sun">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.7 0.7 0.7 1</diffuse>
      <direction>-0.4 0.2 -0.9</direction>
    </light>

"""


def main():
    parser = argparse.ArgumentParser(description=__doc__)

    parser.add_argument("wbt", type=Path)
    parser.add_argument("sdf", type=Path)

    parser.add_argument(
        "--group",
        default="BioRoboticsLab_Mesh",
        help="DEF name of the group to convert",
    )

    parser.add_argument("--world", default="biorobotics_lab")

    args = parser.parse_args()

    group = find_group(Parser(args.wbt.read_text()).parse_file(), args.group)

    used = set()

    models = "".join(convert_solid(s, used) for s in solids(group))

    args.sdf.write_text(
        HEADER.format(source=args.wbt.name, world=args.world)
        + models
        + "  </world>\n</sdf>\n"
    )

    print(f"{len(used)} models written to {args.sdf}")


if __name__ == "__main__":
    main()
