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

from pathlib import Path
import subprocess
from xml.etree import ElementTree

import pytest

PACKAGE_DIR = Path(__file__).resolve().parents[1]
MESH_PREFIX = 'package://justina_description/'


def expand_model(hardware: str = 'gazebo') -> str:
    model = PACKAGE_DIR / 'robots' / 'justina.urdf.xacro'
    return subprocess.run(
        ['xacro', str(model), f'hardware:={hardware}'],
        check=True,
        capture_output=True,
        text=True,
    ).stdout


def test_model_is_a_valid_urdf(tmp_path: Path) -> None:
    urdf = tmp_path / 'justina.urdf'
    urdf.write_text(expand_model())
    subprocess.run(['check_urdf', str(urdf)], check=True)


def test_every_mesh_exists() -> None:
    meshes = ElementTree.fromstring(expand_model()).iter('mesh')

    missing = sorted(
        {
            filename
            for mesh in meshes
            if (filename := mesh.get('filename')) is not None
            and filename.startswith(MESH_PREFIX)
            and not (PACKAGE_DIR / filename.removeprefix(MESH_PREFIX)).is_file()
        }
    )

    assert not missing, f'Missing meshes: {missing}'


@pytest.mark.parametrize('hardware', ['gazebo', 'mock', 'real'])
def test_ros2_control_covers_every_movable_joint(
    hardware: str,
) -> None:
    robot = ElementTree.fromstring(expand_model(hardware))

    movable = {
        name
        for joint in robot.findall('joint')
        if joint.get('type') != 'fixed' and (name := joint.get('name')) is not None
    }

    controlled = [
        name
        for joint in robot.findall('ros2_control/joint')
        if (name := joint.get('name')) is not None
    ]

    assert sorted(controlled) == sorted(movable)


def test_each_gripper_has_a_single_actuator() -> None:
    robot = ElementTree.fromstring(expand_model())

    commanded = [
        name
        for joint in robot.findall('ros2_control/joint')
        if (name := joint.get('name')) is not None
        and joint.find('command_interface') is not None
        and name.startswith('gripper_')
    ]

    assert sorted(commanded) == [
        'gripper_left_left_finger_joint',
        'gripper_right_left_finger_joint',
    ]


def test_no_joint_starts_on_its_limit() -> None:
    """Joints spawn at 0. A limit on that value makes ros2_control clamp every command."""
    robot = ElementTree.fromstring(expand_model())
    margin = 1e-3

    stuck = []

    for joint in robot.findall('joint'):
        if joint.get('type') not in ('revolute', 'prismatic'):
            continue

        limit = joint.find('limit')

        if limit is None:
            continue

        lower = limit.get('lower')
        upper = limit.get('upper')

        if lower is None or upper is None:
            continue

        if not float(lower) + margin <= 0.0 <= float(upper) - margin:
            stuck.append(joint.get('name'))

    assert not stuck, f'Zero must be inside the limits with a margin: {stuck}'
