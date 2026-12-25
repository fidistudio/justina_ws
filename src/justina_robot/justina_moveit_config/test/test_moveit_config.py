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

from ament_index_python.packages import get_package_share_directory
import yaml

CONFIG = Path(__file__).resolve().parents[1] / 'config'
CONTROLLERS = yaml.safe_load(
    Path(get_package_share_directory('justina_controller_configuration'),
         'config/controllers.yaml').read_text())
SRDF = ElementTree.parse(CONFIG / 'justina.srdf').getroot()


def load(name: str) -> dict:
    return yaml.safe_load((CONFIG / name).read_text())


def urdf() -> ElementTree.Element:
    model = Path(get_package_share_directory('justina_description'), 'robots/justina.urdf.xacro')
    text = subprocess.run(
        ['xacro', str(model)], check=True, capture_output=True, text=True).stdout
    return ElementTree.fromstring(text)


def test_moveit_commands_the_joints_of_each_controller() -> None:
    manager = load('moveit_controllers.yaml')['moveit_simple_controller_manager']

    for name in manager['controller_names']:
        assert manager[name]['joints'] == CONTROLLERS[name]['ros__parameters']['joints']


def test_every_commanded_joint_has_an_acceleration_limit() -> None:
    """Without it MoveIt cannot give times to a trajectory."""
    manager = load('moveit_controllers.yaml')['moveit_simple_controller_manager']
    limits = load('joint_limits.yaml')['joint_limits']
    commanded = {
        joint for name in manager['controller_names'] for joint in manager[name]['joints']}

    assert commanded == {
        joint for joint, limit in limits.items() if limit['has_acceleration_limits']}


def test_limits_are_not_above_those_of_the_urdf() -> None:
    limits = load('joint_limits.yaml')['joint_limits']

    for joint in urdf().findall('joint'):
        if (name := joint.get('name')) in limits:
            assert limits[name]['max_velocity'] <= float(joint.find('limit').get('velocity'))


def test_srdf_only_names_what_the_urdf_has() -> None:
    robot = urdf()
    links = {link.get('name') for link in robot.findall('link')}
    joints = {joint.get('name') for joint in robot.findall('joint')}

    named_links = {
        value
        for element in SRDF.iter()
        for key, value in element.attrib.items()
        if key in ('link1', 'link2', 'base_link', 'tip_link', 'parent_link')
    } | {link.get('name') for link in SRDF.iter('link')}
    named_joints = {
        joint.get('name') for tag in ('joint', 'passive_joint') for joint in SRDF.iter(tag)}

    assert named_links <= links
    assert named_joints <= joints


def test_every_controller_is_a_group() -> None:
    """justina_manipulation names the group after the controller."""
    manager = load('moveit_controllers.yaml')['moveit_simple_controller_manager']
    groups = {group.get('name') for group in SRDF.findall('group')}

    assert {name.removesuffix('_controller') for name in manager['controller_names']} <= groups
    assert 'upper_body' in groups
