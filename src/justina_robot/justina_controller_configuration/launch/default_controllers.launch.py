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
Load and activate every controller of Justina.

Each one has its own spawner: when a part of the robot is missing, such as an
arm that is unplugged, the controllers of the rest still start.
"""

from launch import LaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

CONTROLLERS = [
    'joint_state_broadcaster',
    'torso_controller',
    'head_controller',
    'arm_right_controller',
    'arm_left_controller',
    'gripper_right_controller',
    'gripper_left_controller',
]


def generate_launch_description():
    params = PathJoinSubstitution(
        [FindPackageShare('justina_controller_configuration'), 'config', 'controllers.yaml'])

    return LaunchDescription([
        Node(
            package='controller_manager',
            executable='spawner',
            # They wait for their turn in a lock that all the spawners share.
            name=f'spawner_{controller}',
            arguments=[
                controller,
                '--param-file', params, '--controller-manager-timeout', '60'],
            output='screen',
        )
        for controller in CONTROLLERS
    ])
