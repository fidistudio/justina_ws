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
Hardware layer that runs on the PC of the Robotino, inside its own image.

    ros2 launch justina_bringup robotino.launch.py

It serves the hardware contract (see the README) to the main computer, which
starts main_computer.launch.py: the base with its brake, the laser, the model
and the controllers, which move the torso, the arms and the head. The grippers
are still mock ones: they echo their commands back and move nothing.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.substitutions import (
    EqualsSubstitution,
    IfElseSubstitution,
    LaunchConfiguration,
    PathJoinSubstitution,
)
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def include(package: str, launch_file: str, **arguments) -> IncludeLaunchDescription:
    return IncludeLaunchDescription(
        PathJoinSubstitution([FindPackageShare(package), 'launch', launch_file]),
        launch_arguments=arguments.items(),
    )


def generate_launch_description() -> LaunchDescription:
    joints = LaunchConfiguration('joints')

    return LaunchDescription([
        DeclareLaunchArgument(
            'base', default_value='true', choices=['true', 'false'],
            description='Start the driver of the wheels; false where there is no Robotino'),
        DeclareLaunchArgument(
            'laser', default_value='true', choices=['true', 'false'],
            description='Start the Hokuyo; false where there is none'),
        DeclareLaunchArgument(
            'joints', default_value='real', choices=['real', 'passive', 'mock'],
            description='passive only reads the motors, to move them by hand; mock where '
                        'there are none, the joints echo their commands'),
        Node(
            package='justina_base',
            executable='robotino_driver',
            name='robotino_driver',
            namespace='base',
            parameters=[PathJoinSubstitution(
                [FindPackageShare('justina_base'), 'config', 'robotino_driver.yaml'])],
            # It activates itself, also when it dies and starts again.
            respawn=True,
            respawn_delay=1.0,
            condition=IfCondition(LaunchConfiguration('base')),
            output='screen',
        ),
        include('justina_description', 'robot_state_publisher.launch.py',
                hardware=IfElseSubstitution(EqualsSubstitution(joints, 'mock'), 'mock', 'real')),
        Node(
            package='controller_manager',
            executable='ros2_control_node',
            parameters=[PathJoinSubstitution([
                FindPackageShare('justina_bringup'), 'config',
                IfElseSubstitution(
                    EqualsSubstitution(joints, 'passive'),
                    'controller_manager_passive.yaml', 'controller_manager.yaml')])],
            output='screen',
        ),
        include('justina_controller_configuration', 'default_controllers.launch.py'),
        Node(
            package='urg_node',
            executable='urg_node_driver',
            name='urg_node',
            parameters=[PathJoinSubstitution(
                [FindPackageShare('justina_bringup'), 'config', 'laser.yaml'])],
            remappings=[('scan', '/base/scan')],
            condition=IfCondition(LaunchConfiguration('laser')),
            output='screen',
        ),
    ])
