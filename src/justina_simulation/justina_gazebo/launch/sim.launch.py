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

"""Justina in Gazebo: world, robot, ROS bridge, controllers and simulated base."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable,
    DeclareLaunchArgument,
    IncludeLaunchDescription,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node, SetParameter
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    share = FindPackageShare('justina_gazebo')
    world = PathJoinSubstitution(
        [
            FindPackageShare('justina_gazebo_worlds'),
            'worlds',
            [LaunchConfiguration('world'), '.sdf'],
        ]
    )
    # Gazebo resolves package://justina_description from the folder that contains it.
    model_path = str(Path(get_package_share_directory('justina_description')).parent)

    def gazebo(flags, **condition):
        return IncludeLaunchDescription(
            PathJoinSubstitution(
                [FindPackageShare('ros_gz_sim'), 'launch', 'gz_sim.launch.py']
            ),
            launch_arguments={
                'gz_args': [flags, world],
                'on_exit_shutdown': 'true',
            }.items(),
            **condition,
        )

    headless = LaunchConfiguration('headless')

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'world',
                default_value='biorobotics_lab',
                description='World name (file in justina_gazebo_worlds/worlds)',
            ),
            DeclareLaunchArgument('x', default_value='0.0', description='Spawn X [m]'),
            DeclareLaunchArgument('y', default_value='0.0', description='Spawn Y [m]'),
            DeclareLaunchArgument(
                'yaw', default_value='0.0', description='Spawn heading [rad]'
            ),
            DeclareLaunchArgument(
                'initial_pose',
                default_value='ready',
                description='Pose of justina_bringup/config/poses.yaml to adopt '
                "after start-up ('' = stay as spawned)",
            ),
            DeclareLaunchArgument(
                'headless',
                default_value='false',
                choices=['true', 'false'],
                description='Run the server without the Gazebo window',
            ),
            # Every ROS node started below runs on the Gazebo clock.
            SetParameter(name='use_sim_time', value=True),
            AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', model_path),
            gazebo('-r ', condition=UnlessCondition(headless)),
            gazebo('-r -s --headless-rendering ', condition=IfCondition(headless)),
            IncludeLaunchDescription(
                PathJoinSubstitution(
                    [
                        FindPackageShare('justina_bringup'),
                        'launch',
                        'justina_bringup.launch.py',
                    ]
                ),
                launch_arguments={
                    'use_sim_time': 'true',
                    'hardware': 'gazebo',
                    'initial_pose': LaunchConfiguration('initial_pose'),
                }.items(),
            ),
            Node(
                package='ros_gz_sim',
                executable='create',
                arguments=[
                    '-name',
                    'justina',
                    '-topic',
                    'robot_description',
                    '-z',
                    '0.002',
                    '-x',
                    LaunchConfiguration('x'),
                    '-y',
                    LaunchConfiguration('y'),
                    '-Y',
                    LaunchConfiguration('yaw'),
                ],
                output='screen',
            ),
            Node(
                package='ros_gz_bridge',
                executable='parameter_bridge',
                parameters=[
                    {
                        'config_file': PathJoinSubstitution(
                            [share, 'config', 'bridge.yaml']
                        ),
                    }
                ],
                output='screen',
            ),
            Node(
                package='justina_gazebo',
                executable='cmd_vel_watchdog',
                remappings=[
                    ('cmd_vel_in', '/base/cmd_vel'),
                    ('cmd_vel_out', '/base/cmd_vel_limited'),
                ],
                output='screen',
            ),
        ]
    )
