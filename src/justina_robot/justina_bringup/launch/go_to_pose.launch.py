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

"""Send a named pose (config/poses.yaml) once the controllers are active."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('pose', default_value='ready', description='Name in poses.yaml'),
        DeclareLaunchArgument(
            'duration', default_value='10.0',
            description='Seconds to reach it; the torso moves at most 0.028 m/s'),
        DeclareLaunchArgument('startup_delay', default_value='3.0',
                              description='Seconds to wait after controllers are active'),
        Node(
            package='justina_bringup',
            executable='go_to_pose',
            name='go_to_pose',
            parameters=[{
                'pose_file': PathJoinSubstitution(
                    [FindPackageShare('justina_bringup'), 'config', 'poses.yaml']),
                'pose': LaunchConfiguration('pose'),
                'duration': LaunchConfiguration('duration'),
                'startup_delay': LaunchConfiguration('startup_delay'),
            }],
            output='screen',
        ),
    ])
