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


"""Start the reasoning process: llm_server, configured and active by default."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    default_params = PathJoinSubstitution(
        [FindPackageShare('justina_reasoning'), 'config', 'reasoning.yaml'])
    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=default_params,
                              description='Parameters of llm_server'),
        DeclareLaunchArgument('use_sim_time', default_value='false',
                              description='Use the Gazebo clock'),
        DeclareLaunchArgument('autostart', default_value='true',
                              description='Configure and activate llm_server right away'),
        # The process itself brings llm_server up when autostart is true.
        Node(
            package='justina_reasoning',
            executable='reasoning',
            namespace='reasoning',
            parameters=[LaunchConfiguration('params_file'),
                        {'use_sim_time': LaunchConfiguration('use_sim_time')}],
            arguments=['--autostart', LaunchConfiguration('autostart')],
            output='screen',
        ),
    ])
