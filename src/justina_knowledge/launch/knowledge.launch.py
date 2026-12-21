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

"""Start the knowledge base (/knowledge) with the arena of a venue, active."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import LifecycleNode
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    default_arena = PathJoinSubstitution([
        FindPackageShare('justina_knowledge'), 'config', 'arenas',
        [LaunchConfiguration('venue'), '.yaml']])
    default_params = PathJoinSubstitution([
        FindPackageShare('justina_knowledge'), 'config', 'knowledge.yaml'])
    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=default_params,
                              description='Parameters of the knowledge base'),
        DeclareLaunchArgument('venue', default_value='biorobotics_lab',
                              description='Arena file in share/justina_knowledge/config/arenas'),
        DeclareLaunchArgument('arena_file', default_value=default_arena,
                              description='Arena YAML; overrides venue'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        # Like Nav2, the knowledge base starts with the robot: it is not a
        # Skill that a Task prepares.
        LifecycleNode(
            package='justina_knowledge',
            executable='knowledge',
            name='knowledge',
            namespace='',
            parameters=[LaunchConfiguration('params_file'),
                        {'arena_file': LaunchConfiguration('arena_file'),
                         'use_sim_time': LaunchConfiguration('use_sim_time')}],
            autostart=True,
            output='screen',
        ),
    ])
