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

"""Start move_group, which plans the motions of the arms and the torso and executes them."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description() -> LaunchDescription:
    moveit_config = (
        MoveItConfigsBuilder('justina').planning_pipelines(pipelines=['ompl']).to_moveit_configs())
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false',
                              description='Use the Gazebo clock'),
        Node(
            package='moveit_ros_move_group',
            executable='move_group',
            parameters=[
                moveit_config.to_dict(),
                {
                    'use_sim_time': LaunchConfiguration('use_sim_time'),
                    # For RViz and for whoever plans without these files.
                    'publish_robot_description_semantic': True,
                },
            ],
            output='screen',
        ),
    ])
