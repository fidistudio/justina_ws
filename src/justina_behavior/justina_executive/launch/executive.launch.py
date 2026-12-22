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


r"""
Start the executive, which serves /executive/run_mission.

    ros2 launch justina_executive executive.launch.py [profile:=low_vram]
    ros2 action send_goal /executive/run_mission \
        justina_interfaces/action/RunMission "{mission: demo}"
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    default_params = PathJoinSubstitution(
        [FindPackageShare('justina_executive'), 'config', 'executive.yaml'])
    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=default_params,
                              description='Parameters of the executive'),
        DeclareLaunchArgument('use_sim_time', default_value='false',
                              description='Use the Gazebo clock'),
        DeclareLaunchArgument('profile', default_value='default',
                              description='hot/warm/cold profile of the Skills (profiles.<name>)'),
        Node(
            package='justina_executive',
            executable='executive',
            name='executive',
            parameters=[
                LaunchConfiguration('params_file'),
                {'use_sim_time': LaunchConfiguration('use_sim_time'),
                 'profile': LaunchConfiguration('profile')},
            ],
            output='screen',
        ),
    ])
