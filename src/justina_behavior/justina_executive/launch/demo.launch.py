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
Everything the demo mission needs in Gazebo: simulation, Nav2, Say and the executive.

    ros2 launch justina_executive demo.launch.py
    # once Nav2 is active (the robot shows up localized in RViz or the log
    # says 'Managed nodes are active'):
    ros2 action send_goal /executive/run_mission \
        justina_interfaces/action/RunMission "{mission: demo}"

Say starts unconfigured on purpose: the mission's PrepareSkill brings it up.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import SetParameter
from launch_ros.substitutions import FindPackageShare


def include(package: str, launch_file: str, **arguments) -> IncludeLaunchDescription:
    return IncludeLaunchDescription(
        PathJoinSubstitution([FindPackageShare(package), 'launch', launch_file]),
        launch_arguments=arguments.items(),
    )


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='biorobotics_lab',
                              description='Gazebo world'),
        DeclareLaunchArgument('venue', default_value='biorobotics_lab',
                              description='Venue whose map Nav2 loads'),
        # Scoped, so that navigation's own launch arguments stay inside.
        GroupAction([
            include('justina_navigation', 'navigation.launch.py',
                    world=LaunchConfiguration('world'), venue=LaunchConfiguration('venue')),
        ]),
        GroupAction([
            SetParameter('use_sim_time', True),
            include('justina_hri', 'say.launch.py', autostart='false'),
        ]),
        include('justina_executive', 'executive.launch.py', use_sim_time='true'),
    ])
