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
Everything the missions need: the robot, Nav2, the Skills and the executive.

The robot is Gazebo, unless hardware:=real (see the README).

    ros2 launch justina_executive demo.launch.py
    # once Nav2 is active (the robot shows up localized in RViz or the log
    # says 'Managed nodes are active'):
    ros2 action send_goal /executive/run_mission \
        justina_interfaces/action/RunMission "{mission: demo}"
    # or, to tell Justina by voice where to go:
    ros2 action send_goal /executive/run_mission \
        justina_interfaces/action/RunMission "{mission: voice_goto}"
    # or, to look for a coke on the white table (needs detector.onnx, see the README):
    ros2 action send_goal /executive/run_mission \
        justina_interfaces/action/RunMission "{mission: find_object}"
    # or, to take it:
    ros2 action send_goal /executive/run_mission \
        justina_interfaces/action/RunMission "{mission: pick_object}"
    # or, to look around for a person and keep looking at them (see the README):
    ros2 action send_goal /executive/run_mission \
        justina_interfaces/action/RunMission "{mission: find_person}"
    # or, to meet a person and recognize them later:
    ros2 action send_goal /executive/run_mission \
        justina_interfaces/action/RunMission "{mission: meet_person}"
    ros2 action send_goal /executive/run_mission \
        justina_interfaces/action/RunMission "{mission: recognize_person}"
    # or, to find room for one more can next to the drinks of the white table:
    ros2 action send_goal /executive/run_mission \
        justina_interfaces/action/RunMission "{mission: find_space}"
    # or, to tell her an order and hear the plan she makes, without moving:
    ros2 action send_goal /executive/run_mission \
        justina_interfaces/action/RunMission "{mission: understand}"
    # or, to receive two guests, with profile:=hri (see the README):
    ros2 action send_goal /executive/run_mission \
        justina_interfaces/action/RunMission "{mission: hri}"
    # or, to look at the table and the cabinet of Pick and Place, with
    # scene:=pick_and_place:
    ros2 action send_goal /executive/run_mission \
        justina_interfaces/action/RunMission "{mission: pick_and_place}"

Say, Listen, Interpret, Gaze, Manipulation and the perception Skills start unconfigured on
purpose: the executive brings them to what the profile keeps (Gaze and
Manipulation are always hot;
profile:=default makes Say hot and Listen warm), and the missions'
PrepareSkill and ReleaseSkill move them from there. The knowledge base starts
active, like Nav2.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.substitutions import (
    LaunchConfiguration,
    NotEqualsSubstitution,
    PathJoinSubstitution,
)
from launch_ros.actions import SetParameter
from launch_ros.substitutions import FindPackageShare


def include(package: str, launch_file: str, **arguments) -> IncludeLaunchDescription:
    return IncludeLaunchDescription(
        PathJoinSubstitution([FindPackageShare(package), 'launch', launch_file]),
        launch_arguments=arguments.items(),
    )


def generate_launch_description() -> LaunchDescription:
    hardware = LaunchConfiguration('hardware')
    use_sim_time = NotEqualsSubstitution(hardware, 'real')

    return LaunchDescription([
        DeclareLaunchArgument('hardware', default_value='gazebo',
                              choices=['gazebo', 'remote_gazebo', 'real'],
                              description='Where the hardware layer runs, see navigation'),
        DeclareLaunchArgument('world', default_value='biorobotics_lab',
                              description='Gazebo world'),
        DeclareLaunchArgument('scene', default_value='default',
                              description='Objects of the Gazebo world, such as pick_and_place'),
        DeclareLaunchArgument('venue', default_value='biorobotics_lab',
                              description='Venue: Nav2 map and knowledge base arena'),
        DeclareLaunchArgument('profile', default_value='default',
                              description='hot/warm/cold profile of the Skills'),
        # Scoped, so that navigation's own launch arguments stay inside.
        GroupAction([
            include('justina_navigation', 'navigation.launch.py',
                    hardware=hardware, world=LaunchConfiguration('world'),
                    scene=LaunchConfiguration('scene'),
                    venue=LaunchConfiguration('venue')),
        ]),
        GroupAction([
            SetParameter('use_sim_time', use_sim_time),
            include('justina_hri', 'hri.launch.py', autostart='false'),
        ]),
        GroupAction([
            include('justina_reasoning', 'reasoning.launch.py', autostart='false',
                    use_sim_time=use_sim_time),
        ]),
        GroupAction([
            include('justina_gaze', 'gaze.launch.py', autostart='false', hardware=hardware,
                    use_sim_time=use_sim_time),
        ]),
        GroupAction([
            include('justina_manipulation', 'manipulation.launch.py', autostart='false',
                    hardware=hardware, use_sim_time=use_sim_time),
        ]),
        GroupAction([
            include('justina_vision', 'vision.launch.py', autostart='false',
                    use_sim_time=use_sim_time),
        ]),
        GroupAction([
            include('justina_knowledge', 'knowledge.launch.py',
                    venue=LaunchConfiguration('venue'), use_sim_time=use_sim_time),
        ]),
        include('justina_executive', 'executive.launch.py', use_sim_time=use_sim_time,
                profile=LaunchConfiguration('profile')),
    ])
