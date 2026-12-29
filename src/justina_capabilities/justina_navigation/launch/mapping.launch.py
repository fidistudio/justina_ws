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
Map a venue on Setup Day with slam_toolbox. Not a Skill: no Task asks for it.

    ros2 launch justina_navigation mapping.launch.py

Starts only what mapping needs: the hardware layer (Gazebo, with the torso
down), slam_toolbox and RViz to watch the map grow (rviz:=false to skip it,
e.g. over SSH). Drive the robot by hand from another terminal; the
teleop input of twist_mux wins over Nav2:

    ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args \
        -r cmd_vel:=/teleop/cmd_vel -p stamped:=true

Then save the map where navigation.launch.py looks for it:

    ros2 run justina_navigation save_map <venue>
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.substitutions import (
    EqualsSubstitution,
    LaunchConfiguration,
    NotEqualsSubstitution,
    PathJoinSubstitution,
)
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    hardware = LaunchConfiguration('hardware')
    use_sim_time = NotEqualsSubstitution(hardware, 'real')

    return LaunchDescription([
        DeclareLaunchArgument(
            'hardware', default_value='gazebo', choices=['gazebo', 'remote_gazebo', 'real'],
            description='gazebo: start it here; remote_gazebo: it already runs on another '
                        'computer; real: the Robotino runs its own'),
        DeclareLaunchArgument(
            'world', default_value='biorobotics_lab',
            description='Gazebo world, with hardware:=gazebo'),
        DeclareLaunchArgument(
            'rviz', default_value='true', choices=['true', 'false'],
            description='Open RViz to check the map while driving'),
        IncludeLaunchDescription(
            PathJoinSubstitution(
                [FindPackageShare('justina_gazebo'), 'launch', 'sim.launch.py']),
            launch_arguments={
                'world': LaunchConfiguration('world'),
                'initial_pose': 'navigate',
            }.items(),
            condition=IfCondition(EqualsSubstitution(hardware, 'gazebo')),
        ),
        IncludeLaunchDescription(
            PathJoinSubstitution(
                [FindPackageShare('justina_bringup'), 'launch', 'main_computer.launch.py']),
            condition=IfCondition(EqualsSubstitution(hardware, 'real')),
        ),
        IncludeLaunchDescription(
            PathJoinSubstitution(
                [FindPackageShare('slam_toolbox'), 'launch', 'online_async_launch.py']),
            launch_arguments={
                'slam_params_file': PathJoinSubstitution(
                    [FindPackageShare('justina_navigation'), 'config', 'slam_toolbox.yaml']),
                'use_sim_time': use_sim_time,
            }.items(),
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', PathJoinSubstitution(
                [FindPackageShare('justina_navigation'), 'rviz', 'mapping.rviz'])],
            parameters=[{'use_sim_time': use_sim_time}],
            # Qt's high-DPI scaling makes RViz flicker on Ubuntu 26.04.
            additional_env={'QT_ENABLE_HIGHDPI_SCALING': '0'},
            condition=IfCondition(LaunchConfiguration('rviz')),
        ),
    ])
