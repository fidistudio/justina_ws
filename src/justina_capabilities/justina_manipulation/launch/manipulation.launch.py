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
Start the Manipulation Skill (/manipulation) and move_group, which plans for it.

It needs the controllers running, so start the robot or Gazebo first:

    ros2 launch justina_manipulation manipulation.launch.py use_sim_time:=true
    ros2 action send_goal /manipulation/move_to_named_pose \
        justina_interfaces/action/MoveToNamedPose "{name: greet}"
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.substitutions import (
    EqualsSubstitution,
    IfElseSubstitution,
    LaunchConfiguration,
    PathJoinSubstitution,
)
from launch_ros.actions import LifecycleNode
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    config = PathJoinSubstitution([FindPackageShare('justina_manipulation'), 'config'])
    default_params = PathJoinSubstitution([config, 'manipulation.yaml'])
    # What the real robot does differently; the rest is in the default file.
    robot_params = IfElseSubstitution(
        EqualsSubstitution(LaunchConfiguration('hardware'), 'real'),
        PathJoinSubstitution([config, 'real_robot.yaml']),
        default_params)
    poses = PathJoinSubstitution([FindPackageShare('justina_bringup'), 'config', 'poses.yaml'])
    use_sim_time = LaunchConfiguration('use_sim_time')
    return LaunchDescription([
        DeclareLaunchArgument('hardware', default_value='gazebo',
                              choices=['gazebo', 'remote_gazebo', 'real'],
                              description='Where the hardware layer runs'),
        DeclareLaunchArgument('params_file', default_value=robot_params,
                              description='Parameters of Manipulation, over the default ones'),
        DeclareLaunchArgument('use_sim_time', default_value='false',
                              description='Use the Gazebo clock'),
        DeclareLaunchArgument('autostart', default_value='true',
                              description='Configure and activate it right away; false when '
                                          'the executive does it'),
        IncludeLaunchDescription(
            PathJoinSubstitution(
                [FindPackageShare('justina_moveit_config'), 'launch', 'move_group.launch.py']),
            launch_arguments={'use_sim_time': use_sim_time}.items(),
        ),
        LifecycleNode(
            package='justina_manipulation',
            executable='manipulation',
            name='manipulation',
            namespace='',
            parameters=[default_params, LaunchConfiguration('params_file'),
                        {'use_sim_time': use_sim_time, 'poses_file': poses}],
            autostart=LaunchConfiguration('autostart'),
            output='screen',
        ),
    ])
