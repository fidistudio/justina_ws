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
Start the Gaze Skill (/gaze), the owner of the head, active by default.

It needs the head controller running, so start the robot or Gazebo first:

    ros2 launch justina_gaze gaze.launch.py use_sim_time:=true
    ros2 action send_goal /gaze justina_interfaces/action/Gaze \
        "{mode: 1, point: {header: {frame_id: base_footprint}, point: {x: 1.0, y: 1.0, z: 0.8}}}"
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import LifecycleNode
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    default_params = PathJoinSubstitution(
        [FindPackageShare('justina_gaze'), 'config', 'gaze.yaml'])
    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=default_params,
                              description='Parameters of Gaze'),
        DeclareLaunchArgument('use_sim_time', default_value='false',
                              description='Use the Gazebo clock'),
        DeclareLaunchArgument('autostart', default_value='true',
                              description='Configure and activate it right away; false when '
                                          'the executive does it'),
        LifecycleNode(
            package='justina_gaze',
            executable='gaze',
            name='gaze',
            namespace='',
            parameters=[LaunchConfiguration('params_file'),
                        {'use_sim_time': LaunchConfiguration('use_sim_time')}],
            autostart=LaunchConfiguration('autostart'),
            output='screen',
        ),
    ])
