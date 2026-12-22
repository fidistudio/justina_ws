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

"""
Start the point cloud pipeline: /perception/points_filtered, active by default.

navigation.launch.py already includes it. Alone, with the robot or Gazebo running:

    ros2 launch justina_perception perception.launch.py use_sim_time:=true
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import LifecycleNode
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false',
                              description='Use the Gazebo clock'),
        LifecycleNode(
            package='justina_perception',
            executable='points_filter',
            name='points_filter',
            namespace='',
            parameters=[
                PathJoinSubstitution(
                    [FindPackageShare('justina_perception'), 'config', 'perception.yaml']),
                {'use_sim_time': LaunchConfiguration('use_sim_time')},
            ],
            autostart=True,
            output='screen',
        ),
    ])
