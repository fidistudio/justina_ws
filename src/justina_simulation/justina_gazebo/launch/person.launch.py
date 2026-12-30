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
Put a person who walks into the Gazebo world that is already running.

    ros2 launch justina_gazebo person.launch.py speed:=0.4
    ros2 service call /person/walk std_srvs/srv/Trigger   # each call goes and comes back

The person starts and walks as config/person_routes.yaml says for the world.
"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml


def start_person(context):
    """Spawn the person where the route starts, and the node that moves it."""
    world = LaunchConfiguration('world').perform(context)
    routes_file = Path(get_package_share_directory('justina_gazebo'),
                       'config', 'person_routes.yaml')
    x, y = yaml.safe_load(routes_file.read_text())[world][0]
    return [
        Node(
            package='ros_gz_sim',
            executable='create',
            name='create_person',
            arguments=['-world', world, '-name', 'person', '-file', 'model://person_standing',
                       '-x', str(x), '-y', str(y), '-Y', '1.57'],
            output='screen',
        ),
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name='person_bridge',
            arguments=[f'/world/{world}/set_pose@ros_gz_interfaces/srv/SetEntityPose'],
            output='screen',
        ),
        Node(
            package='justina_gazebo',
            executable='person_walker',
            parameters=[{
                'use_sim_time': True,
                'routes_file': str(routes_file),
                'world': world,
                'speed': LaunchConfiguration('speed'),
            }],
            output='screen',
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='biorobotics_lab',
                              description='World that is running'),
        DeclareLaunchArgument('speed', default_value='0.4',
                              description='Speed of the person [m/s]'),
        OpaqueFunction(function=start_person),
    ])
