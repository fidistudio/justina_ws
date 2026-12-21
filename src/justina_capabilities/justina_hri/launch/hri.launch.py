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


"""Start the hri process: microphone, Say and Listen, configured and active by default."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    default_params = PathJoinSubstitution([FindPackageShare('justina_hri'), 'config', 'hri.yaml'])
    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=default_params,
                              description='Parameters of Say, Listen and the microphone'),
        DeclareLaunchArgument('autostart', default_value='true',
                              description='Configure and activate Say and Listen right away'),
        # One process, several nodes, so this is a plain Node action: the
        # process itself brings its Skills up when autostart is true. The
        # nodes keep their own names (say, listen, audio_capture) under /hri.
        Node(
            package='justina_hri',
            executable='hri',
            namespace='hri',
            parameters=[LaunchConfiguration('params_file')],
            arguments=['--autostart', LaunchConfiguration('autostart')],
            output='screen',
        ),
    ])
