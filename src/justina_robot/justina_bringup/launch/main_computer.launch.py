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
What the main computer adds to the hardware contract on the real robot.

The head camera (an Xtion) is connected to this computer, and twist_mux runs
here. The rest of the contract arrives over ethernet from the Robotino (see
robotino.launch.py). The launch files of navigation and mapping include this
one with hardware:=real.
"""

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

OPTICAL_FRAME = 'camera_color_optical_frame'


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        IncludeLaunchDescription(
            PathJoinSubstitution(
                [FindPackageShare('justina_bringup'), 'launch', 'twist_mux.launch.py'])),
        Node(
            package='openni2_camera',
            executable='openni2_camera_driver',
            name='driver',
            namespace='camera',
            parameters=[{
                # The camera itself aligns the depth to the color image.
                'depth_registration': True,
                'rgb_frame_id': OPTICAL_FRAME,
                'depth_frame_id': OPTICAL_FRAME,
            }],
            remappings=[
                ('rgb/image_raw', 'color/image_raw'),
                ('rgb/camera_info', 'color/camera_info'),
                ('depth/image', 'depth/image_raw'),
            ],
            output='screen',
        ),
    ])
