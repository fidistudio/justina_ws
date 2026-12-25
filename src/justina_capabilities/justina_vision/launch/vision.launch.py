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
Start the perception_skills process, with its Skills active by default.

The Skills take their models (see the README) from
$JUSTINA_MODELS_DIR, or ~/justina_models when it is unset. Alone, with Gazebo running:

    ros2 launch justina_vision vision.launch.py use_sim_time:=true map_frame:=odom
"""

import os
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

MODELS_DIR = Path(os.environ.get('JUSTINA_MODELS_DIR', Path.home() / 'justina_models'))


def generate_launch_description() -> LaunchDescription:
    default_params = PathJoinSubstitution(
        [FindPackageShare('justina_vision'), 'config', 'vision.yaml'])
    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=default_params,
                              description='Parameters of the camera source and the Skills'),
        DeclareLaunchArgument('detector_model', default_value=str(MODELS_DIR / 'detector.onnx'),
                              description='ONNX file of tools/export_detector.py'),
        DeclareLaunchArgument('pose_model',
                              default_value=str(MODELS_DIR / 'yolo26m-pose.onnx'),
                              description='YOLO pose model, exported by Ultralytics'),
        DeclareLaunchArgument('face_detector_model',
                              default_value=str(MODELS_DIR / 'face_detection_yunet_2023mar.onnx'),
                              description='YuNet, from the OpenCV Zoo'),
        DeclareLaunchArgument('face_embedder_model',
                              default_value=str(
                                  MODELS_DIR / 'face_recognition_sface_2021dec.onnx'),
                              description='SFace, from the OpenCV Zoo'),
        DeclareLaunchArgument('map_frame', default_value='map',
                              description='Frame of the detections; odom without a map'),
        DeclareLaunchArgument('autostart', default_value='true',
                              description='Configure and activate the Skills right away'),
        DeclareLaunchArgument('use_sim_time', default_value='false',
                              description='Use the Gazebo clock'),
        # One process, several nodes, as in justina_hri: the nodes keep their
        # own names (rgbd_source, detector, detect_objects, perceive_people and
        # perceive_placement) under /perception.
        Node(
            package='justina_vision',
            executable='perception_skills',
            namespace='perception',
            parameters=[
                LaunchConfiguration('params_file'),
                {
                    'model': LaunchConfiguration('detector_model'),
                    'pose_model': LaunchConfiguration('pose_model'),
                    'face_detector_model': LaunchConfiguration('face_detector_model'),
                    'face_embedder_model': LaunchConfiguration('face_embedder_model'),
                    'map_frame': LaunchConfiguration('map_frame'),
                    'use_sim_time': LaunchConfiguration('use_sim_time'),
                },
            ],
            arguments=['--autostart', LaunchConfiguration('autostart')],
            output='screen',
        ),
    ])
