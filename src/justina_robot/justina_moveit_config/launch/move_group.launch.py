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

"""Start move_group, which plans the motions of the arms and the torso and executes them."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description() -> LaunchDescription:
    moveit_config = (
        MoveItConfigsBuilder('justina')
        # Pilz moves the joints straight to their target, always the same way.
        .planning_pipelines(
            default_planning_pipeline='ompl',
            pipelines=['ompl', 'pilz_industrial_motion_planner'])
        .pilz_cartesian_limits()
        .sensors_3d()
        .to_moveit_configs()
    )
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false',
                              description='Use the Gazebo clock'),
        Node(
            package='moveit_ros_move_group',
            executable='move_group',
            parameters=[
                moveit_config.to_dict(),
                {
                    'use_sim_time': LaunchConfiguration('use_sim_time'),
                    # A frame that stays while the robot drives.
                    'octomap_frame': 'odom',
                    'octomap_resolution': 0.02,  # m
                    # m around the robot, only against what is not the robot: the
                    # camera and the arms are not exact.
                    'robot_description_planning.default_robot_padding': 0.02,
                    # The controllers settle up to 0.02 rad away from the end of a
                    # trajectory and take up to 1 s to do it (controllers.yaml).
                    'trajectory_execution.allowed_start_tolerance': 0.03,
                    'trajectory_execution.allowed_goal_duration_margin': 1.5,
                    # Rounds the corners of the plans less, closer to what was checked.
                    'ompl.path_tolerance': 0.03,
                    # Checks the arms and the torso together every 3 cm of joint motion or
                    # so: with the default it goes through the corners of the body.
                    'ompl.upper_body.longest_valid_segment_fraction': 0.002,
                    # For RViz and for whoever plans without these files.
                    'publish_robot_description_semantic': True,
                },
            ],
            output='screen',
        ),
    ])
