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
Nav2 with a saved map, as the tests run it.

    ros2 launch justina_navigation navigation.launch.py venue:=<venue>

Loads <maps dir>/<venue>/map.yaml, written by save_map on Setup Day
(see mapping.launch.py), or the file given in map:=. The maps dir is
$JUSTINA_MAPS_DIR, or ~/justina_maps when it is unset.

Every node runs in one process, the 'navigation' container, with
intra-process communication. One lifecycle manager brings them up in order
and watches them through bonds; stability_guard, camera_guard and follow_person
(the FollowPerson Skill) are three of them.

The head camera feeds the costmaps through justina_perception, in its own
process: if it stops, the robot waits a few seconds and goes on slowly with
the laser (camera_guard).
"""

import os
from pathlib import Path
from typing import NamedTuple

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.substitutions import (
    EqualsSubstitution,
    IfElseSubstitution,
    LaunchConfiguration,
    NotEqualsSubstitution,
    PathJoinSubstitution,
)
from launch_ros.actions import ComposableNodeContainer, SetParameter
from launch_ros.descriptions import ComposableNode, ParameterFile
from launch_ros.substitutions import FindPackageShare

MAPS_DIR = Path(os.environ.get('JUSTINA_MAPS_DIR', Path.home() / 'justina_maps'))


class ManagedNode(NamedTuple):
    package: str
    plugin: str
    name: str
    remappings: tuple[tuple[str, str], ...] = ()


# Raw commands of the controller and the behaviors go to velocity_smoother.
TO_SMOOTHER = (('cmd_vel', 'cmd_vel_nav'),)

# In the order the lifecycle manager must bring them up.
MANAGED_NODES = (
    ManagedNode('nav2_map_server', 'nav2_map_server::MapServer', 'map_server'),
    ManagedNode('nav2_amcl', 'nav2_amcl::AmclNode', 'amcl'),
    ManagedNode(
        'nav2_controller', 'nav2_controller::ControllerServer', 'controller_server',
        TO_SMOOTHER),
    ManagedNode('nav2_planner', 'nav2_planner::PlannerServer', 'planner_server'),
    ManagedNode(
        'nav2_behaviors', 'behavior_server::BehaviorServer', 'behavior_server', TO_SMOOTHER),
    ManagedNode(
        'nav2_velocity_smoother', 'nav2_velocity_smoother::VelocitySmoother',
        'velocity_smoother', TO_SMOOTHER),
    ManagedNode(
        'nav2_collision_monitor', 'nav2_collision_monitor::CollisionMonitor',
        'collision_monitor'),
    ManagedNode('nav2_bt_navigator', 'nav2_bt_navigator::BtNavigator', 'bt_navigator'),
    ManagedNode('justina_navigation', 'justina_navigation::StabilityGuard', 'stability_guard'),
    ManagedNode('justina_navigation', 'justina_navigation::CameraGuard', 'camera_guard'),
    ManagedNode('justina_navigation', 'justina_navigation::FollowPersonServer', 'follow_person'),
)


def generate_launch_description():
    venue = LaunchConfiguration('venue')
    hardware = LaunchConfiguration('hardware')
    config = PathJoinSubstitution([FindPackageShare('justina_navigation'), 'config'])
    default_params = PathJoinSubstitution([config, 'nav2.yaml'])
    params = ParameterFile(default_params, allow_substs=True)
    # What the real robot does differently; the rest is in the default file.
    robot_params = ParameterFile(
        IfElseSubstitution(
            EqualsSubstitution(hardware, 'real'),
            PathJoinSubstitution([config, 'real_robot.yaml']),
            default_params),
        allow_substs=True,
    )
    use_sim_time = NotEqualsSubstitution(hardware, 'real')
    x, y, yaw = (LaunchConfiguration(name) for name in ('x', 'y', 'yaw'))

    overrides = {
        'map_server': {'yaml_filename': LaunchConfiguration('map')},
        'amcl': {
            'set_initial_pose': True,
            'initial_pose': {'x': x, 'y': y, 'z': 0.0, 'yaw': yaw},
        },
    }
    managed = [
        ComposableNode(
            package=node.package,
            plugin=node.plugin,
            name=node.name,
            parameters=[params, robot_params, overrides.get(node.name, {})],
            remappings=node.remappings,
            extra_arguments=[{'use_intra_process_comms': True}],
        )
        for node in MANAGED_NODES
    ]
    lifecycle_manager = ComposableNode(
        package='nav2_lifecycle_manager',
        plugin='nav2_lifecycle_manager::LifecycleManager',
        name='lifecycle_manager_navigation',
        parameters=[{
            'autostart': True,
            'node_names': [node.name for node in MANAGED_NODES],
        }],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'hardware', default_value='gazebo', choices=['gazebo', 'remote_gazebo', 'real'],
            description='gazebo: start it here; remote_gazebo: it already runs on another '
                        'computer; real: the Robotino runs its own'),
        DeclareLaunchArgument(
            'world', default_value='biorobotics_lab',
            description='Gazebo world, with hardware:=gazebo'),
        DeclareLaunchArgument(
            'scene', default_value='default',
            description='Objects of the Gazebo world, with hardware:=gazebo'),
        DeclareLaunchArgument(
            'venue', default_value='biorobotics_lab', description='Venue whose map to load'),
        DeclareLaunchArgument(
            'map', default_value=[str(MAPS_DIR), '/', venue, '/map.yaml'],
            description='Map file; by default the one save_map wrote for the venue'),
        # The map starts where the robot started mapping, so 0 is right while
        # the robot starts from the same place; in Gazebo, its spawn.yaml pose.
        DeclareLaunchArgument('x', default_value='0.0', description='Start X in the map [m]'),
        DeclareLaunchArgument('y', default_value='0.0', description='Start Y in the map [m]'),
        DeclareLaunchArgument(
            'yaw', default_value='0.0', description='Start heading in the map [rad]'),
        # An include sees every launch argument of this file, so sim.launch.py
        # would take x, y and yaw (the start in the map) as its spawn pose.
        # forwarding=False hands it only these two; it spawns from spawn.yaml.
        GroupAction(
            [
                IncludeLaunchDescription(
                    PathJoinSubstitution(
                        [FindPackageShare('justina_gazebo'), 'launch', 'sim.launch.py']),
                    launch_arguments={'initial_pose': 'navigate'}.items(),
                ),
            ],
            forwarding=False,
            launch_configurations={
                name: LaunchConfiguration(name) for name in ('world', 'scene')},
            condition=IfCondition(EqualsSubstitution(hardware, 'gazebo')),
        ),
        IncludeLaunchDescription(
            PathJoinSubstitution(
                [FindPackageShare('justina_bringup'), 'launch', 'main_computer.launch.py']),
            condition=IfCondition(EqualsSubstitution(hardware, 'real')),
        ),
        GroupAction([
            IncludeLaunchDescription(
                PathJoinSubstitution(
                    [FindPackageShare('justina_perception'), 'launch', 'perception.launch.py']),
                launch_arguments={'use_sim_time': use_sim_time}.items(),
            ),
        ]),
        SetParameter('use_sim_time', use_sim_time),
        ComposableNodeContainer(
            name='navigation',
            namespace='',
            package='rclcpp_components',
            executable='component_container_isolated',
            # controller_server and planner_server create their costmaps inside, so
            # a component's own parameters never reach them; the container's do.
            parameters=[params],
            composable_node_descriptions=[*managed, lifecycle_manager],
            output='screen',
        ),
    ])
