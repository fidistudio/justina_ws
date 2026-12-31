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

"""Justina in Gazebo: world, robot, ROS bridge, controllers and simulated base."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable,
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node, SetParameter
from launch_ros.substitutions import FindPackageShare
import yaml

ORIGIN = {'x': 0.0, 'y': 0.0, 'yaw': 0.0}


def spawn_justina(context):
    """Spawn Justina at the pose of config/spawn.yaml for the world, or at x/y/yaw."""
    spawn_poses = Path(get_package_share_directory('justina_gazebo'), 'config', 'spawn.yaml')
    world = LaunchConfiguration('world').perform(context)
    pose = ORIGIN | yaml.safe_load(spawn_poses.read_text()).get(world, {})
    # An argument given on the command line wins over the file.
    pose |= {
        key: value
        for key in ORIGIN
        if (value := LaunchConfiguration(key).perform(context))
    }
    return [
        Node(
            package='ros_gz_sim',
            executable='create',
            arguments=[
                '-name', 'justina',
                '-topic', 'robot_description',
                '-z', '0.002',
                '-x', str(pose['x']),
                '-y', str(pose['y']),
                '-Y', str(pose['yaw']),
            ],
            output='screen',
        )
    ]


def spawn_model(item):
    """Spawn an entry of config/objects.yaml."""
    return Node(
        package='ros_gz_sim',
        executable='create',
        name=f"create_{item['name']}",
        arguments=[
            '-name', item['name'],
            '-file', f"model://{item['model']}",
            '-x', str(item['x']),
            '-y', str(item['y']),
            '-z', str(item['z']),
            '-Y', str(item.get('yaw', 0.0)),
        ],
        output='screen',
    )


def spawn_objects(context):
    """Spawn the furniture of config/objects.yaml and then the objects of the scene."""
    objects = Path(get_package_share_directory('justina_gazebo'), 'config', 'objects.yaml')
    world = LaunchConfiguration('world').perform(context)
    scenes = yaml.safe_load(objects.read_text()).get(world, {})
    scene = LaunchConfiguration('scene').perform(context)

    actions = [spawn_model(item) for item in scenes.get(scene, [])]
    for item in reversed(scenes.get('furniture', [])):
        furniture = spawn_model(item)
        # Whatever goes on it waits until it is there.
        actions = [
            furniture,
            RegisterEventHandler(OnProcessExit(target_action=furniture, on_exit=actions)),
        ]
    return actions


def generate_launch_description():
    share = FindPackageShare('justina_gazebo')
    world = PathJoinSubstitution(
        [
            FindPackageShare('justina_gazebo_worlds'),
            'worlds',
            [LaunchConfiguration('world'), '.sdf'],
        ]
    )
    # Gazebo resolves package://justina_description from the folder that contains it.
    robot_path = str(Path(get_package_share_directory('justina_description')).parent)
    # And model://hsr_coke and the like from the models folder.
    models_path = str(Path(get_package_share_directory('justina_gazebo_worlds'), 'models'))

    def gazebo(flags, **condition):
        return IncludeLaunchDescription(
            PathJoinSubstitution(
                [FindPackageShare('ros_gz_sim'), 'launch', 'gz_sim.launch.py']
            ),
            launch_arguments={
                'gz_args': [flags, world],
                'on_exit_shutdown': 'true',
            }.items(),
            **condition,
        )

    headless = LaunchConfiguration('headless')

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'world',
                default_value='biorobotics_lab',
                description='World name (file in justina_gazebo_worlds/worlds)',
            ),
            DeclareLaunchArgument(
                'x', default_value='', description='Spawn X [m]; default from spawn.yaml'
            ),
            DeclareLaunchArgument(
                'y', default_value='', description='Spawn Y [m]; default from spawn.yaml'
            ),
            DeclareLaunchArgument(
                'yaw',
                default_value='',
                description='Spawn heading [rad]; default from spawn.yaml',
            ),
            DeclareLaunchArgument(
                'initial_pose',
                default_value='ready',
                description='Pose of justina_bringup/config/poses.yaml to adopt '
                "after start-up ('' = stay as spawned)",
            ),
            DeclareLaunchArgument(
                'headless',
                default_value='false',
                choices=['true', 'false'],
                description='Run the server without the Gazebo window',
            ),
            DeclareLaunchArgument(
                'objects',
                default_value='true',
                choices=['true', 'false'],
                description='Spawn the loose objects of config/objects.yaml',
            ),
            DeclareLaunchArgument(
                'scene',
                default_value='default',
                description='Which objects of config/objects.yaml, such as pick_and_place',
            ),
            # Every ROS node started below runs on the Gazebo clock.
            SetParameter(name='use_sim_time', value=True),
            AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', robot_path),
            AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', models_path),
            gazebo('-r ', condition=UnlessCondition(headless)),
            gazebo('-r -s --headless-rendering ', condition=IfCondition(headless)),
            IncludeLaunchDescription(
                PathJoinSubstitution(
                    [
                        FindPackageShare('justina_bringup'),
                        'launch',
                        'justina_bringup.launch.py',
                    ]
                ),
                launch_arguments={
                    'use_sim_time': 'true',
                    'hardware': 'gazebo',
                    'initial_pose': LaunchConfiguration('initial_pose'),
                }.items(),
            ),
            OpaqueFunction(function=spawn_justina),
            OpaqueFunction(
                function=spawn_objects, condition=IfCondition(LaunchConfiguration('objects'))
            ),
            Node(
                package='ros_gz_bridge',
                executable='parameter_bridge',
                parameters=[
                    {
                        'config_file': PathJoinSubstitution(
                            [share, 'config', 'bridge.yaml']
                        ),
                    }
                ],
                output='screen',
            ),
            Node(
                package='justina_gazebo',
                executable='cmd_vel_watchdog',
                remappings=[
                    ('cmd_vel_in', '/base/cmd_vel'),
                    ('cmd_vel_out', '/base/cmd_vel_limited'),
                ],
                output='screen',
            ),
        ]
    )
