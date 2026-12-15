"""Publish the TF tree of Justina from its xacro model."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    model = PathJoinSubstitution(
        [FindPackageShare('justina_description'), 'robots', 'justina.urdf.xacro'])

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time', default_value='false', choices=['true', 'false'],
            description='Use the simulation clock'),
        DeclareLaunchArgument(
            'hardware', default_value='gazebo', choices=['gazebo', 'mock'],
            description='ros2_control backend written into the model'),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{
                'robot_description': ParameterValue(
                    Command([
                        'xacro ', model, ' hardware:=', LaunchConfiguration('hardware')]),
                    value_type=str),
                'use_sim_time': LaunchConfiguration('use_sim_time'),
            }],
            output='screen',
        ),
    ])
