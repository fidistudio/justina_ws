"""Send a named pose (config/poses.yaml) once the controllers are active."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('pose', default_value='ready', description='Name in poses.yaml'),
        DeclareLaunchArgument('duration', default_value='5.0', description='Seconds to reach it'),
        DeclareLaunchArgument('startup_delay', default_value='3.0',
                              description='Seconds to wait after controllers are active'),
        Node(
            package='justina_bringup',
            executable='go_to_pose.py',
            name='go_to_pose',
            parameters=[{
                'pose_file': PathJoinSubstitution(
                    [FindPackageShare('justina_bringup'), 'config', 'poses.yaml']),
                'pose': LaunchConfiguration('pose'),
                'duration': LaunchConfiguration('duration'),
                'startup_delay': LaunchConfiguration('startup_delay'),
            }],
            output='screen',
        ),
    ])
