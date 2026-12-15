"""Load and activate every controller of Justina."""

from launch import LaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

CONTROLLERS = [
    'joint_state_broadcaster',
    'torso_controller',
    'head_controller',
    'arm_right_controller',
    'arm_left_controller',
    'gripper_right_controller',
    'gripper_left_controller',
]


def generate_launch_description():
    params = PathJoinSubstitution(
        [FindPackageShare('justina_controller_configuration'), 'config', 'controllers.yaml'])

    return LaunchDescription([
        Node(
            package='controller_manager',
            executable='spawner',
            arguments=CONTROLLERS + [
                '--param-file', params, '--controller-manager-timeout', '60'],
            output='screen',
        ),
    ])
