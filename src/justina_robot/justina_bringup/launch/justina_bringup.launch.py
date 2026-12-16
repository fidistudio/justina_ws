"""Robot description and controllers. Knows nothing about the simulator."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import UnlessCondition
from launch.substitutions import (
    LaunchConfiguration,
    PathJoinSubstitution,
    PythonExpression,
)
from launch_ros.substitutions import FindPackageShare


def include(package, launch_file, **arguments):
    return IncludeLaunchDescription(
        PathJoinSubstitution([FindPackageShare(package), "launch", launch_file]),
        launch_arguments=arguments.items(),
    )


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "use_sim_time", default_value="false", choices=["true", "false"]
            ),
            DeclareLaunchArgument(
                "hardware", default_value="gazebo", choices=["gazebo", "mock"]
            ),
            include(
                "justina_description",
                "robot_state_publisher.launch.py",
                use_sim_time=LaunchConfiguration("use_sim_time"),
                hardware=LaunchConfiguration("hardware"),
            ),
            DeclareLaunchArgument(
                "initial_pose",
                default_value="",
                description="Pose from poses.yaml to adopt once controllers are "
                "active; empty = do not move",
            ),
            include(
                "justina_controller_configuration", "default_controllers.launch.py"
            ),
            IncludeLaunchDescription(
                PathJoinSubstitution(
                    [
                        FindPackageShare("justina_bringup"),
                        "launch",
                        "go_to_pose.launch.py",
                    ]
                ),
                launch_arguments={"pose": LaunchConfiguration("initial_pose")}.items(),
                condition=UnlessCondition(
                    PythonExpression(
                        ["'", LaunchConfiguration("initial_pose"), "' == ''"]
                    )
                ),
            ),
        ]
    )
