from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    params_file = LaunchConfiguration("params_file")

    declare_params_file_cmd = DeclareLaunchArgument(
        "params_file",
        default_value=PathJoinSubstitution(
            [FindPackageShare("sentry_robot_comm"), "config", "params.yaml"]
        ),
        description="Full path to the parameter file",
    )

    serial_bridge_node = Node(
        package="sentry_robot_comm",
        executable="serial_bridge",
        name="sentry_serial_bridge",
        output="screen",
        parameters=[params_file],
    )

    ld = LaunchDescription()
    ld.add_action(declare_params_file_cmd)
    ld.add_action(serial_bridge_node)
    return ld
