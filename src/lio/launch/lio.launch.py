from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import os


def generate_launch_description():
    default_config = os.path.join(
        get_package_share_directory("lio"), "config", "lio.yaml"
    )

    config_file = LaunchConfiguration("config_file")

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "config_file",
                default_value=default_config,
                description="Path to the LIO parameter file",
            ),
            Node(
                package="lio",
                executable="lio_node",
                name="lio_node",
                output="screen",
                parameters=[config_file],
            ),
        ]
    )
