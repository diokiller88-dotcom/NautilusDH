import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default_config = os.path.join(
        get_package_share_directory("planner"), "config", "planner.yaml"
    )

    config_file = LaunchConfiguration("config_file")
    map_file = LaunchConfiguration("map_file")

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "config_file",
                default_value=default_config,
                description="Path to the planner parameter file",
            ),
            DeclareLaunchArgument(
                "map_file",
                default_value="map.pgm",
                description="Absolute path or filename under data/occmap",
            ),
            Node(
                package="planner",
                executable="planner_node",
                name="planner_node",
                output="screen",
                parameters=[config_file, {"map_file": map_file}],
            ),
        ]
    )
