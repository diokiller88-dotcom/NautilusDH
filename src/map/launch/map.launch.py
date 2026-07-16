import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def filtered_library_path():
    excluded = {"/opt/MVS/lib/64", "/opt/MVS/lib/32"}
    paths = os.environ.get("LD_LIBRARY_PATH", "").split(":")
    return ":".join(path for path in paths if path and path not in excluded)


def generate_launch_description():
    default_config = os.path.join(
        get_package_share_directory("map"), "config", "map.yaml"
    )

    config_file = LaunchConfiguration("config_file")
    mode = LaunchConfiguration("mode")

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "config_file",
                default_value=default_config,
                description="Path to the map parameter file",
            ),
            DeclareLaunchArgument(
                "mode",
                default_value="offline",
                choices=["online", "offline"],
                description="Point-cloud input mode",
            ),
            Node(
                package="map",
                executable="map_node",
                name="map_node",
                output="screen",
                parameters=[config_file, {"mode": mode}],
                additional_env={"LD_LIBRARY_PATH": filtered_library_path()},
            ),
        ]
    )
