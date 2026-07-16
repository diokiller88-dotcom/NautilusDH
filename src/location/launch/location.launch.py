import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def filtered_library_path():
    excluded = {"/opt/MVS/lib/64", "/opt/MVS/lib/32"}
    paths = os.environ.get("LD_LIBRARY_PATH", "").split(":")
    return ":".join(path for path in paths if path and path not in excluded)


def generate_launch_description():
    share = get_package_share_directory("location")
    default_config = os.path.join(share, "config", "location.yaml")
    default_rviz = os.path.join(share, "rviz", "location.rviz")

    config_file = LaunchConfiguration("config_file")
    mode = LaunchConfiguration("mode")
    use_rviz = LaunchConfiguration("rviz")

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "config_file",
                default_value=default_config,
                description="Path to the location parameter file",
            ),
            DeclareLaunchArgument(
                "mode",
                default_value="offline",
                choices=["online", "offline"],
                description="Localization input mode",
            ),
            DeclareLaunchArgument(
                "rviz",
                default_value="false",
                description="Start RViz with the location display config",
            ),
            Node(
                package="location",
                executable="location_node",
                name="location_node",
                output="screen",
                parameters=[config_file, {"mode": mode}],
                additional_env={"LD_LIBRARY_PATH": filtered_library_path()},
            ),
            Node(
                condition=IfCondition(use_rviz),
                package="rviz2",
                executable="rviz2",
                name="location_rviz",
                output="screen",
                arguments=["-d", default_rviz],
            ),
        ]
    )
