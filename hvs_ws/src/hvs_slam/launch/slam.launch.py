"""SLAM launch: mapping mode (default) or localization against a saved map.

Mapping a new substation:
    ros2 launch hvs_slam slam.launch.py
Localization during missions:
    ros2 launch hvs_slam slam.launch.py mode:=localization map:=/path/to/map_serialized
Save a finished map with scripts/save_map.sh.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import LaunchConfigurationEquals
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory("hvs_slam")
    mapping_cfg = os.path.join(share, "config", "slam_toolbox_mapping.yaml")
    local_cfg = os.path.join(share, "config", "slam_toolbox_localization.yaml")

    mode = LaunchConfiguration("mode")
    map_file = LaunchConfiguration("map")

    return LaunchDescription([
        DeclareLaunchArgument("mode", default_value="mapping",
                              description="mapping | localization"),
        DeclareLaunchArgument("map", default_value="",
                              description="serialized map basename (localization mode)"),
        Node(
            package="slam_toolbox",
            executable="async_slam_toolbox_node",
            name="slam_toolbox",
            output="screen",
            parameters=[mapping_cfg],
            condition=LaunchConfigurationEquals("mode", "mapping"),
        ),
        Node(
            package="slam_toolbox",
            executable="localization_slam_toolbox_node",
            name="slam_toolbox",
            output="screen",
            parameters=[local_cfg, {"map_file_name": map_file}],
            condition=LaunchConfigurationEquals("mode", "localization"),
        ),
    ])
