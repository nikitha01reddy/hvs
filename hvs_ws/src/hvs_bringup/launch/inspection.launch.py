"""Inspection payload: RGB camera, pan-tilt head, MLX90640 thermal, recorder."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    bringup = get_package_share_directory("hvs_bringup")
    params = LaunchConfiguration("params")
    return LaunchDescription([
        DeclareLaunchArgument(
            "params", default_value=os.path.join(bringup, "config", "hvs_params.yaml")),
        Node(package="hvs_inspection", executable="camera_node",
             name="camera_node", output="screen", parameters=[params],
             respawn=True, respawn_delay=2.0),
        Node(package="hvs_inspection", executable="pan_tilt_node",
             name="pan_tilt_node", output="screen", parameters=[params]),
        Node(package="hvs_thermal", executable="mlx90640_node",
             name="mlx90640_node", output="screen", parameters=[params],
             respawn=True, respawn_delay=2.0),
        Node(package="hvs_inspection", executable="inspection_recorder",
             name="inspection_recorder", output="screen", parameters=[params]),
    ])
