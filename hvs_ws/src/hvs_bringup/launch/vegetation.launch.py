"""Vegetation management: detector + interlocked spray controller.

Spraying stays disabled until the operator sets spray_controller's
operator_authorization parameter true (LoRa VEG_AUTH command or:
  ros2 param set /spray_controller operator_authorization true).
"""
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
        Node(package="hvs_vegetation", executable="vegetation_detector",
             name="vegetation_detector", output="screen", parameters=[params]),
        Node(package="hvs_vegetation", executable="spray_controller",
             name="spray_controller", output="screen", parameters=[params]),
    ])
