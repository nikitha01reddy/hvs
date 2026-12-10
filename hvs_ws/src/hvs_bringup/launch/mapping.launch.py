"""Mapping session: base stack + slam_toolbox in mapping mode.

Drive the robot manually (LoRa manual mode or teleop on cmd_vel_manual)
around the substation yard, watch the map grow (RViz on a workstation if
desired — not required on the robot), then save it:
    scripts/save_map.sh substation
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    return LaunchDescription([
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory("hvs_bringup"),
            "launch", "robot_base.launch.py"))),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory("hvs_slam"), "launch", "slam.launch.py")),
            launch_arguments={"mode": "mapping"}.items()),
    ])
