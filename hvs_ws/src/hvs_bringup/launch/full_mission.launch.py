"""Full mission stack: base + localization + Nav2 + waypoints + inspection
+ vegetation. Requires a previously saved map (scripts/save_map.sh).

    ros2 launch hvs_bringup full_mission.launch.py map:=/home/pi/HVS-Bot/maps/substation

Then start a mission (or send START over LoRa from the operator console):
    ros2 service call /hvs/start_mission hvs_interfaces/srv/StartMission \
        "{waypoint_file: '', enable_inspection: true, enable_vegetation: false}"
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    bringup = get_package_share_directory("hvs_bringup")
    params = LaunchConfiguration("params")
    return LaunchDescription([
        DeclareLaunchArgument(
            "params", default_value=os.path.join(bringup, "config", "hvs_params.yaml")),
        DeclareLaunchArgument(
            "map", default_value="/home/pi/HVS-Bot/maps/substation",
            description="serialized slam_toolbox map basename (no extension)"),

        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            os.path.join(bringup, "launch", "robot_base.launch.py")),
            launch_arguments={"params": params}.items()),

        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory("hvs_slam"), "launch", "slam.launch.py")),
            launch_arguments={"mode": "localization",
                              "map": LaunchConfiguration("map")}.items()),

        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory("hvs_navigation"),
            "launch", "navigation.launch.py"))),

        Node(package="hvs_navigation", executable="waypoint_mission",
             name="waypoint_mission", output="screen", parameters=[params]),

        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            os.path.join(bringup, "launch", "inspection.launch.py")),
            launch_arguments={"params": params}.items()),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            os.path.join(bringup, "launch", "vegetation.launch.py")),
            launch_arguments={"params": params}.items()),
    ])
