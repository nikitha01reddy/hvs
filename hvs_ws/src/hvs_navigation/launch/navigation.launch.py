"""Nav2 navigation stack for HVS-Bot.

Brings up controller, planner, behaviors, bt_navigator, waypoint follower
and velocity smoother with HVS-tuned parameters. Localization (map->odom)
is provided by slam_toolbox (hvs_slam slam.launch.py mode:=localization),
so AMCL and map_server are not launched here.

Nav2's velocity output is remapped to cmd_vel_nav; hvs_control.cmd_mux
gates it with the safety manager before it reaches the motors.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

LIFECYCLE_NODES = [
    "controller_server",
    "smoother_server",
    "planner_server",
    "behavior_server",
    "bt_navigator",
    "waypoint_follower",
    "velocity_smoother",
]


def generate_launch_description():
    params = os.path.join(get_package_share_directory("hvs_navigation"),
                          "config", "nav2_params.yaml")
    use_respawn = LaunchConfiguration("use_respawn")
    remap_cmd = [("cmd_vel", "cmd_vel_nav_raw"),
                 ("cmd_vel_smoothed", "cmd_vel_nav")]

    return LaunchDescription([
        SetEnvironmentVariable("RCUTILS_LOGGING_BUFFERED_STREAM", "1"),
        DeclareLaunchArgument("use_respawn", default_value="true"),

        Node(package="nav2_controller", executable="controller_server",
             output="screen", respawn=use_respawn, respawn_delay=2.0,
             parameters=[params],
             remappings=[("cmd_vel", "cmd_vel_nav_raw")]),
        Node(package="nav2_smoother", executable="smoother_server",
             name="smoother_server", output="screen",
             respawn=use_respawn, respawn_delay=2.0, parameters=[params]),
        Node(package="nav2_planner", executable="planner_server",
             name="planner_server", output="screen",
             respawn=use_respawn, respawn_delay=2.0, parameters=[params]),
        Node(package="nav2_behaviors", executable="behavior_server",
             name="behavior_server", output="screen",
             respawn=use_respawn, respawn_delay=2.0, parameters=[params],
             remappings=[("cmd_vel", "cmd_vel_nav")]),
        Node(package="nav2_bt_navigator", executable="bt_navigator",
             name="bt_navigator", output="screen",
             respawn=use_respawn, respawn_delay=2.0, parameters=[params]),
        Node(package="nav2_waypoint_follower", executable="waypoint_follower",
             name="waypoint_follower", output="screen",
             respawn=use_respawn, respawn_delay=2.0, parameters=[params]),
        Node(package="nav2_velocity_smoother", executable="velocity_smoother",
             name="velocity_smoother", output="screen",
             respawn=use_respawn, respawn_delay=2.0, parameters=[params],
             remappings=remap_cmd),
        Node(package="nav2_lifecycle_manager", executable="lifecycle_manager",
             name="lifecycle_manager_navigation", output="screen",
             parameters=[{"autostart": True, "node_names": LIFECYCLE_NODES,
                          "bond_timeout": 8.0}]),
    ])
