"""Launch the robot_localization EKF fusing wheel odometry + IMU."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    cfg = os.path.join(get_package_share_directory("hvs_sensor_fusion"),
                       "config", "ekf.yaml")
    return LaunchDescription([
        Node(
            package="robot_localization",
            executable="ekf_node",
            name="ekf_filter_node",
            output="screen",
            parameters=[cfg],
            remappings=[("odometry/filtered", "odometry/filtered")],
        ),
    ])
