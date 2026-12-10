"""HVS-Bot base bringup: everything needed to drive and stay safe.

robot_state_publisher (TF from URDF) + Arduino bridge + odometry + command
mux + IMU + EKF + RPLidar + health/obstacle monitors + safety manager +
LoRa operator link + mission manager.

    ros2 launch hvs_bringup robot_base.launch.py
Optional: params:=/path/to/overrides.yaml   lidar_port:=/dev/hvs_lidar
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
    lidar_port = LaunchConfiguration("lidar_port")

    with open(os.path.join(bringup, "config", "hvs_bot.urdf")) as f:
        robot_description = f.read()

    return LaunchDescription([
        DeclareLaunchArgument(
            "params", default_value=os.path.join(bringup, "config", "hvs_params.yaml")),
        DeclareLaunchArgument("lidar_port", default_value="/dev/hvs_lidar"),

        Node(package="robot_state_publisher", executable="robot_state_publisher",
             output="screen",
             parameters=[{"robot_description": robot_description}]),

        # Arduino Mega bridge: motors, encoders, ultrasonics, pump, E-stop
        Node(package="hvs_motor_driver", executable="base_bridge",
             name="base_bridge", output="screen", parameters=[params],
             respawn=True, respawn_delay=2.0),

        Node(package="hvs_control", executable="odometry_node",
             name="odometry_node", output="screen", parameters=[params]),
        Node(package="hvs_control", executable="cmd_mux",
             name="cmd_mux", output="screen", parameters=[params]),

        Node(package="hvs_imu", executable="mpu6050_node",
             name="mpu6050_node", output="screen", parameters=[params],
             respawn=True, respawn_delay=2.0),

        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory("hvs_sensor_fusion"),
            "launch", "sensor_fusion.launch.py"))),

        # SLAMTEC RPLidar A1M8 (rplidar_ros, apt: ros-humble-rplidar-ros)
        Node(package="rplidar_ros", executable="rplidar_node",
             name="rplidar_node", output="screen",
             parameters=[{"serial_port": lidar_port,
                          "serial_baudrate": 115200,     # A1M8
                          "frame_id": "laser",
                          "angle_compensate": True,
                          "scan_mode": "Standard"}],
             respawn=True, respawn_delay=3.0),

        Node(package="hvs_lidar", executable="scan_health",
             name="scan_health", output="screen", parameters=[params]),
        Node(package="hvs_lidar", executable="obstacle_monitor",
             name="obstacle_monitor", output="screen", parameters=[params]),

        Node(package="hvs_safety", executable="safety_manager",
             name="safety_manager", output="screen", parameters=[params],
             respawn=True, respawn_delay=1.0),

        Node(package="hvs_communication", executable="lora_node",
             name="lora_node", output="screen", parameters=[params],
             respawn=True, respawn_delay=2.0),

        Node(package="hvs_mission", executable="mission_manager",
             name="mission_manager", output="screen", parameters=[params]),
    ])
