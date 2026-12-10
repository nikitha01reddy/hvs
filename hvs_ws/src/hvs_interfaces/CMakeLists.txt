cmake_minimum_required(VERSION 3.8)
project(hvs_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/WheelTelemetry.msg"
  "msg/BaseStatus.msg"
  "msg/SafetyStatus.msg"
  "msg/ObstacleReport.msg"
  "msg/ThermalStats.msg"
  "msg/VegetationTarget.msg"
  "msg/VegetationTargetArray.msg"
  "msg/MissionStatus.msg"
  "msg/LoRaStatus.msg"
  "srv/SetPump.srv"
  "srv/SetMode.srv"
  "srv/ResetFaults.srv"
  "srv/StartMission.srv"
  "srv/CaptureInspection.srv"
  "srv/RequestSpray.srv"
  DEPENDENCIES std_msgs geometry_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
