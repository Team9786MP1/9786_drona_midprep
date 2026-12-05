cmake_minimum_required(VERSION 3.8)
project(drona_interfaces)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/DroneState.msg"
  "msg/SwarmState.msg"
  "msg/DroneReference.msg"
  "msg/SwarmReference.msg"
  "msg/DroneCommand.msg"
  "msg/SwarmCommand.msg"
  "msg/MissionStatus.msg"
  "msg/SafetyStatus.msg"
  "msg/PixelMarker.msg"
  "msg/PixelDetections.msg"
  "msg/DepthMarker.msg"
  "msg/DepthDetections.msg"
  "msg/MissionPlan.msg"
  "msg/PeerState.msg"
  "msg/AgentCommand.msg"
  DEPENDENCIES std_msgs geometry_msgs
)
ament_export_dependencies(rosidl_default_runtime)
ament_package()
