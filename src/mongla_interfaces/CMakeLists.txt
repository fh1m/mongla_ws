cmake_minimum_required(VERSION 3.10)
project(mongla_interfaces)

find_package(ament_cmake REQUIRED)
find_package(action_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(vision_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "action/Move.action"
  "msg/MonglaState.msg"
  "msg/MonglaSafety.msg"
  "msg/LocalizationState.msg"
  "msg/FloorHeading.msg"
  "msg/HeadingAnchor.msg"
  "msg/DetectionFrame.msg"
  "msg/TargetPose.msg"
  "msg/TargetCorrespondences.msg"
  "msg/TargetContours.msg"
  "msg/BoardLink.msg"
  "msg/MessageRate.msg"
  "msg/NamedValue.msg"
  "msg/MoveReport.msg"
  "msg/FlowTracks.msg"
  "msg/FloorRead.msg"
  "srv/Helm.srv"
  DEPENDENCIES action_msgs std_msgs vision_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
