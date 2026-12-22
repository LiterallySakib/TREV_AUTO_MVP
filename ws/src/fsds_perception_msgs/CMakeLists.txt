cmake_minimum_required(VERSION 3.18)
project(fsds_perception_msgs)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(fs_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  msg/GroundFiltered.msg
  msg/ConeFiltered.msg
  msg/LidarCones.msg
  msg/MonoCones.msg
  msg/StereoCones.msg
  msg/ConeDetections.msg
  DEPENDENCIES std_msgs fs_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
