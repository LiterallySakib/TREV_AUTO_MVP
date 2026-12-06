cmake_minimum_required(VERSION 3.18)
project(fsds_perception_msgs)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  msg/GroundFiltered.msg
  msg/ConeFiltered.msg
  msg/LidarCones.msg
  msg/MonoCones.msg
  msg/StereoCones.msg
  msg/EkfCones.msg
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
