cmake_minimum_required(VERSION 3.8)
project(dyknow_qoi_interfaces)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(dyknow_interfaces REQUIRED)

set(msg_files
  "msg/EpisodeMeta.msg"
  "msg/QoITarget.msg"
  "msg/Quality.msg"
  "msg/StochasticQuality.msg"
  "msg/TargetDetection.msg"
)

set(srv_files
  "srv/AddQoITarget.srv"
  "srv/ManageMonitor.srv"
)

rosidl_generate_interfaces(${PROJECT_NAME}
  ${msg_files}
  ${srv_files}
  DEPENDENCIES builtin_interfaces geometry_msgs dyknow_interfaces
)

ament_export_dependencies(rosidl_default_runtime)

ament_package()
