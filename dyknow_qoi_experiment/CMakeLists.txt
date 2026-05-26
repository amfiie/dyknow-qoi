cmake_minimum_required(VERSION 3.8)
project(dyknow_qoi_experiment)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(dyknow_node REQUIRED)
find_package(dyknow_analytics REQUIRED)
find_package(composition_interfaces REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED)
find_package(dyknow_qoi_manager REQUIRED)
find_package(dyknow_qoi_monitor REQUIRED)
find_package(dyknow_qoi_interfaces REQUIRED)
find_package(pluginlib REQUIRED)
find_package(ament_index_cpp REQUIRED)

# Declare a shared library
add_library(${PROJECT_NAME} SHARED
  src/camera_source.cpp
  src/image_filter_sink.cpp
  src/inliers_extractor_plugin.cpp
  src/sift_matcher_sink.cpp
)

target_include_directories(${PROJECT_NAME} 
PUBLIC
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include>"
) 

ament_target_dependencies(${PROJECT_NAME} 
  rclcpp
  rclcpp_components
  dyknow_node
  dyknow_analytics
  composition_interfaces
  sensor_msgs
  cv_bridge
  OpenCV
  dyknow_qoi_monitor
  dyknow_qoi_interfaces
  pluginlib
  ament_index_cpp
)

rclcpp_components_register_node(${PROJECT_NAME}
 PLUGIN "dyknow_qoi_experiment::CameraSource"
 EXECUTABLE CameraSource
)

rclcpp_components_register_node(${PROJECT_NAME}
 PLUGIN "dyknow_qoi_experiment::ImageFilterSink"
 EXECUTABLE ImageFilterSink
)

rclcpp_components_register_node(${PROJECT_NAME}
 PLUGIN "dyknow_qoi_experiment::SiftMatcherSink"
 EXECUTABLE SiftMatcherSink
)

pluginlib_export_plugin_description_file(dyknow_qoi_monitor plugins.xml)

install(TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

# Export the header files downstream 
install(
  DIRECTORY include/
  DESTINATION include/
)

install(PROGRAMS
  src/detection_visualiser_node.py
  src/metrics_logger_node.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

install(DIRECTORY data
  DESTINATION share/${PROJECT_NAME}
)

ament_export_dependencies(rclcpp_components dyknow_node dyknow_analytics)
ament_export_include_directories(include) 

ament_package()
