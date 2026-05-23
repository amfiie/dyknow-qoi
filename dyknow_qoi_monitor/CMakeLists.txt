cmake_minimum_required(VERSION 3.8)
project(dyknow_qoi_monitor)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(pluginlib REQUIRED)
find_package(dyknow_manager REQUIRED)
find_package(dyknow_node REQUIRED)
find_package(dyknow_qoi_interfaces REQUIRED)
find_package(std_msgs REQUIRED)

# ── dyknow_quality_monitor library ────────────────────────────────────────────
# Header-only classes (quality_aggregator, quality_extractor) do not need their
# own .cpp — templates must stay in headers.  quality_filter has non-trivial
# method bodies that belong in a translation unit.

add_library(${PROJECT_NAME} SHARED
  src/quality_filter.cpp
  src/monitor_node.cpp
  src/standard_extractor_plugins.cpp
)

# This tells the ROS 2 ament index that this library contains a dynamically loadable component!
rclcpp_components_register_node(${PROJECT_NAME}
  PLUGIN "dyknow::MonitorNode"
  EXECUTABLE qoi_monitor_node
)

target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(${PROJECT_NAME}
  rclcpp
  rclcpp_components
  pluginlib
  dyknow_node
  dyknow_qoi_interfaces
  std_msgs
)
target_link_libraries(${PROJECT_NAME}
  dyknow_manager::dyknow_manager_core
)

# ── quality_aggregator_node ───────────────────────────────────────────────────
# add_executable(quality_aggregator_node src/quality_aggregator_node.cpp)

# target_include_directories(quality_aggregator_node PRIVATE
#   $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
# )

# ament_target_dependencies(quality_aggregator_node
#   rclcpp
#   dyknow_qoi_interfaces
#   std_msgs
# )

# Export only the library — do NOT include the executable in the export set.
# Including an executable alongside a library in one export set causes
# ament_target_dependencies() in consumers to try to link the executable
# as a library, which fails at link time.
install(TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

# install(TARGETS quality_aggregator_node
#   RUNTIME DESTINATION lib/${PROJECT_NAME}
# )

install(DIRECTORY include/
  DESTINATION include
)

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(rclcpp dyknow_manager dyknow_node dyknow_qoi_interfaces std_msgs pluginlib)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()

  # --- The Unit Test ---
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_monitor_logic test/test_monitor_logic.cpp)

  target_include_directories(test_monitor_logic PRIVATE include)

  ament_target_dependencies(test_monitor_logic
    rclcpp
    dyknow_node
    std_msgs
    dyknow_qoi_interfaces
  )

  # THIS IS THE MAGIC LINE that gives the test access to your .cpp files!
  target_link_libraries(test_monitor_logic ${PROJECT_NAME})

endif()

# This automatically installs the XML and registers it in the ROS 2 Ament index!
pluginlib_export_plugin_description_file(dyknow_qoi_monitor plugins.xml)

ament_package()
