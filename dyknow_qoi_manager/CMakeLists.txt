cmake_minimum_required(VERSION 3.8)
project(dyknow_qoi_manager)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(dyknow_analytics REQUIRED)
find_package(dyknow_manager REQUIRED)
find_package(dyknow_node REQUIRED)
find_package(dyknow_qoi_interfaces REQUIRED)
find_package(dyknow_qoi_monitor REQUIRED)
find_package(std_msgs REQUIRED)

add_library(${PROJECT_NAME}
  src/configuration_manager_extended.cpp
  src/configuration_planner_base.cpp
  src/configuration_planner_cooldown.cpp
  src/bfs_search.cpp
)

target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(${PROJECT_NAME}
  rclcpp
  dyknow_node
  dyknow_qoi_interfaces
  dyknow_qoi_monitor
  std_msgs
)
target_link_libraries(${PROJECT_NAME}
  dyknow_manager::dyknow_manager_core
)

# ── manager_node ──────────────────────────────────────────────────────────────
add_executable(manager_node src/manager_node.cpp)

ament_target_dependencies(manager_node
  rclcpp
  dyknow_node
  dyknow_qoi_interfaces
  dyknow_qoi_monitor
)
# Link specifically against the core library — dyknow_manager also exports an
# executable target (manager_node) which ament_target_dependencies would try to
# link transitively, causing a CMake error.
target_link_libraries(manager_node
  ${PROJECT_NAME}
  dyknow_manager::dyknow_manager_core
)

install(TARGETS
  ${PROJECT_NAME}
  manager_node
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(rclcpp dyknow_manager dyknow_node dyknow_qoi_interfaces dyknow_qoi_monitor std_msgs)

if(BUILD_TESTING)
  # ── 1. Linting ─────────────────────────────────────────────────────────────
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()

  # ── 2. C++ Unit Tests (GTest) ──────────────────────────────────────────────
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_qoi_planner test/test_qoi_planner.cpp)
  # target_include_directories(test_qoi_planner PRIVATE
  #   $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)

  ament_target_dependencies(test_qoi_planner
    rclcpp
    dyknow_node
    dyknow_qoi_interfaces
    dyknow_qoi_monitor
  )

  # Consolidated linker call!
  target_link_libraries(test_qoi_planner
    ${PROJECT_NAME}
    dyknow_manager::dyknow_manager_core
  )

  target_compile_definitions(test_qoi_planner PRIVATE UNIT_TESTING=1)

  # ── 3. Python Integration Tests (Pytest) ───────────────────────────────────
  find_package(ament_cmake_pytest REQUIRED)

  # Install the XML launch file so the pytest fixture can find it in the share folder
  install(FILES test/test_full_mapek.launch.xml
          DESTINATION share/${PROJECT_NAME}/test)

  # Run the Python test
  ament_add_pytest_test(test_full_mapek test/test_full_mapek_loop.py
    TIMEOUT 60
  )
endif()

ament_package()
