cmake_minimum_required(VERSION 3.8)
project(dyknow_qoi_bringup)

find_package(ament_cmake REQUIRED)
find_package(dyknow_qoi_interfaces REQUIRED)
find_package(dyknow_qoi_manager REQUIRED)
find_package(dyknow_qoi_monitor REQUIRED)

install(DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch
)

install(PROGRAMS scripts/quality_injector.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
