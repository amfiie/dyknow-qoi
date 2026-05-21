cmake_minimum_required(VERSION 3.8)
project(dyknow_qoi_bringup)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch
)

install(PROGRAMS scripts/quality_injector.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
