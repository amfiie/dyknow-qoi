# Cheat sheet

colcon build --packages-up-to dyknow_qoi_bringup

colcon test --packages-select dyknow_qoi_manager --event-handlers console_direct+

ament_uncrustify --reformat src/dyknow-qoi/dyknow_qoi_manager

sudo apt update
sudo apt install ros-jazzy-launch-pytest