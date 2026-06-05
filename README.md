# Cheat sheet

colcon build --packages-up-to dyknow_qoi_bringup

colcon test --packages-select dyknow_qoi_manager --event-handlers console_direct+

ament_uncrustify --reformat src/dyknow-qoi/dyknow_qoi_manager

sudo apt update
sudo apt install ros-jazzy-launch-pytest

ros2 launch dyknow_qoi_experiment experiment.launch.xml run_name:=test_run_cooldown planner_type:=cooldown horizon:=10 episode_budget:=5 cooldown_period:=40 python_file:=experiment.launch.py

## TODO
- Move TargetDetection.msg to the experiment package