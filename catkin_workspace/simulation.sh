#!/usr/bin/env bash
# Запуск мира polygon и Clover. Аргумент — seed генератора (по умолчанию 42).
set -e
source /workspace/clover_workspace/devel/setup.bash
source /workspace/catkin_workspace/devel/setup.bash --extend
export ROS_PACKAGE_PATH="/workspace/catkin_workspace/src:/workspace/clover_workspace/src:${ROS_PACKAGE_PATH}"
export ROS_MASTER_URI=http://localhost:11311
exec rosrun polygon start_simulation.py --seed "${1:-42}" --drone
