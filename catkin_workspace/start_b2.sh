#!/usr/bin/env bash
# Запуск мира polygon и Clover. Аргумент — seed генератора
set -e

if [ ! -e /workspace/PX4-Autopilot ] && [ ! -L /workspace/PX4-Autopilot ]; then
    ln -s /opt/PX4-Autopilot /workspace/PX4-Autopilot
fi

source /opt/ros/noetic/setup.bash
source /workspace/clover_workspace/devel/setup.bash
source /workspace/catkin_workspace/devel/setup.bash --extend
source /usr/share/gazebo/setup.sh

export GAZEBO_PLUGIN_PATH="/workspace/clover_workspace/devel/lib:${GAZEBO_PLUGIN_PATH:-}"
export ROS_PACKAGE_PATH="/workspace/catkin_workspace/src:/workspace/clover_workspace/src:/opt/PX4-Autopilot:${ROS_PACKAGE_PATH}"
export ROS_MASTER_URI=http://localhost:11311

exec rosrun polygon start_simulation.py --seed "${1:-42}" --task 2
