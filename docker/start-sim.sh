#!/usr/bin/env bash
set -e

# Хуки Noetic читают переменные до их инициализации при set -u в start_task1.sh.
source /opt/ros/noetic/setup.bash
source /workspace/clover_workspace/devel/setup.bash
source /workspace/catkin_workspace/devel/setup.bash --extend
source /usr/share/gazebo/setup.sh
export GAZEBO_PLUGIN_PATH="/workspace/clover_workspace/devel/lib:${GAZEBO_PLUGIN_PATH:-}"

# Выбор дисплея выполняет start_simulation.py. Сохраняем настроенный DISPLAY.
exec "$@" "${SEED:-42}"
