#!/usr/bin/env bash
# Запуск одного круга над маршрутом телеги. Аргумент — высота в метрах.
set -e
source /workspace/clover_workspace/devel/setup.bash
source /workspace/catkin_workspace/devel/setup.bash --extend
export ROS_PACKAGE_PATH="/workspace/catkin_workspace/src:/workspace/clover_workspace/src:${ROS_PACKAGE_PATH}"
export ROS_MASTER_URI=http://localhost:11311

echo "Ожидаю ROS master в этом контейнере..."
if ! timeout 60 bash -c 'until rosparam get /run_id >/dev/null 2>&1; do sleep 1; done'; then
    echo "ROS master недоступен. Проверьте вывод simulation.sh в первом терминале." >&2
    exit 1
fi

echo "Ожидаю connected=True от MAVROS..."
if ! timeout 90 rostopic echo -n 1 --filter 'm.connected' /mavros/state >/dev/null; then
    echo "Связь с PX4 не подтверждена. Проверьте /mavros/state и журнал запуска PX4." >&2
    exit 1
fi

exec rosrun polygon drone_controller.py "_takeoff_height:=${1:-1.2}"
