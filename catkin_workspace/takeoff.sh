#!/usr/bin/env bash
# Ручной полёт B1
set -e

source /opt/ros/noetic/setup.bash
source /workspace/clover_workspace/devel/setup.bash
source /workspace/catkin_workspace/devel/setup.bash --extend
export ROS_MASTER_URI=http://localhost:11311
# Ожидание по времени симуляции
wait_sim() {
    python3 -c "import rospy; rospy.init_node('wait_sim', anonymous=True); rospy.sleep($1)"
}
# Камера
nohup rqt_image_view /aruco_detect/debug >/dev/null 2>&1 &
# Взлёт
rosservice call /navigate "{x: 0, y: 0, z: 1.2, yaw: 0, speed: 0.3, frame_id: 'body', auto_arm: true}"
wait_sim 8
# Перемещение к QR-коду
rosservice call /navigate "{x: 2.44, y: 2.36, z: 1.2, yaw: 0, speed: 0.5, frame_id: 'aruco_map'}"
# Перелёт и демонстрация QR-кода
wait_sim 15
# Возвращение
rosservice call /navigate "{x: 0, y: 0, z: 1.2, yaw: 0, speed: 0.5, frame_id: 'aruco_map'}"
wait_sim 12
# Посадка
rosservice call /land "{}"
wait_sim 6
