#!/usr/bin/env python3
"""Контроллер перемщения платформы  по замкнутому маршруту из параметров ROS."""

import math

import rospy
from gazebo_msgs.msg import ModelState
from gazebo_msgs.srv import SetModelState
from std_msgs.msg import Float64


def build_segments(route):
    """
        Разбивает замкнутый маршрут на отрезки, возвращает отрезки в порядке обхода.
    """
    if len(route) < 2:
        raise ValueError("route must contain at least two waypoints")
    # Формиурем спикок сегментов круга
    segments = []
    for start, end in zip(route, route[1:] + route[:1]):
        length = math.dist(start, end)
        if not length > 0:
            raise ValueError(f"Invalid route segment from {start} to {end}")
        segments.append((start, end, length))
    return segments


def state_at_distance(segments, distance):
    """Вычисляет позу платформы в заданной точке пути.
        @ segments  — отрезки  в порядке обхода маршрута. 
        @ distance  — пройденное расстояние в метрах от начала текущего круга в пределах одного оборота.
    """
    # Опредляем растяние от начала последнего сегмента до текущей точки
    for start, end, length in segments:
        if distance <= length:
            break
        distance -= length
    fraction = distance / length
    dx, dy = end[0] - start[0], end[1] - start[1]
    yaw = math.atan2(dy, dx)
    # Расчитываем текущее положение платформы и её ориентацию по направлению движения в
    # системе координат world.
    state = ModelState()
    state.model_name = "mobile_platform"
    state.reference_frame = "world"
    state.pose.position.x = start[0] + fraction * dx
    state.pose.position.y = start[1] + fraction * dy
    # Для поворота вокруг вертикали достаточно задать компоненты кватерниона z и w.
    state.pose.orientation.z = math.sin(yaw / 2)
    state.pose.orientation.w = math.cos(yaw / 2)
    return state


def main():
    """
        Обновляет позу платформы в Gazebo по времени симуляции.
    """
    rospy.init_node("platform_controller")
    segments = build_segments(rospy.get_param("~route"))
    min_speed = rospy.get_param("~speed_min", 0.1)
    max_speed = rospy.get_param("~speed_max", 0.3)
    period = rospy.get_param("~period", 20.0)
    if not 0.1 <= min_speed <= max_speed <= 0.3:
        raise ValueError("Expected 0.1 <= speed_min <= speed_max <= 0.3")
    if not period > 0:
        raise ValueError("period must be positive")

    route_length = sum(length for _, _, length in segments)
    mean_speed = (min_speed + max_speed) / 2
    amplitude = (max_speed - min_speed) / 2
    speed = min_speed
    speed_publisher = rospy.Publisher("/platform/speed", Float64, queue_size=10, latch=True)
    speed_publisher.publish(0.0)
    #move_service = "/platform/set_safe_state"
    #rospy.loginfo("Ожидание сервиса защиты платформы %s", move_service)
    rospy.wait_for_service("/gazebo/set_model_state")
    set_state = rospy.ServiceProxy("/gazebo/set_model_state", SetModelState)
    rate = rospy.Rate(30)

    acceleration = 0.03
    distance = 0.0
    direction = 1
    start_time = previous_time = rospy.get_time()

    while not rospy.is_shutdown():
        now = rospy.get_time()
        elapsed = now - start_time
        # Считаем приращение координаты по приращению времени
        delta_time = max(0, now - previous_time)
        # Пересчитыаем скрость
        #speed = mean_speed + amplitude * math.sin(2 * math.pi * elapsed / period)
        speed += direction * acceleration * delta_time
        if speed >= max_speed:
            speed, direction = max_speed, -1
        elif speed <= min_speed:
            speed, direction = min_speed, 1
        # Счиаетм дистанцию
        next_distance = (distance + speed * delta_time) % route_length
        previous_time = now
        # Вычислляем позу
        state = state_at_distance(segments, next_distance)
        try:
            result = set_state(state)
            if result.success:
                distance = next_distance
                # Обновлем теккщую скрсоть
                speed_publisher.publish(speed)
            else:
                speed_publisher.publish(0.0)
                rospy.logwarn_throttle(2, result.status_message)
        except rospy.ServiceException as exc:
            speed_publisher.publish(0.0)
            rospy.logwarn_throttle(2, str(exc))
        rate.sleep()


if __name__ == "__main__":
    main()
