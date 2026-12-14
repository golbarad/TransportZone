#!/usr/bin/env python3
"""Контроллер перемщения платформы  по замкнутому маршруту из параметров ROS."""

import math
import sys
import rospy
from gazebo_msgs.msg import ModelState
from gazebo_msgs.srv import SetModelState
from std_msgs.msg import Float64

class PlatformController :

    def __init__(self):
        rospy.init_node("platform_controller")
        self.segments = self.build_segments(rospy.get_param("~route"))
        self.min_speed = rospy.get_param("~speed_min", 0.1)
        self.max_speed = rospy.get_param("~speed_max", 0.3)
        self.period = rospy.get_param("~period", 20.0)
        if not 0.1 <= self.min_speed <= self.max_speed <= 0.3:
            raise ValueError("Expected 0.1 <= speed_min <= speed_max <= 0.3")
        if not self.period > 0:
            raise ValueError("period must be positive")
        self.route_length = sum(length for _, _, length in self.segments)
        self.speed_publisher = rospy.Publisher("/platform/speed", Float64, queue_size=10, latch=True)
        self.speed_publisher.publish(0.0)
        #move_service = "/platform/set_safe_state"
        #rospy.loginfo("Ожидание сервиса защиты платформы %s", move_service)
        rospy.wait_for_service("/gazebo/set_model_state")
        self.set_state = rospy.ServiceProxy("/gazebo/set_model_state", SetModelState)
        self.rate = rospy.Rate(30)

    def build_segments(self,route):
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


    def state_at_distance(self, segments, distance, speed):
        """Вычисляет позу и скорость платформы в заданной точке пути.
            @ segments  — отрезки  в порядке обхода маршрута. 
            @ distance  — пройденное расстояние в метрах от начала текущего круга в пределах одного оборота.
            @ speed — скорость вдоль маршрута в м/с.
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
        # Скорость поверхности нужна Gazebo для расчёта трения при посадке.
        state.twist.linear.x = speed * dx / length
        state.twist.linear.y = speed * dy / length
        # Для поворота вокруг вертикали достаточно задать компоненты кватерниона z и w.
        state.pose.orientation.z = math.sin(yaw / 2)
        state.pose.orientation.w = math.cos(yaw / 2)
        return state

    def run(self):
        """
            Обновляет позу платформы в Gazebo по времени симуляции.
        """
        distance = 0.0
        speed = self.min_speed
        direction = 1
        # Один период включает разгон до максимума и торможение до минимума.
        acceleration = 2 * (self.max_speed - self.min_speed) / self.period
        previous_time = rospy.get_time()
        while not rospy.is_shutdown():
            now = rospy.get_time()
            # Считаем приращение координаты по приращению времени
            delta_time = max(0, now - previous_time)
            speed = 0.4
            direction = 1
            # speed += direction * acceleration * delta_time
            # if speed >= self.max_speed:
            #     speed, direction = self.max_speed, -1
            # elif speed <= self.min_speed:
            #     speed, direction = self.min_speed, 1
            next_distance = (distance + speed * delta_time) % self.route_length
            previous_time = now
            # Вычислываем позу
            state = self.state_at_distance(self.segments, next_distance, speed)
            try:
                result = self.set_state(state)
                if result.success:
                    distance = next_distance
                    # Обновлем теккщую скрсоть
                    self.speed_publisher.publish(speed)
                else:
                    self.speed_publisher.publish(0.0)
                    rospy.logwarn_throttle(2, result.status_message)
            except rospy.ServiceException as exc:
                self.speed_publisher.publish(0.0)
                rospy.logwarn_throttle(2, str(exc))
            self.rate.sleep()

def main():
    """Запускает движение платформы."""
    try:
        PlatformController().run()
    except rospy.ROSInterruptException:
        return 0
    except (ValueError, RuntimeError, rospy.ROSException, rospy.ServiceException) as error:
        print(error, file=sys.stderr)
        return 1
    return 0

if __name__ == "__main__":
    main()
