#!/usr/bin/env python3
"""Двжиение Clover по зданной траектоии в полигоне: полёт в любом направлении и посадка."""

import math
import sys
import time

import rospy
from clover.srv import GetTelemetry, Navigate, SetVelocity, SetYawRate
from mavros_msgs.msg import EstimatorStatus
from std_srvs.srv import Trigger


# Направление в системе корпуса: (вперёд, влево, вверх, поворот).
MOVES = {
    "w": (1.0, 0.0, 0.0, 0.0),
    "s": (-1.0, 0.0, 0.0, 0.0),
    "a": (0.0, 1.0, 0.0, 0.0),
    "d": (0.0, -1.0, 0.0, 0.0),
    "r": (0.0, 0.0, 1.0, 0.0),
    "f": (0.0, 0.0, -1.0, 0.0),
    "q": (0.0, 0.0, 0.0, 1.0),
    "e": (0.0, 0.0, 0.0, -1.0),
}
ZERO = (0.0, 0.0, 0.0, 0.0)

class CloverController:
    """Класс инкапсулирующий управление дроном и и телеметрию дрона."""

    def __init__(self):
        rospy.init_node("drone_controller")
        self.horizontal = rospy.get_param("~horizontal_speed", 0.3)
        self.vertical = rospy.get_param("~vertical_speed", 0.25)
        self.yaw_rate = rospy.get_param("~yaw_rate", 0.6)
        self.height = rospy.get_param("~takeoff_height", 2.2)
        self.period = 1.0 / max(1.0, float(rospy.get_param("~rate", 10.0)))
        self.set_velocity = self.service("/set_velocity", SetVelocity)
        self.set_yaw_rate = self.service("/set_yaw_rate", SetYawRate)
        self.navigate = self.service("/navigate", Navigate)
        self.land_service = self.service("/land", Trigger)
        self.get_telemetry = self.service("/get_telemetry", GetTelemetry)
        self.direction = ZERO
        self.last_key = 0.0
        self.armed = False
        # Во время посадки скорость не отправляется, иначе Clover снова перейдёт в offboard.
        self.landing = False
        self.wait_connection(float(rospy.get_param("~connection_timeout", 60.0)))
        self.wait_position()

    @staticmethod
    def service(name, service_type):
        """Ждёт сервис Clover и возвращает ServiceProxy для его вызова."""
        try:
            rospy.wait_for_service(name, timeout=5.0)
        except rospy.ROSException:
            raise RuntimeError(f"Сервис {name} не найден: запущен ли Clover?")
        return rospy.ServiceProxy(name, service_type)

    def telemetry(self, frame=""):
        """Возвращает телеметрию в заданной системе координат; пустая строка — локальная."""
        try:
            return self.get_telemetry(frame_id=frame)
        except rospy.ServiceException as error:
            rospy.logwarn_throttle(5, str(error))
            return None

    def wait_connection(self, timeout):
        """Ожидает подключения PX4 и возвращает его телеметрию.

        :param timeout: Положительное время ожидания в секундах реального времени.
        :returns: Ответ GetTelemetry с connected=True.
        :raises RuntimeError: Если PX4 не подключился за отведённое время.
        :raises rospy.ROSInterruptException: При остановке ROS.
        """
        if not math.isfinite(timeout) or timeout <= 0:
            raise ValueError("Время ожидания PX4 должно быть положительным")
        rospy.loginfo("Ожидаю подключения PX4 через MAVROS")
        deadline = time.monotonic() + timeout
        while not rospy.is_shutdown():
            state = self.telemetry()
            if state is not None and state.connected:
                rospy.loginfo("Связь с PX4 установлена")
                return state
            if time.monotonic() >= deadline:
                raise RuntimeError(f"PX4 не подключился за {timeout:g} с. Проверьте /mavros/state")
            time.sleep(min(self.period, max(0.0, deadline - time.monotonic())))
        raise rospy.ROSInterruptException("Ожидание PX4 остановлено")

    def wait_position(self, timeout=60.0):
        """Ожидает устойчивой оценки положения PX4 перед взлётом.

        :param timeout: Максимальное ожидание в секундах реального времени.
        :returns: None после двух секунд последовательных корректных измерений.
        :raises RuntimeError: При истечении времени ожидания.
        :raises rospy.ROSInterruptException: При остановке ROS.
        """
        deadline = time.monotonic() + timeout
        ready_since = None
        last_stamp = None
        rospy.loginfo("Ожидаю готовности оценки положения PX4")
        while not rospy.is_shutdown() and time.monotonic() < deadline:
            try:
                status = rospy.wait_for_message("/mavros/estimator_status", EstimatorStatus,
                                               timeout=min(1.0, max(0.01, deadline - time.monotonic())))
            except rospy.ROSInterruptException:
                raise
            except rospy.ROSException:
                # Частота EKF задана в времени симуляции. При медленном Gazebo
                # пауза в реальную секунду допустима; разрыв проверяем по stamp.
                continue
            state = self.telemetry("map")
            valid = (status.attitude_status_flag and status.velocity_horiz_status_flag
                     and status.velocity_vert_status_flag and status.pos_horiz_rel_status_flag
                     and status.pos_vert_abs_status_flag and not status.accel_error_status_flag
                     and state is not None and state.connected
                     and all(map(math.isfinite, (state.x, state.y, state.z, state.yaw))))
            stamp = status.header.stamp.to_sec()
            if not valid or (last_stamp is not None and (stamp <= last_stamp or stamp - last_stamp > 2.0)):
                ready_since = None
            elif ready_since is None:
                ready_since = stamp
            elif stamp - ready_since >= 2.0:
                rospy.loginfo("Оценка положения PX4 готова")
                return
            last_stamp = stamp
        if rospy.is_shutdown():
            raise rospy.ROSInterruptException("Ожидание положения остановлено")
        raise RuntimeError("PX4 не подтвердил готовность положения. Проверьте /mavros/estimator_status")

    def takeoff(self):
        """Взлетает на рабочую высоту; повторный взлёт при armed игнорируется."""
        state = self.telemetry()
        if state is None or not state.connected:
            print("Нет связи с PX4, взлёт отменён")
            return
        if state.armed:
            print("Аппарат уже в воздухе")
            return
        self.landing = False
        # Выходим в точку 0 0 h
        reply = self.navigate(x=0.0, y=0.0, z=self.height, yaw=math.nan, speed=self.vertical, frame_id="body", auto_arm=True)
        print(reply.message or ("Команда взлёта принята" if reply.success else "Взлёт не удался"))
        return reply.success

    def land(self):
        """Запускает посадку и обнуляет заданную скорость."""
        self.direction = ZERO
        self.publish()
        self.landing = True
        reply = self.land_service()
        print(reply.message or ("Посадка выполняется" if reply.success else "Посадка не удалась"))

    def status(self):
        """Печатает положение и режим аппарата."""
        state = self.telemetry("aruco_map")
        if state is None:
            print("Телеметрия недоступна")
            return
        if not all(map(math.isfinite, (state.x, state.y, state.z))):
            print(f"armed={state.armed} mode={state.mode}: локализация по aruco_map ещё не найдена")
            return
        print(f"armed={state.armed} mode={state.mode} "
              f"aruco_map: x={state.x:.2f} y={state.y:.2f} z={state.z:.2f} yaw={state.yaw:.2f}")

    def publish(self):
        """Отправляет текущую скорость; Clover сбрасывает её без повторной отправки."""
        if not self.armed or self.landing:
            return
        forward, left, up, turn = self.direction
        velocity = SetVelocity(vx=forward * self.horizontal, vy=left * self.horizontal,
                               vz=up * self.vertical, yaw=math.nan,
                               frame_id="body", auto_arm=False)
        self.set_velocity(velocity)
        self.set_yaw_rate(turn * self.yaw_rate)

    def wait_target(self, timeout):
        """Ждёт достижения текущей цели до timeout секунд."""
        deadline = time.monotonic() + timeout
        while not rospy.is_shutdown() and time.monotonic() < deadline:
            state = self.telemetry("navigate_target")
            if state and state.connected and state.armed:
                if math.hypot(state.x, state.y, state.z) <= 0.15:   
                    return
            time.sleep(self.period)
        raise RuntimeError("Не удалось подтвердить достижение цели")

    def run(self):
        """Взлетает и проходит один замкнутый круг."""
        route = rospy.get_param("/platform_controller/route")
        if len(route) < 2 or any(len(p) != 2 or not all(map(math.isfinite, p)) for p in route):
            raise RuntimeError("В маршруте нужны как минимум две точки с координатами x и y")
        if not all(math.isfinite(v) and v > 0 for v in (self.height, self.horizontal, self.vertical)):
            raise RuntimeError("Высота и скорости должны быть положительными")
        if not self.takeoff():
            raise RuntimeError("Облёт отменён: команда взлёта не принята")

        rospy.loginfo("Выход на высоту")
        self.wait_target(30 + 2 * self.height / self.vertical)
        # проходмся по участвкм траектории
        # for x, y in [*route, route[0]]:
        #     state = self.telemetry("aruco_map")
        #     if not state or not state.connected or not state.armed or not all(map(math.isfinite, (state.x, state.y, state.z))):
        #         raise RuntimeError("Облёт прерван: нет положения коптера в aruco_map")
        #     #считаем дистацнию до точки    
        #     distance = math.dist((state.x, state.y, state.z), (x, y, self.height))
        #     # Перемещаемся в точку
        #     reply = self.navigate(x=x, y=y, z=self.height, yaw=math.nan,
        #                           speed=self.horizontal, frame_id="aruco_map", auto_arm=False)
        #     if not reply.success:
        #         raise RuntimeError(reply.message or "Clover отклонил цель")
        #     self.wait_target(30 + 2 * distance / self.horizontal)
        # rospy.loginfo("Круг завершён. Коптер удерживает первую точку маршрута.")


def main():
    """Запускает облёт без аргументов и возвращает код завершения процесса."""
    try:
        Teleop().run()
    except rospy.ROSInterruptException:
        return 0
    except (ValueError, RuntimeError, rospy.ROSException, rospy.ServiceException) as error:
        print(error, file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
