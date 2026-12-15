#!/usr/bin/env python3

import csv
import math
import time
from enum import Enum, auto
from pathlib import Path
from typing import NamedTuple

import numpy as np
import rospy
import tf2_ros
from clover.srv import GetTelemetry, Navigate, SetVelocity, SetYawRate
from mavros_msgs.msg import ExtendedState
from mavros_msgs.srv import CommandBool
from sensor_msgs.msg import Range
from std_srvs.srv import Trigger

from object_detector import ObjectDetector
from clover_controller import CloverController

ROOT = Path(__file__).resolve().parents[1]

class MissionState(Enum):
    """Cостояния автономной миссии."""
    TAKEOFF = auto()
    SURVEY = auto()
    SEARCH_PLATFORM = auto()
    TRACK_PLATFORM = auto()
    LANDING = auto()
    WAIT_ON_PLATFORM = auto()
    REPORT = auto()
    DONE = auto()

class SurfaceRange(NamedTuple):
    """Замер высоты и начало непрерывного наблюдения одной поверхности."""
    stamp: float
    height: float
    since: float

class AutonomousMission:
    """Класс инкапсулирующий автомамт состояний автономной миссии."""

    def __init__(self):
        # Задержка от команды navigate до перемещения дрона за движущейся целью, с.
        self.NAVIGATION_LAG = 0.85
        self.seed = int(rospy.get_param("~seed", 42))
        # получаем высоту полёта и высоту площадки платформы из параметров ROS
        self.flight_z = float(rospy.get_param("~flight_height", 1.35))
        self.deck_z = float(rospy.get_param("~deck_z"))
        self.landing_lead_time = float(rospy.get_param("~landing_lead_time", 0.35))
        if not 0 < self.deck_z < self.flight_z - 0.25:
            raise ValueError("deck_z должен быть положительным и ниже высоты полёта минимум на 0.25 м")
        if not math.isfinite(self.landing_lead_time) or self.landing_lead_time < 0:
            raise ValueError("landing_lead_time должен быть конечным и неотрицательным")
        self.pole_pos = rospy.get_param("~pole", None)  # [x, y] если задано параметром
        self.pole_clearance = 0.85  # Запас > 0.7 м по ТЗ
        # Инициализация контроллера дрона
        self.controller = CloverController()
        # Инициализация детектора
        self.detector = ObjectDetector(self.controller, r_merge=0.4, r_min=3)
        # Иницилазация TF для отслеживания посадочной метки c ID 120 
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)
        self.state = MissionState.TAKEOFF
        self.mission_start_sim = None
        self.max_mission_time = 360.0  # 6 минут симуляционного времени
        # Учёт уже выведенных в терминал объектов
        self.announced_objects = []  # [(label, x, y)]
        # Данные сопровождения платформы ID 120
        self.last_p120 = None        # (t, x, y)
        self.p120_vel = (0.0, 0.0)   # (vx, vy)
        self.landing_coords = None   # (x, y) в момент касания
        self.platform_tracked = False # Флаг спорождения платформы - не запусакть сопровдление после неуачного облета
        self.surface_range = None
        self.range_sub = rospy.Subscriber("/rangefinder/range", Range, self._on_range, queue_size=1)

    def _on_range(self, msg):
        """Обработчик сообщений дальномера Range.
         Сохраняет последний замер высоты и время начала непрерывного наблюдения одной поверхности."""
        if not math.isfinite(msg.range) or not msg.min_range <= msg.range <= msg.max_range:
            self.surface_range = None
            return
        height = msg.range + 0.04 # Коррекция на смещение дальномера
        stamp = msg.header.stamp.to_sec()
        prev = self.surface_range
        # При сходе с края расстояние до пола скачком возрастает на высоту платформы.
        since = stamp
        if (prev is not None and 0 < stamp - prev.stamp <= 0.3
                and height - prev.height < self.deck_z / 2):
            since = prev.since
        self.surface_range = SurfaceRange(stamp, height, since)

    def _recent_range(self, now):
        sample = self.surface_range
        if sample is not None and 0 <= now - sample.stamp <= 0.3:
            return sample
        return None

    def get_camera_center_xy(self):
        """Получает текущие (x, y) центра камеры из ObjectDetector."""
        if hasattr(self.detector, "get_camera_center"):
            cam = self.detector.get_camera_center()
            if cam is not None:
                return cam
        ## Резервный расчёт из последней телеметрии и t_bc
        #st = self.controller.telemetry("aruco_map")
        #if st is None or not all(map(math.isfinite, (st.x, st.y))):
        #    return None
        #return (float(st.x), float(st.y))

    def get_platform_120(self, max_age=0.6):
        """Возвращает (stamp, x, y, z) метки aruco_120 в aruco_map, если она видна."""
        try:
            tf_msg = self.tf_buffer.lookup_transform(
                "aruco_map", "aruco_120", rospy.Time(0), rospy.Duration(0.05)
            )
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException):
            return None
        #
        stamp = tf_msg.header.stamp.to_sec()
        now = rospy.get_time()
        if not 0 <= now - stamp <= max_age:
            return None
        t = tf_msg.transform.translation
        x, y, z = float(t.x), float(t.y), float(t.z)
        if not all(map(math.isfinite, (x, y, z))):
            return None
        # Оцеyниваем скорости платформы (с экспоненциальным сглаживанием)
        if self.last_p120 is not None:
            dt = stamp - self.last_p120[0]
            if dt >= 1.5 or dt < 0:
                self.p120_vel = (0.0, 0.0)
            elif dt >= 0.15:
                vx = (x - self.last_p120[1]) / dt
                vy = (y - self.last_p120[2]) / dt
                # После восстановления карты TF может скакнуть на несколько метров.
                if math.hypot(vx, vy) <= 1.0 :
                    alpha = 0.30
                    self.p120_vel = (alpha * vx + (1 - alpha) * self.p120_vel[0],alpha * vy + (1 - alpha) * self.p120_vel[1],)
            else:
                return (stamp, x, y, z)
        self.last_p120 = (stamp, x, y)
        return (stamp, x, y, z)

    def check_and_print_found_objects(self):
        """Проверяет новые подтверждённые кластеры и печатает FOUND CARGO / FOUND QR."""
        clusters = self.detector.get_clustered_objects()
        for label, center in clusters:
            x, y = float(center[0]), float(center[1])
            # Проверяем, не объявляли ли уже этот объект
            already = any(lbl == label and math.hypot(x - ax, y - ay) < 0.5 for lbl, ax, ay in self.announced_objects)
            if already:
                continue
            self.announced_objects.append((label, x, y))
            if label.startswith("qr:"):
                code = label.split(":", 1)[1]
                print(f"FOUND QR {code} x={x:.2f} y={y:.2f}", flush=True)
            elif label.startswith("cargo:"):
                parts = label.split(":", 1)[1].split("_")
                color, shape = parts[0], parts[1]
                print(f"FOUND CARGO {color} {shape} x={x:.2f} y={y:.2f}", flush=True)

    def load_track(self):
        """Загружает траекторию обследования из route и добавляет обход опоры."""
        raw_route = rospy.get_param("~route", None)
        if not raw_route or len(raw_route) < 2:
            raise ValueError("Параметр ~route в drone.yaml не задан или содержит менее 2 точек")
        raw_points = [(float(p[0]), float(p[1])) for p in raw_route]
        if self.pole_pos is None:
            return raw_points
        # Формурием набора 
        px, py = float(self.pole_pos[0]), float(self.pole_pos[1])
        safe_points = []
        for pt in raw_points:
            dx, dy = pt[0] - px, pt[1] - py
            dist = math.hypot(dx, dy)
            if dist < self.pole_clearance:
                angle = math.atan2(dy, dx) if dist > 1e-3 else 0.0
                pt = (
                    px + self.pole_clearance * math.cos(angle),
                    py + self.pole_clearance * math.sin(angle),
                )
            if safe_points:
                prev = safe_points[-1]
                if self._segment_near_point(prev, pt, (px, py), self.pole_clearance):
                    vx, vy = pt[0] - prev[0], pt[1] - prev[1]
                    norm = math.hypot(vx, vy) or 1.0
                    nx, ny = -vy / norm, vx / norm
                    cand1 = (px + nx * (self.pole_clearance + 0.15), py + ny * (self.pole_clearance + 0.15))
                    cand2 = (px - nx * (self.pole_clearance + 0.15), py - ny * (self.pole_clearance + 0.15))
                    detour = cand1 if (0.3 <= cand1[0] <= 8.7 and 0.3 <= cand1[1] <= 6.7) else cand2
                    safe_points.append(detour)
            safe_points.append(pt)
        return safe_points

    @staticmethod
    def _segment_near_point(a, b, p, radius):
        dx, dy = b[0] - a[0], b[1] - a[1]
        l2 = dx * dx + dy * dy
        if l2 == 0:
            return math.hypot(p[0] - a[0], p[1] - a[1]) < radius
        t = max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / l2))
        proj_x, proj_y = a[0] + t * dx, a[1] + t * dy
        return math.hypot(p[0] - proj_x, p[1] - proj_y) < radius

    # -------------------- Состояния State Machine --------------------
    def wait_aruco_map(self, timeout=30.0):
        """Дожидается привязки карты и координат в том же узле Clover, что принимает цели."""
        deadline = time.monotonic() + timeout
        rospy.loginfo("Ожидаю привязки aruco_map к map после взлёта")
        while not rospy.is_shutdown() and time.monotonic() < deadline:
            if self.tf_buffer.can_transform("map", "aruco_map", rospy.Time(0)):
                state = self.controller.telemetry("aruco_map")
                if (state is not None and state.connected and state.armed
                        and all(map(math.isfinite, (state.x, state.y, state.z)))):
                    rospy.loginfo("Координаты в aruco_map получены")
                    return
            time.sleep(0.1)
        if rospy.is_shutdown():
            raise rospy.ROSInterruptException("Ожидание aruco_map остановлено")
        raise RuntimeError(
            f"За {timeout:g} с не получены координаты в aruco_map. "
            "Проверьте /aruco_detect/markers, /aruco_map/pose и /vpe_publisher."
        )

    def handle_takeoff(self):
        self.mission_start_sim = rospy.get_time()
        if not self.controller.takeoff(self.flight_z):
            raise RuntimeError("Не удалось начать взлёт")
        self.controller.wait_target(timeout=30.0)
        self.wait_aruco_map()
        self.detector.start()
        self.state = MissionState.SURVEY

    def handle_survey(self):
        """ Обследование полигона по заданной траектории с поиском объектов."""
        rospy.loginfo("STATE: SURVEY — обследование полигона.")
        # Загружаем траекторию обследования
        waypoints = self.load_track()
        for x, y in waypoints:
            if rospy.is_shutdown():
                return
            self.controller.fly_to(x, y, self.flight_z, speed=self.controller.survey_speed)
            self.controller.wait_target(timeout=25.0, tol=0.25, on_tick=self.check_and_print_found_objects)
            self.check_and_print_found_objects()
        self.detector.stop()
        self.check_and_print_found_objects()
        self.state = MissionState.SEARCH_PLATFORM

    def handle_search_platform(self):
        rospy.loginfo("STATE: SEARCH_PLATFORM — поиск метки ID 120.")
        # Если флаг сопрождение уже было - перехожи сразу к посадке
        next_state = MissionState.LANDING if self.platform_tracked else MissionState.TRACK_PLATFORM
        # Проверяем, не видна ли платформа прямо сейчас
        if self.get_platform_120() is not None:
            self.state = next_state
            return
        # Загружаем траекторию обхода
        raw_search = rospy.get_param("~search_route", [[4.5, 3.5], [2.0, 1.5], [7.0, 1.5], [7.0, 5.5], [2.0, 5.5]])
        search_pts = [(float(p[0]), float(p[1])) for p in raw_search]
        rate = rospy.Rate(10)
        for x, y in search_pts:
            self.controller.fly_to(x, y, 1.5, speed=0.8)
            start = rospy.get_time()
            while not rospy.is_shutdown() and (rospy.get_time() - start) < 20.0:
                if self.get_platform_120() is not None:
                    rospy.loginfo("Платформа ID 120 обнаружена!")
                    self.state = next_state
                    return
                st = self.controller.telemetry("navigate_target")
                if st and math.hypot(st.x, st.y, st.z) < 0.25:
                    break
                rate.sleep()

        rospy.logwarn("Платформа не найдена за круг, повторяю поиск...")

    def handle_track_platform(self):
        """Сопровождени платформы"""
        rospy.loginfo("STATE: TRACK_PLATFORM — сопровождение платформы")
        rate = rospy.Rate(5)  # Ровно 5 Гц для вывода PLATFORM ...
        track_start = rospy.get_time()
        lost_since = None

        while not rospy.is_shutdown():
            now = rospy.get_time()
            p120 = self.get_platform_120()
            cam = self.get_camera_center_xy()
            drone = self.controller.telemetry("aruco_map")

            if p120 is not None and cam is not None and drone is not None:
                lost_since = None
                _, px, py, _ = p120
                vx, vy = self.p120_vel
                speed = math.hypot(vx, vy)
                dist = math.hypot(drone.x - px, drone.y - py)

                # Коррекция курса по разнице между центром камеры и меткой 120 + упреждение по скорости
                err_x = px - cam[0]
                err_y = py - cam[1]
                target_x = drone.x + err_x + vx * self.NAVIGATION_LAG
                target_y = drone.y + err_y + vy * self.NAVIGATION_LAG
                self.controller.fly_to(target_x, target_y, self.flight_z, speed=0.8)
                print(f"PLATFORM x={px:.2f} y={py:.2f} v={speed:.2f} dist={dist:.2f}",flush=True,)

                if now - track_start >= 20.0 and dist <= 0.25:
                    rospy.loginfo("Сопровождение завершено (%.1f с), переход к посадке.", now - track_start)
                    self.state = MissionState.LANDING
                    self.platform_tracked = True
                    return
            else:
                if lost_since is None:
                    lost_since = now
                elif now - lost_since > 3.0:
                    rospy.logwarn("Метка ID 120 потеряна, возврат к поиску.")
                    self.state = MissionState.SEARCH_PLATFORM
                    return
            rate.sleep()


    def handle_landing(self):
        """Выравнивается с упреждением, снижается над платформой и передаёт посадку PX4."""
        rospy.loginfo("STATE: LANDING — посадка на платформу ID 120.")
        rate = rospy.Rate(10)
        current_z = self.flight_z
        deck_z = self.deck_z
        last_seen = previous_time = rospy.get_time()
        last_marker = None
        # Время начала устойчивого выравнивания над точкой прицеливания
        aligned_since = None       
        # Время начала неподвижного состояния платформы
        stationary_since = None    
        # Флаг остановкb на маршруте
        stationary = False         
        # Флаг активной фазы снижения к площадке
        descending = False         
        # Метка времени, когда дальномер подтвердил высоту площадки под дроном
        deck_sample_at = None    
        self.landing_coords = None
        while not rospy.is_shutdown():
            marker = self.get_platform_120(max_age=0.35)
            drone = self.controller.telemetry("aruco_map")
            # Если PX4 уже перешёл в режим посадки или выключил моторы — выходим из цикла
            if drone is not None and drone.connected and (not drone.armed or drone.mode == "AUTO.LAND"):
                break
            # При потере телеметрии или некорректных координатах сбрасываем снижение и ждём следующий такт
            if (drone is None or not drone.connected or not all(map(math.isfinite, (drone.x, drone.y, drone.z)))):
                aligned_since = None
                stationary_since = None
                descending = False
                rate.sleep()
                continue
            now = rospy.get_time()
            dt = min(0.2, max(0.0, now - previous_time))
            previous_time = now
            # Берём высоту над поверхностью с дальномера; если он недоступен — оцениваем по aruco_map
            sample = self._recent_range(now)
            height = sample.height if sample is not None else drone.z - deck_z
            vx, vy = self.p120_vel
            speed = math.hypot(vx, vy)
            # Обработка свежего обнаружения метки ID 120
            if marker is not None:
                # Если был длинный пропуск (> 1 с), сбрасываем таймеры выравнивания и снижения
                if marker[0] - last_seen > 1.0:
                    stationary_since = aligned_since = None
                    descending = False
                last_marker = marker
                last_seen = marker[0]
                # Определяем, стоит ли платформа, только до начала снижения:
                if not descending:
                    if speed >= 0.05:
                        stationary_since = None
                    elif stationary_since is None:
                        stationary_since = last_seen
                    stationary = stationary_since is not None and last_seen - stationary_since >= 0.4
            # На малой высоте (<= 0.65 м) метка 120 может перестать помещаться в кадр камеры.
            # Если платформа стоит и дрон уже точно над её центром — сразу передаём посадку PX4
            marker_timeout = 5.0 if height <= 0.65 else 3.0     # Время ожидания метки зависит от высоты
            if marker is None and descending and stationary and height <= 0.65:
                _, px, py, _ = last_marker
                if math.hypot(drone.x - px, drone.y - py) <= 0.15:
                    rospy.loginfo("Метка вышла из кадра над неподвижной площадкой, h=%.2f м. "
                                  "Завершение посадку через PX4.", height)
                    break
            age = max(0.0, now - last_seen)
            # Если метка не видна дольше определнного времнеи с — прерываем посадку, набираем безопасную высоту и ищем заново
            if age > marker_timeout:
                rospy.logwarn("Метка потеряна, h=%.2f м над уровнем площадки, возвращение к поиску.", height)
                self.controller.fly_to(drone.x, drone.y, self.flight_z, speed=0.5)
                self.controller.wait_target(timeout=15.0)
                self.state = MissionState.SEARCH_PLATFORM
                return
            # Если метки сейчас нет и мы не в активном снижении (или пропуск > 1 с) — ждём восстановления
            if marker is None and (not descending or age > 1.0):
                if age > 1.0:
                    descending = False
                    aligned_since = None
                rate.sleep()
                continue
            # Прогнозируем текущее положение центра платформы с учётом возраста последнего кадра (age)
            _, px, py, pz = last_marker
            if stationary:
                vx = vy = speed = 0.0
            center_x = px + vx * age
            center_y = py + vy * age
            center_error = math.hypot(drone.x - center_x, drone.y - center_y)
            # Вычисляем точку прицеливания с упреждением по скорости (ограничено 16 см от центра)
            lead = min(self.landing_lead_time, 0.16 / max(speed, 1e-6))
            aim_x = center_x + vx * lead
            aim_y = center_y + vy * lead
            error = math.hypot(drone.x - aim_x, drone.y - aim_y)
            # Проверка удержания над площадкой: при большом сносе отменяем снижение и выравниваемся заново
            if center_error > 0.21 or error > 0.17:
                descending = False
                aligned_since = None
                deck_sample_at = None
            elif not descending:
                # Требуем 0.4 с стабильного нахождения в радиусе 12 см от точки прицеливания перед снижением
                if error > 0.12:
                    aligned_since = None
                elif aligned_since is None:
                    aligned_since = last_seen
                elif last_seen - aligned_since >= 0.4:
                    descending = True
                    rospy.loginfo("Начинало снижения, h=%.2f м, упреждение %.2f м.", height, speed * lead)
            # Фиксируем момент, когда дальномер достоверно «видит» именно площадку (а не пол вокруг неё)
            if (marker is not None and sample is not None and center_error <= 0.17
                    and abs(drone.z - pz - sample.height) <= 0.15):
                deck_sample_at = sample.stamp
            # Порог передачи управления в AUTO.LAND: для стоящей платформы 0.65 м, для движущейся — 0.25 м
            land_height = 0.65 if stationary else 0.25
            if descending and error <= 0.12 and height <= land_height:
                rospy.loginfo("Передача посадки PX4, h=%.2f м, ошибка по XY %.2f м.", height, error)
                break
            # На финальном участке (<= 0.35 м) допускаем короткий полёт по прогнозу (age <= 0.7 с),
            # если метка кратковременно пропала; выше — снижаемся только по свежим кадрам
            final_approach = (descending and age <= 0.7 and error <= 0.12
                              and height <= 0.35)
            if marker is not None or final_approach:
                if descending:
                    # Плавное снижение со скоростью 0.32 м/с до минимальной высоты deck_z + 0.12 м
                    current_z = max(deck_z + 0.12, current_z - 0.32 * dt)
                # Добавляем NAVIGATION_LAG для компенсации инерции регулятора позиции Clover
                self.controller.fly_to(aim_x + vx * self.NAVIGATION_LAG,
                                       aim_y + vy * self.NAVIGATION_LAG, current_z, speed=0.8)
            rate.sleep()
        # Взываем сервис /land и ждём подтверждения касания и дизарма от PX4
        if not rospy.is_shutdown():
            if drone.armed and drone.mode != "AUTO.LAND":
                try:
                    if not self.controller.land():
                        rospy.logerr("Clover отклонил посадку. Проверяю состояние PX4.")
                except rospy.ServiceException as exc:
                    rospy.logwarn("Нет ответа /land: %s. Проверяю состояние PX4.", exc)
            self._wait_for_touchdown(deck_z, deck_sample_at)

    def _wait_for_touchdown(self, deck_z, deck_sample_at=None):
        rospy.loginfo("Ожидание подтверждения посадки и выключения моторов от PX4.")
        deadline = time.monotonic() + 30.0
        touchdown = None
        while not rospy.is_shutdown() and time.monotonic() < deadline:
            try:
                status = rospy.wait_for_message("/mavros/extended_state", ExtendedState, timeout=1.5)
            except rospy.ROSInterruptException:
                return
            except rospy.ROSException:
                continue
            if status.landed_state != ExtendedState.LANDED_STATE_ON_GROUND:
                touchdown = None
                continue
            drone = self.controller.telemetry("aruco_map")
            if drone is None or not drone.connected:
                continue
            if not all(map(math.isfinite, (drone.x, drone.y))):
                continue
            # После потери напольных меток z в aruco_map может резко измениться.
            sample = self._recent_range(rospy.get_time())
            if deck_sample_at is not None and sample is not None:
                on_deck = sample.since <= deck_sample_at and sample.height <= 0.18
            else:
                on_deck = deck_z - 0.10 <= drone.z <= deck_z + 0.20
            if not on_deck:
                touchdown = None
                if drone.armed:
                    continue
                rospy.logwarn("Контакт с площадкой не подтверждён (z=%.2f м), не засчитываю.", drone.z)
                self.state = MissionState.REPORT
                return
            if touchdown is None:
                touchdown = (drone.x, drone.y)
            if drone.armed:
                continue
            self.landing_coords = touchdown
            rospy.loginfo("PX4 подтвердил посадку, моторы выключены.")
            self.state = MissionState.WAIT_ON_PLATFORM
            return

        if not rospy.is_shutdown():
            rospy.logerr("За 30 с не удалось подтвердить посадку на платформу и выключение моторов. "
                         "Записываю отчёт без координат посадки.")
            self.state = MissionState.REPORT

    def handle_wait_on_platform(self):
        rospy.loginfo("STATE: WAIT_ON_PLATFORM — удержание на платформе (>= 5 с).")
        start = rospy.get_time()
        rate = rospy.Rate(5)
        while not rospy.is_shutdown() and (rospy.get_time() - start) < 6.0:
            rate.sleep()
        self.state = MissionState.REPORT

    def handle_report(self):
        rospy.loginfo("STATE: REPORT — сохранение отчёта report_%d.csv.", self.seed)
        clusters = self.detector.get_clustered_objects()

        rows = []
        for label, center in clusters:
            x, y = float(center[0]), float(center[1])
            if label.startswith("cargo:"):
                rows.append(("cargo", label.split(":", 1)[1], f"{x:.2f}", f"{y:.2f}"))
            elif label.startswith("qr:"):
                rows.append(("qr", label.split(":", 1)[1], f"{x:.2f}", f"{y:.2f}"))

        if self.landing_coords is not None:
            lx, ly = self.landing_coords
            rows.append(("platform_landing", "ID120", f"{lx:.2f}", f"{ly:.2f}"))

        report_dir = ROOT / "reports"
        report_dir.mkdir(parents=True, exist_ok=True)
        report_path = report_dir / f"report_{self.seed}.csv"

        with report_path.open("w", newline="", encoding="utf-8") as f:
            writer = csv.writer(f)
            writer.writerow(("type", "label", "x", "y"))
            writer.writerows(rows)

        elapsed = rospy.get_time() - (self.mission_start_sim or rospy.get_time())
        print("\n=== MISSION SUMMARY ===", flush=True)
        print(f"Sim time: {elapsed:.1f} s | Saved: {report_path}", flush=True)
        print("type,label,x,y", flush=True)
        for r in rows:
            print(",".join(r), flush=True)

        self.state = MissionState.DONE

    def run(self):
        """ Главный цикл миссии """
        handlers = {
            MissionState.TAKEOFF: self.handle_takeoff,
            MissionState.SURVEY: self.handle_survey,
            MissionState.SEARCH_PLATFORM: self.handle_search_platform,
            MissionState.TRACK_PLATFORM: self.handle_track_platform,
            MissionState.LANDING: self.handle_landing,
            MissionState.WAIT_ON_PLATFORM: self.handle_wait_on_platform,
            MissionState.REPORT: self.handle_report,
        }
        while not rospy.is_shutdown() and self.state != MissionState.DONE:
            # получеам хендлер соотвтуеущий текущему стосянию и вызываем его
            handler = handlers[self.state]
            handler()

def main():
    rospy.init_node("autonomic_mission")
    mission = AutonomousMission()
    mission.run()


if __name__ == "__main__":
    main()
