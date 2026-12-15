#!/usr/bin/env python3
"""Детектор грузов и QR-контейнеров с синхронизацией телеметрии и камеры."""

import math
import threading
from bisect import bisect_left, bisect_right
from collections import Counter, defaultdict, deque

import cv2
import numpy as np
import rospy
import tf2_ros
from cv_bridge import CvBridge
from sensor_msgs.msg import CameraInfo, Image

try:
    import zxingcpp
except ImportError:
    zxingcpp = None


# Диапазоны HSV для четырёх цветов грузов (OpenCV: H in [0..179], S,V in [0..255])
HSV_RANGES = {
    "red": [
        ((0, 120, 80), (10, 255, 255)),
        ((170, 120, 80), (179, 255, 255)),
    ],
    "green": [((40, 100, 70), (85, 255, 255))],
    "blue": [((100, 120, 70), (135, 255, 255))],
    "yellow": [((20, 120, 100), (38, 255, 255))],
}

# Цвета отрисовки рамок на отладочном изображении (BGR)
DEBUG_COLORS = {
    "red": (0, 0, 255),
    "green": (0, 255, 0),
    "blue": (255, 0, 0),
    "yellow": (0, 255, 255),
    "qr": (255, 0, 255),
}

#------------------------Вспомогательные функции-----------------------------

def quat_to_rot_matrix(q):
    """Переводит кватернион geometry_msgs/Quaternion в матрицу поворота 3x3."""
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w),     2 * (x * z + y * w)],
        [2 * (x * y + z * w),     1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w),     2 * (y * z + x * w),     1 - 2 * (x * x + y * y)],
    ], dtype=np.float64)

"""Приводит угол к [-pi, pi)."""
def wrap_pi(x):
    return (x + np.pi) % (2*np.pi) - np.pi

""" Перевод углов эйлера в матрицу  поворота дрона """
def euler_to_R(phi, theta, psi):
    #R = Rz(psi) * Ry(theta) * Rx(phi)
    cphi, sphi = np.cos(phi),  np.sin(phi)
    ctheta, stheta = np.cos(theta), np.sin(theta)
    cpsi, spsi = np.cos(psi),   np.sin(psi)
    Rx = np.array([[1, 0, 0], [0, cphi, -sphi], [0, sphi, cphi]])
    Ry = np.array([[ctheta, 0, stheta], [0, 1, 0], [-stheta, 0, ctheta]])
    Rz = np.array([[cpsi, -spsi, 0], [spsi, cpsi, 0], [0, 0, 1]])
    return Rz @ Ry @ Rx


def cargo_face(contour, value):
    """Выделяет освещённую верхнюю грань, когда боковые грани заметно темнее."""
    x, y, w, h = cv2.boundingRect(contour)
    region = value[y:y + h, x:x + w]
    inside = np.zeros((h, w), np.uint8)
    cv2.drawContours(inside, [contour], -1, 255, cv2.FILLED, offset=(-x, -y))
    # Относительный порог сохраняет и равномерно освещённые тёмные грузы.
    threshold = int(0.85 * np.percentile(region[inside != 0], 80))
    face = cv2.bitwise_and(inside, cv2.inRange(region, threshold, 255))
    contours, _ = cv2.findContours(face, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE,offset=(x, y))
    return max(contours, key=cv2.contourArea) if contours else None


def cargo_shape(contour):
    """Определяет форму по заполнению повёрнутого прямоугольника и границе грани."""
    area = cv2.contourArea(contour)
    _, (w, h), _ = cv2.minAreaRect(contour)
    if min(w, h) <= 0:
        return None
    hull = cv2.convexHull(contour)
    perimeter = cv2.arcLength(hull, True)
    fill = area / (w * h)
    aspect = min(w, h) / max(w, h)
    corners = len(cv2.approxPolyDP(hull, 0.022 * perimeter, True))
    #corners = len(cv2.approxPolyDP(hull, 0.03 * perimeter, True))
    # У призмы в перспективе часто видно 4–5 вершин, но углы прямоугольника пусты.
    #if corners == 4 and fill >= 0.88 and aspect >= 0.72:
    if corners == 4 and fill >= 0.80 and aspect >= 0.65:
        return "square"
    circularity = 4 * math.pi * area / (perimeter * perimeter)
    if corners >= 6 and 0.70 <= fill <= 0.85 and circularity >= 0.88 and aspect >= 0.72:
        return "circle"
    if 3 <= corners <= 6 and 0.44 <= fill <= 0.76 and circularity < 0.85:
        return "triangle"
    return None


class ObjectDetector:
    """
    Распознаёт грузы и QR-коды с нижней камеры Clover, синхронизирует детекции
    с телеметрией в кольцевых буферах и вычисляет физические координаты (X, Y) в системе aruco_map.
    """

    def __init__(self, controller, r_merge=0.4, r_min=3,
                 min_contour_area=1200, max_telem_len=500, max_det_len=200):
        self.controller = controller
        self.r_merge = r_merge
        self.r_min = r_min
        self.min_contour_area = min_contour_area
        self.heights = {"qr": 0.1, "cargo": 0.2, "square": 0.25}
        # Инициализируем детектора QR-кодов и буфера OpenCV
        self.bridge = CvBridge()
        self.qr_detector = cv2.QRCodeDetector()
        self.active = False
        # Инициализируем кольцевые буферы телеметрии и детекций
        self.telem_buf = deque(maxlen=max_telem_len)
        self.det_buf = deque(maxlen=max_det_len)
        self._lock = threading.Lock()
        # Инициализируем накопитель спроецированных точек для итоговой кластеризации
        self.projected_xy = []
        self.projected_labels = []
        # Загружаем калибровки камеры и трансформации body -> main_camera_optical
        self.K, self.dist, self.R_bc, self.t_bc = self._load_camera_params()
        # Инициализируем отладочный топик для rqt_image_view
        self.debug_pub = rospy.Publisher("/mission_debug/image", Image, queue_size=1)
        # Инициализруем обработчик событий камеры
        self.image_sub = rospy.Subscriber("/main_camera/image_raw", Image, self._on_image, queue_size=1, buff_size=2**24)
        # Инициализируем таймеры для  чтения телеметрии 20 Гц
        self.telem_timer = rospy.Timer(rospy.Duration(0.05), self._on_telemetry_timer)
        # Инициализируем обработка детекций  20 Гц
        self.sync_timer = rospy.Timer(rospy.Duration(0.1), self.process_detections)

    def _load_camera_params(self):
        """Получает K, dist из /main_camera/camera_info и R_bc, t_bc из TF."""
        rospy.loginfo("ObjectDetector: ожидание /main_camera/camera_info...")
        info = rospy.wait_for_message("/main_camera/camera_info", CameraInfo, timeout=15.0)
        K = np.array(info.K, dtype=np.float64).reshape(3, 3)
        dist = np.array(info.D[:5], dtype=np.float64)

        tf_buffer = tf2_ros.Buffer()
        tf2_ros.TransformListener(tf_buffer)
        rospy.loginfo("ObjectDetector: ожидание TF body -> main_camera_optical...")
        tf_msg = tf_buffer.lookup_transform(
            "body", "main_camera_optical", rospy.Time(0), rospy.Duration(10.0)
        )
        R_bc = quat_to_rot_matrix(tf_msg.transform.rotation)
        t = tf_msg.transform.translation
        t_bc = np.array([t.x, t.y, t.z], dtype=np.float64)
        rospy.loginfo("ObjectDetector: параметры камеры загружены.")
        return K, dist, R_bc, t_bc

    def start(self):
        """Включает приём и накопление детекций (вызывать после взлёта)."""
        self.active = True
        rospy.loginfo("ObjectDetector: детекция запущена.")

    def stop(self):
        """Останавливает приём новых кадров и дообрабатывает остаток буфера."""
        self.active = False
        self.process_detections()
        rospy.loginfo("ObjectDetector: детекция остановлена.")

    def get_camera_center(self):
            """Возвращает текущие координаты (x, y) оптического центра камеры в aruco_map."""
            with self._lock:
                if not self.telem_buf:
                    return None
                _, x, y, z, roll, pitch, yaw = self.telem_buf[-1]
            R = euler_to_R(roll, pitch, yaw)
            C = np.array([x, y, z], dtype=np.float64) + R @ self.t_bc
            return (float(C[0]), float(C[1]))


    def _on_telemetry_timer(self, _event):
        """Периодически читает телеметрию в aruco_map и кладёт в кольцевой буфер."""
        state = self.controller.telemetry("aruco_map")
        if state is None or not state.connected:
            return
        vals = (state.x, state.y, state.z, state.roll, state.pitch, state.yaw)
        if not all(map(math.isfinite, vals)):
            return
        t = rospy.get_time()
        with self._lock:
            if self.telem_buf and t <= self.telem_buf[-1][0]:
                return
            self.telem_buf.append((t, *vals))

    def _on_image(self, msg):
        """Коллбэк камеры: распознаёт грузы/QR, кладёт в буфер и публикует debug-кадр."""
        if not self.active:
            return
        tau = msg.header.stamp.to_sec()
        frame = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        debug_img = frame.copy()

        found = []
        found.extend(self._detect_qr(frame, debug_img))
        found.extend(self._detect_cargos(frame, debug_img))

        if found:
            with self._lock:
                for label, u, v in found:
                    self.det_buf.append((tau, label, float(u), float(v)))

        if self.debug_pub.get_num_connections() > 0:
            self.debug_pub.publish(self.bridge.cv2_to_imgmsg(debug_img, "bgr8"))

    def _detect_qr(self, frame, debug_img):
        """Ищет QR-коды формата CNT-NNNN на кадре."""
        results = []
        if zxingcpp is not None:
            codes = zxingcpp.read_barcodes(frame, formats=zxingcpp.BarcodeFormat.QRCode)
            decoded_list = [code.text for code in codes]
            points = []
            for code in codes:
                p = code.position
                corners = (p.top_left, p.top_right, p.bottom_right, p.bottom_left)
                points.append(np.array([(c.x, c.y) for c in corners]))
        elif hasattr(self.qr_detector, "detectAndDecodeMulti"):
            ok, decoded_list, points, _ = self.qr_detector.detectAndDecodeMulti(frame)
            if not ok:
                return results
        else:
            # OpenCV 4.2 в ROS Noetic распознаёт один QR-код за вызов.
            text, points, _ = self.qr_detector.detectAndDecode(frame)
            if not text or points is None:
                return results
            decoded_list = [text]
        for text, pts in zip(decoded_list, points):
            text = text.strip()
            if not text.startswith("CNT-"):
                continue
            cx = float(np.mean(pts[:, 0]))
            cy = float(np.mean(pts[:, 1]))
            results.append((f"qr:{text}", cx, cy))
            pts_int = pts.astype(np.int32)
            cv2.polylines(debug_img, [pts_int], True, DEBUG_COLORS["qr"], 3)
            cv2.putText(debug_img, text, (int(cx) - 40, int(cy) - 10),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, DEBUG_COLORS["qr"], 2)
        return results

    def _detect_cargos(self, frame, debug_img):
        """Ищет цветные грузы и классифицирует их форму (square, circle, triangle)."""
        h_img, w_img = frame.shape[:2]
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        value = hsv[:, :, 2]
        kernel = np.ones((5, 5), np.uint8)
        results = []
        for color_name, ranges in HSV_RANGES.items():
            mask = np.zeros(hsv.shape[:2], dtype=np.uint8)
            for low, high in ranges:
                mask |= cv2.inRange(hsv, np.array(low), np.array(high))
            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
            mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)

            contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            for cnt in contours:
                area = cv2.contourArea(cnt)
                # Отсекаем мелкий шум и слишком крупные объекты (например, площадку платформы)
                if not (self.min_contour_area <= area <= 45000):
                    continue
                # Частично видимая фигура даёт ложные углы. Сохраняем целые грузы у края.
                bx, by, bw, bh = cv2.boundingRect(cnt)
                if bx <= 2 or by <= 2 or bx + bw >= w_img - 2 or by + bh >= h_img - 2:
                    continue
                cnt = cargo_face(cnt, value)
                if cnt is None or cv2.contourArea(cnt) < self.min_contour_area:
                    continue
                shape = cargo_shape(cnt)
                if shape is None:
                    continue
                # Расчитываем писелькные координаты центра масс контура (u, v) и добавляем в результаты
                M = cv2.moments(cnt)
                if M["m00"] == 0:
                    continue
                u = M["m10"] / M["m00"]
                v = M["m01"] / M["m00"]
                label = f"cargo:{color_name}_{shape}"
                results.append((label, u, v))
                bgr = DEBUG_COLORS[color_name]
                cv2.drawContours(debug_img, [cnt], -1, bgr, 3)
                cv2.circle(debug_img, (int(u), int(v)), 5, bgr, -1)
                cv2.putText(debug_img, f"{color_name} {shape}", (int(u) - 50, int(v) - 12),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, bgr, 2)    
        return results

    def process_detections(self, _event=None):
        """
        Синхронизирует кольцевые буферы: обрабатывает все детекции, для которых
        есть телеметрия слева и справа (t0 <= tau <= t1), удаляет отработанные записи.
        """
        ready_detections = []
        telem_snapshot = []

        with self._lock:
            if len(self.telem_buf) < 2 or not self.det_buf:
                return []

            if len(self.det_buf) > 1:
                sorted_dets = sorted(self.det_buf, key=lambda d: d[0])
                self.det_buf.clear()
                self.det_buf.extend(sorted_dets)

            t_oldest = self.telem_buf[0][0]
            t_newest = self.telem_buf[-1][0]

            # Удаляем устаревшие детекции (раньше самой старой телеметрии)
            while self.det_buf and self.det_buf[0][0] < t_oldest:
                self.det_buf.popleft()

            # Извлекаем все детекции, у которых есть правая граница телеметрии
            while self.det_buf and self.det_buf[0][0] <= t_newest:
                ready_detections.append(self.det_buf.popleft())

            if not ready_detections:
                if self.det_buf:
                    next_tau = self.det_buf[0][0]
                    while len(self.telem_buf) > 2 and self.telem_buf[1][0] <= next_tau:
                        self.telem_buf.popleft()
                return []

            telem_snapshot = list(self.telem_buf)

            # Очищаем отработанную телеметрию, оставляя опорную точку слева
            if self.det_buf:
                next_tau = self.det_buf[0][0]
                while len(self.telem_buf) > 2 and self.telem_buf[1][0] <= next_tau:
                    self.telem_buf.popleft()
            else:
                while len(self.telem_buf) > 2:
                    self.telem_buf.popleft()

        # Пакетный расчёт координат через get_object_position
        batch_res = get_object_position(
            heights=self.heights,
            r_merge=1e-6,
            r_min=1,
            detections=ready_detections,
            telemetry=telem_snapshot,
            K=self.K,
            dist=self.dist,
            R_bc=self.R_bc,
            t_bc=self.t_bc,
        )
        new_points = []
        # наклюдаваем мьютекс
        with self._lock:
            for lbl, center in batch_res:
                x, y = float(center[0]), float(center[1])
                new_points.append((lbl, x, y))
                self.projected_xy.append((x, y))
                self.projected_labels.append(lbl)
        return new_points


    def get_clustered_objects(self):
        """Объединяет наблюдения одного груза, даже если на части кадров форма отличается."""
        with self._lock:
            points = list(self.projected_xy)
            labels = list(self.projected_labels)
        return cluster_points(points, labels, self.r_merge, self.r_min)


def build_map(detections, telemetry, K, dist, R_bc, t_bc):
    """
        Формирует набор параметров где каждой детекции соотвествиет
        центр и направление луча проведенного к обьекту
        detections: [(tau, label, u, v), ...]
        telemetry:  [(t, x, y, z, roll, pitch, yaw), ...]
        K, dist:    параметры камеры
        R_bc, t_bc: поворот и смщение камерsы
        Возвращает список (label, центр камеры, направление луча) для всех наблюдений.
    """
    # Сортируем детекции
    detections = sorted(detections, key=lambda r: r[0])
    t_telem = np.array([r[0] for r in telemetry], dtype=float)
    # Выделяем массивы точек и углов
    tm_points = np.array([r[1:4] for r in telemetry], dtype=float)  # (N,3)
    tm_angles = np.array([r[4:7] for r in telemetry], dtype=float)  # (N,3) roll,pitch,yaw
    if len(t_telem) < 2 or len(detections) == 0:
        return []
    # Отбрасываем детекции вне диапазона
    d_times = [d[0] for d in detections]
    left  = bisect_left(d_times,  t_telem[0])
    right = bisect_right(d_times, t_telem[-1])
    dets = detections[left:right]
    if not dets:
        return []
    #рассчитаем x' y' для текущей детекции (координаты с учетом дисторсии и матрицы камеры)
    uv = np.array([[d[2], d[3]] for d in dets], dtype=np.float32).reshape(-1, 1, 2)
    xy_rel = cv2.undistortPoints(uv, K, dist).reshape(-1, 2)
    # Формруем наборы детекий
    result = []
    N = len(t_telem)
    j = 1  # указатель на правую запись пары
    for k, (tau, label, u, v) in enumerate(dets):
        # Определяем границы телеметрий между кторыми лежит детекция
        while j < N - 1 and t_telem[j] < tau:
            j += 1
        i = j - 1
        t0, t1 = t_telem[i], t_telem[j]
        dt = t1 - t0
        # Интерполируем координату
        w = (tau - t0) / dt if dt > 0 else 0.0
        p = tm_points[i] + w * (tm_points[j] - tm_points[i])
        # Интерполируем углы по кратчайшей дуге
        delta = wrap_pi(tm_angles[j] - tm_angles[i])
        angles = tm_angles[i] + w * delta
        # Формируем набор данных для детекции
        R = euler_to_R(*angles)
        C = p + R @ t_bc
        d = R @ R_bc @ np.array([xy_rel[k,0], xy_rel[k,1], 1.0])
        # У двух одинаковых грузов в одном кадре совпадают и время, и метка.
        result.append((label, C, d))
    return result


def cluster_points(xy, labels, r_merge, r_min):
    """
    Кластризация детектированных точек.
    xy: (M, 2) float — точки на плоскости z=h
    r_merge : ширина кластера
    r_min мнимальный размер кластера
    Возвращает: список центров для найденых кластеров
    """

    # Словерь сетки:  ключ (метка, индекс ячейки X, индекс ячейки Y)
    # значение - индексы кластеров, центры которых сейчас лежат в ячейке.
    grid = defaultdict(set)
    # Список кластеров [ключ, центр_X, центр_Y, число_точек, ячейка_X, ячейка_Y, голоса].
    clusters = []  # [label, cx, cy, count, gx, gy]
    r2 = r_merge * r_merge
    # Проходимся по всем детекциям
    for (x, y), observation in zip(xy, labels):
        # У груза объединяем наблюдения по цвету и позиции, у QR сохраняем весь код.
        label = observation.rsplit("_", 1)[0] if observation.startswith("cargo:") else observation
        x, y = float(x), float(y)
        # Определяем размеры ячейки, в которую попала новая точка.
        gx = int(np.floor(x / r_merge))
        gy = int(np.floor(y / r_merge))
        # Ищем ближайший существующий кластер с той же label,
        # если его центр удалён не более чем на r_merge.
        best_id = -1
        best_dist2 = float('inf')
        #  Проверяем свою и 8 соседних ячеек (область 3 x 3):
        for cx in range(gx - 1, gx + 2):
            for cy in range(gy - 1, gy + 2):
                # Метка является частью ключа: разные label не объединяются.
                for idx in grid.get((label, cx, cy), ()):
                    cluster = clusters[idx]
                    # Считаем квадрат евклидова расстояния от точки до центра текущего  кластера
                    dx = x - cluster[1]
                    dy = y - cluster[2]
                    dist2 = dx * dx + dy * dy
                    if dist2 <= r2 and dist2 < best_dist2:
                        # Запонимаем индекс и расстояние до ближайшего кластера
                        best_id = idx
                        best_dist2 = dist2
        # Если подходящих кластеров нет: создаём кластер из одной точки.
        if best_id < 0:
            idx = len(clusters)
            clusters.append([label, x, y, 1, gx, gy, Counter([observation])])
            # Добавляем центр нового кластера в пространственную сетку.
            grid[(label, gx, gy)].add(idx)
        else:
            # Добавляем точку к найденному кластеру.
            cluster = clusters[best_id]
            cluster[3] += 1
            cluster[6][observation] += 1
            count = cluster[3]
            # Пересчитываем арифметическое среднее без хранения всех точек:
            # new_center = old_center + (point - old_center) / count.
            cluster[1] += (x - cluster[1]) / count
            cluster[2] += (y - cluster[2]) / count
            # После изменения центра кластер может перейти в другую ячейку.
            new_gx = int(np.floor(cluster[1] / r_merge))
            new_gy = int(np.floor(cluster[2] / r_merge))
            if (new_gx, new_gy) != (cluster[4], cluster[5]):
                # Удаляем индекс из старой ячейки и заносим в новую.
                grid[(label, cluster[4], cluster[5])].remove(best_id)
                grid[(label, new_gx, new_gy)].add(best_id)
                # Запоминаем новое положение центра в сетке.
                cluster[4] = new_gx
                cluster[5] = new_gy
    # Формируем список подтверждённых объектов
    result = []
    for cluster in clusters:
        _, x, y, count, _, _, votes = cluster
        label, support = votes.most_common(1)[0]
        # При спорной классификации ждём подтверждения на следующих кадрах.
        if count < r_min or support * 2 <= count:
            continue
        # Добавляем подтверждённый объект в результат
        center = np.array([x, y], dtype=np.float64)
        result.append((label, center))
    return result


def get_object_position(heights, r_merge, r_min,
    detections, telemetry, K, dist, R_bc, t_bc) :
    """
    Ищем центр (центры ) кластеров точек текущего обьекта
    heights : таблица высот
    Возвращает: список центров для кластеров точкек текущего обьекта
    """
    # Считаем цнетр камеры C и вектор к обьекту d  для каждой детекции
    mapping = build_map(detections, telemetry, K, dist, R_bc, t_bc)
    if not mapping:
        return []
    # Расчитываем координаты X Y точки обьекта по пересечению луча с z = h
    xy     = []   # [(x, y)]
    labels = []   # [label]
    # Определяем коэффицнеты уравления прямой L(i) = C(i) + s*d(i)
    for lbl, C, d in mapping:
        # Верх куба находится выше, чем верх цилиндра и треугольной призмы.
        if lbl.startswith("qr:"):
            h = heights["qr"]
        else:
            h = heights.get(lbl.rsplit("_", 1)[-1], heights["cargo"])
        # Луч параллелен плоскости
        if abs(d[2]) < 1e-9:
            continue
        # Скаляр s из условния h = Cz(i) + s * dz(i)
        s = (h - C[2]) / d[2]
        # Плоскость позади камеры
        if s <= 0:
            continue
        # Добавляем точку в массив
        P = C + s * d
        xy.append((P[0], P[1]))
        labels.append(lbl)
    # Кластеризируем полученные точки
    xy     = np.array(xy, dtype=float)
    labels = np.array(labels)
    return cluster_points(xy, labels, r_merge, r_min)
