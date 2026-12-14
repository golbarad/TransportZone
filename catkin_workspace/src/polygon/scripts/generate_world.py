#!/usr/bin/env python3
"""Генерирует мир Gazebo, текстуры, карту ArUco и судейскую таблицу по seed."""

import argparse
import csv
import math
import random
import xml.etree.ElementTree as ET
from pathlib import Path

import cv2
import numpy as np
import qrcode
import yaml

ROOT = Path(__file__).resolve().parents[1]

""" Параметры обьектов"""

POLE_RADIUS = 0.15
# Половина диагонали квадрата со стороной 0,36 м, округлённая вверх до миллиметра.
SQUARE_RADIUS = 0.255
PLATFORM_RADIUS = 0.65  # Радиус платформы
ROUTE_CLEARANCE = PLATFORM_RADIUS + 0.05
# Цвета грузов
CARGO_COLORS = {
    "red": "1 0 0 1",
    "green": "0 1 0 1",
    "blue": "0 0 1 1",
    "yellow": "1 1 0 1",
}
# В OBJ сначала заданы вершины основания, затем вершины верхней грани.
TRIANGLE_OBJ = """\
v -0.125 -0.125 0
v 0.125 -0.125 0
v 0 0.125 0
v -0.125 -0.125 0.2
v 0.125 -0.125 0.2
v 0 0.125 0.2
f 3 2 1
f 4 5 6
f 1 2 5
f 1 5 4
f 2 3 6
f 2 6 5
f 3 1 4
f 3 4 6
"""

def add_text(parent, tag, value):
    ET.SubElement(parent, tag).text = str(value)

def add_geometry(parent, shape, dimensions):
    """
        Задаёт геометрию детали в формате SDF.
        @ parent  — узел, в который записывается геометрия.
        @ shape  — тип формы SDF: plane, box, cylinder или mesh.
        @ dimensions  — для plane это (длина, ширина), для box — (длина, ширина, высота), для cylinder — (радиус, длина).
    """
    geometry = ET.SubElement(parent, "geometry")
    element = ET.SubElement(geometry, shape)
    if shape in ("plane", "box"):
        if shape == "plane":
            add_text(element, "normal", "0 0 1")
        add_text(element, "size", " ".join(map(str, dimensions)))
    elif shape == "cylinder":
        radius, length = dimensions
        add_text(element, "radius", radius)
        add_text(element, "length", length)
    elif shape == "mesh":
        uri, scale = dimensions
        add_text(element, "uri", uri)
        add_text(element, "scale", scale)


def add_part(link, name, shape, dimensions, pose, color=None, material=None, collision=True):
    """
        Добавляет к звену модели видимую деталь и её геометрию для столкновений.
        @ link — звено SDF, которому принадлежит деталь.
        @ name  — основа имён элементов
        @ shape  — форма детали: plane, box, cylinder или mesh.
        @ dimensions  — размеры выбранной формы или пара (URI, масштаб) для сетки.
        @ pose  — положение и ориентация относительно звена в пространстве
        @ color  — четыре компоненты RGBA через пробел для детали без именованного материала.
        @ material  — имя материала OGRE. Если оно задано, используется вместо color.
        @ collision  — при True, добавляется геометрия для расчёта столкновений.
    """
    visual = ET.SubElement(link, "visual", name=f"{name}_visual")
    add_text(visual, "pose", pose)
    add_geometry(visual, shape, dimensions)
    appearance = ET.SubElement(visual, "material")
    if material:
        script = ET.SubElement(appearance, "script")
        add_text(script, "uri", (ROOT / "models/materials/scripts").as_uri())
        add_text(script, "uri", (ROOT / "models/materials/textures").as_uri())
        add_text(script, "name", material)
    else:
        add_text(appearance, "ambient", color)
        add_text(appearance, "diffuse", color)

    if collision:
        collider = ET.SubElement(link, "collision", name=f"{name}_collision")
        add_text(collider, "pose", pose)
        add_geometry(collider, shape, dimensions)


def add_model_link(world, name, x, y, z=0, *, kinematic=False):
    """Создаёт модель с одним статическим или кинематическим звеном."""
    model = ET.SubElement(world, "model", name=name)
    add_text(model, "static", "false" if kinematic else "true")
    add_text(model, "pose", f"{x} {y} {z} 0 0 0")
    link = ET.SubElement(model, "link", name="body")
    if kinematic:
        add_text(link, "kinematic", "true")
        add_text(link, "gravity", "false")
    return link


def texture(name, image, materials):
    """
        Сохраняет текстуру PNG и регистрирует её материал OGRE.
        @ name  — именя файла PNG и имени материала.
        @ image  — массив пикселей для записи через OpenCV.
        @ materials  — список, в конец которого добавляется текст определения материала.    
         в фомрате str — имя материала вида TZone/<name> 
    """
    path = ROOT / "models/materials/textures" / f"{name}.png"
    if not cv2.imwrite(str(path), image):
        raise RuntimeError(f"Cannot save texture: {path}")
    # Отключённая фильтрация сохраняет резкие границы ячеек QR и ArUco в Gazebo.
    materials.append(f"""
        material TZone/{name}
        {{
            technique
            {{
                pass
                {{
                    lighting off
                    depth_write on

                    cull_hardware none
                    cull_software none

                    texture_unit
                    {{
                        texture {name}.png
                        filtering none
                        tex_address_mode clamp
                    }}
                }}
            }}
        }}
        """)
    return f"TZone/{name}"


def marker(marker_id):
    """
        Рисует метку ArUco из словаря DICT_4X4_250.
    """
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_250)
    if hasattr(cv2.aruco, "generateImageMarker"):
        image = cv2.aruco.generateImageMarker(dictionary, marker_id, 600) 
    else:
        image = cv2.aruco.drawMarker(dictionary, marker_id, 600) 
    return cv2.copyMakeBorder(image, 60, 60, 60, 60, cv2.BORDER_CONSTANT, value=255)


def distance_segment(point, start, end):
    """
        Вычисляет кратчайшее расстояние от точки до конечного отрезка на плоскости.
        @ point координаты (x, y) проверяемой точки.
        @ start,end координаты начала/конца отрезка
    """
    dx, dy = end[0] - start[0], end[1] - start[1]
    px, py = point[0] - start[0], point[1] - start[1]
    # За концами отрезка ближайшей точкой служит соответствующая вершина маршрута.
    fraction = max(0, min(1, (px * dx + py * dy) / (dx * dx + dy * dy)))
    return math.hypot(px - fraction * dx, py - fraction * dy)


def checked_route_segments(route, pole):
    """Возвращает отрезки замкнутого маршрута, проверив зазор до столба """

    if len(route) < 2 or any(len(p) != 2 or not all(map(math.isfinite, p)) for p in route):
        raise ValueError("Маршрут должен содержать хотя бы две конечные точки (x, y)")
    if len(pole) != 2 or not all(map(math.isfinite, pole)):
        raise ValueError("Нужны конечные координаты столба (x, y)")
    segments = list(zip(route, route[1:] + route[:1]))
    for start, end in segments:
        if start == end:
            raise ValueError(f"Нулевая длина участка маршрута {start} — {end}")
        if distance_segment(pole, start, end) < POLE_RADIUS + ROUTE_CLEARANCE:
            raise ValueError(f"Участок маршрута {start} — {end} проходит слишком близко к столбу {pole}")
    return segments


class PlacementArea:
    """
        Класс инкапсулирующий полигон c обьектами
        Хранит занятые места, общие для грузов и контейнеров одного мира.
    """
    def __init__(self, rng, marker_positions, segments, pole):
        """
           @ rng — генератор для выбора свободных координат.
           @ marker_positions — центры напольных меток (x, y) в метрах.
           @ segments — проверенные отрезки замкнутого маршрута платформы: пары точек (x, y) в метрах.
           @ pole  — координаты (x, y) центра столба в метрах. Место столба сразу помечается занятым.
        """
        self.rng = rng
        self.marker_positions = marker_positions
        #self.segments = list(zip(route, route[1:] + route[:1]))
        self.segments = segments
        self.occupied = [(*pole, POLE_RADIUS)]

    def reserve_place(self, radius):
        """
            Резервирует место для обьекта с описаной окружностью радиусом radius
         с  учётом меток, маршрута и ранее размещённых объектов.          
        """
        marker_clearance = radius + SQUARE_RADIUS + 0.03
        # Запас на поворот
        route_clearance = radius + ROUTE_CLEARANCE
        for _ in range(20_000):
            point = (round(self.rng.uniform(0.2, 8.8), 4), round(self.rng.uniform(0.2, 6.8), 4))
            if any(math.dist(point, pos) < marker_clearance for pos in self.marker_positions):
                continue
            if any(
                math.dist(point, (x, y)) < radius + other_radius + 0.04
                for x, y, other_radius in self.occupied
            ):
                continue
            if any(distance_segment(point, a, b) < route_clearance for a, b in self.segments):
                continue
            self.occupied.append((*point, radius))
            return point
        raise RuntimeError("No collision-free position")


def add_world(sdf):
    """
        Создаёт обьект мира Gazebo с физикой ODE, солнцем и полом.
    """
    world = ET.SubElement(sdf, "world", name="transport_zone")
    # Временное отклбчение теней
    scene = ET.SubElement(world, "scene")
    add_text(scene, "shadows", "false")    
    # Плагин проверки персчения со столбом
    #guard = ET.SubElement(world, "plugin", name="platform_guard", filename="libpolygon_platform_guard.so")
    #add_text(guard, "platform_radius", PLATFORM_RADIUS)
    physics = ET.SubElement(world, "physics", type="ode", name="physics")
    add_text(physics, "max_step_size", 0.004) #0.01
    add_text(physics, "real_time_update_rate", 250)
    add_text(ET.SubElement(world, "include"), "uri", "model://sun")
    # Создаем обьект пола
    floor = add_model_link(world, "floor", 4.5, 3.5, -0.05)
    add_part(floor, "ground", "box", (11, 9, 0.1), "0 0 0 0 0 0", "0.65 0.65 0.65 1")
    return world


def marker_positions():
    """
        Возвращает центры напольных меток в порядке их идентификаторов: 10 столбцов на 8 строк.
    """
    return [(x, y) for y in range(8) for x in range(10)]


def checked_drone_spawn(drone, segments, pole):
    """
        Проверяет точку появления дрона, заданную в config/drone.yaml.
        Штатный clover_description/launch/spawn_drone.launch ставит модель в (0, 0, 0.3),
        поэтому точка обязана совпадать с центром метки spawn_marker, а метка — с началом координат.
        @ drone  — параметры из config/drone.yaml.
        @ segments  — отрезки маршрута тележки в порядке обхода.
        @ pole  — координаты (x, y) столба.
    """
    marker_id = drone["spawn_marker"]
    if isinstance(marker_id, bool) or not isinstance(marker_id, int):
        raise ValueError("drone.spawn_marker должен быть целым числом")
    positions = marker_positions()
    if not 0 <= marker_id < len(positions):
        raise ValueError(f"drone.spawn_marker={marker_id} вне диапазона 0..{len(positions) - 1}")
    point = positions[marker_id]
    if point != (0, 0):
        raise ValueError(f"Метка {marker_id} имеет центр {point}, а штатный спавн ставит дрон в (0, 0)")
    clearance = float(drone["spawn_clearance"])
    if clearance <= 0:
        raise ValueError("drone.spawn_clearance должен быть положительным")
    for start, end in segments:
        if distance_segment(point, start, end) < clearance:
            raise ValueError(
                f"Точка появления дрона {point} ближе {clearance} м к маршруту {start} — {end}"
            )
    if math.dist(point, pole) < clearance + POLE_RADIUS:
        raise ValueError(f"Точка появления дрона {point} ближе {clearance} м к столбу {pole}")
    return point


def add_ground_markers(world, materials):
    """
        Размещает напольные метки ArUco и записывает их карту в config/nto_map.txt.
        @ world  — элемент SDF <world>, в который добавляются модели.
        @ materials  — список, который пополняется определениями материалов напольных меток.
    """
    positions = marker_positions()
    map_lines = ["# id length x y z rot_z rot_y rot_x\n"]
    for marker_id, (x, y) in enumerate(positions):
        name = f"aruco_{marker_id}"
        # Получаем текстуру маркера с заданным id
        material = texture(name, marker(marker_id), materials)
        link = add_model_link(world, name, x, y)
        # Добавляем маркер размером 34 мм (метка + рамка), поднятый на 1 мм по оси z.
        add_part(link, "tag", "plane", (0.34, 0.34), "0 0 0.001 0 0 0",
                material=material, collision=False)
        map_lines.append(f"{marker_id} 0.3 {x} {y} 0 0 0 0\n")
    (ROOT / "config/nto_map.txt").write_text("".join(map_lines), encoding="utf-8")
    return positions


def add_cargos(world, count, rng, area):
    """
        Размещает грузы и подготавливает записи ground_truth.
        @ world — мир в который добавляются модели.
        @ count  — количество грузов. (не менее шести).
        @ rng — генератор для выбора и перемешивания цветов и форм.
        @ area — область размещения, в которой резервируется место для каждого объекта.
    """
    mesh = ROOT / "models/triangle.obj"
    mesh.write_text(TRIANGLE_OBJ, encoding="utf-8")
    # Набор параметров для каждого типа грузов
    shapes = {
        "cube": ("box", (0.25, 0.25, 0.25), "0 0 .125 0 0 0", 0.25),
        "cylinder": ("cylinder", (0.125, 0.2), "0 0 .1 0 0 0", 0.2),
        "triangle": ("mesh", (mesh.as_uri(), "1 1 1"), "0 0 0 0 0 0", 0.2),
    }
    color_options = list(CARGO_COLORS)
    shape_options = list(shapes)
    # Каждый цвет и форма встречаются хотя бы раз. Порядок выборок определяет мир для seed.
    colors = color_options + [
        rng.choice(color_options) for _ in range(count - len(color_options))
    ]
    cargo_shapes = shape_options + [
        rng.choice(shape_options) for _ in range(count - len(shape_options))
    ]
    rng.shuffle(colors)
    rng.shuffle(cargo_shapes)

    # Форимруем строки с описанием груза
    cargos = []
    for index, (color, shape) in enumerate(zip(colors, cargo_shapes)):
        x, y = area.reserve_place(0.18)
        name = f"cargo_{index}"
        # Добавляем груз в модель
        link = add_model_link(world, name, x, y)
        geometry, dimensions, pose, height = shapes[shape]
        add_part(link, "shape", geometry, dimensions, pose, CARGO_COLORS[color])
        # Добавем груз в список
        cargos.append((name, "cargo", x, y, height, color, shape))
    return cargos


def add_containers(world, count, rng, area, materials):
    """
        Размещает контейнеры с  QR-кодами.
        @ world мир, в который добавляются модели.
        @ count — число контейнеров. Для кодов доступны 10 000 уникальных значений.
        @ rng  — генератор для выбора номеров контейнеров без повторений.
        @ area  — область размещения, в которой резервируется место для каждого объекта.
        @ materials — список, который пополняется материалами с изображениями QR-кодов.
    """
    # Форимруем строки с описанием контейнера
    rows = []
    for index, code in enumerate(rng.sample(range(10_000), count)):
        x, y = area.reserve_place(SQUARE_RADIUS)
        name = f"container_{index}"
        identifier = f"CNT-{code:04d}"
        # Добавляем контейнер в модель
        link = add_model_link(world, name, x, y)
        add_part(link, "box", "box", (0.36, 0.36, 0.1), "0 0 .05 0 0 0", "0.8 0.8 0.8 1")
        image = np.array(qrcode.make(identifier).convert("L"))
        material = texture(name, image, materials)
        # Добавляем контейнер в cписок
        add_part(link, "qr", "plane", (0.35, 0.35), "0 0 .101 0 0 0",
                 material=material, collision=False)
        rows.append((name, "container", x, y, 0.1, "", identifier))
    return rows


def add_platform(world, start, materials, deck_z):
    """
        Создаёт модель платформы с колёсами и посадочной меткой ArUco 120.
        @ world — элемент SDF <world>, в который добавляются модели.
        @ start  — начальные координаты платформы (x, y) в метрах.
        @ deck_z — высота верхней поверхности в метрах.
        @ materials  — список, в который добавляется описание материала посадочной метки.
    """
    axle_z = 0.13
    thickness = 0.08
    if not math.isfinite(deck_z) or deck_z <= 2 * axle_z:
        raise ValueError("deck_z должен быть выше верхней точки колёс (0.26 м)")
    # Кинематическое звено передаёт движение через трение при касании.
    link = add_model_link(world, "mobile_platform", *start, kinematic=True)
    # Площадка платформы
    add_part(link, "deck", "box", (0.8, 0.8, thickness),
             f"0 0 {deck_z - thickness / 2} 0 0 0", "0.6 0.6 0.6 1")
    chassis_height = deck_z - thickness - axle_z
    add_part(link, "chassis", "box", (0.65, 0.6, chassis_height),
             f"0 0 {axle_z + chassis_height / 2} 0 0 0", "0.2 0.2 0.2 1")
    # Колёса остаются на полу при изменении deck_z.
    for x in (-0.24, 0.24):
        for y in (-0.36, 0.36):
            add_part(link, f"wheel_{x}_{y}", "cylinder", (axle_z, 0.1),
                     f"{x} {y} {axle_z} 1.5707963 0 0", "0.08 0.08 0.08 1")
    # Добавляем маркер с ID 120
    material = texture("aruco_120", marker(120), materials)
    add_part(link, "landing", "plane", (0.48, 0.48), f"0 0 {deck_z + 0.001} 0 0 0",
             material=material, collision=False)


def generate(seed):
    """
        Генерирует мир Gazebo по seed конфигурации полигона и маршруту платформы.
    """
    rng = random.Random(seed)
    #Получаем парметры конфигурации
    config = yaml.safe_load((ROOT / "config/polygon.yaml").read_text(encoding="utf-8"))
    platform = yaml.safe_load((ROOT / "config/platform.yaml").read_text(encoding="utf-8"))
    route = platform["route"]
    pole = config["pole"]
    # Получаем сегменты траектории
    segments = checked_route_segments(route, pole)
    # Проверяем, что дрон появляется над меткой 0 вне маршрута и столба
    drone = yaml.safe_load((ROOT / "config/drone.yaml").read_text(encoding="utf-8"))
    checked_drone_spawn(drone, segments, pole)
    if config["cargo_count"] < 6:
        raise ValueError("cargo_count must be at least 6")
    directories = ("models/materials/scripts", "models/materials/textures", "worlds", "ground_truth")
    for directory in directories:
        (ROOT / directory).mkdir(parents=True, exist_ok=True)

    # Инициаоирем мир
    sdf = ET.Element("sdf", version="1.6")
    world = add_world(sdf)
    # Добавляем метки aruco
    materials = []
    markers = add_ground_markers(world, materials)
    # Инициалируем область грузов
    area = PlacementArea(rng, markers, segments, pole)
    # Доьавлем столб
    pole_link = add_model_link(world, "pole", *pole)
    add_part(pole_link, "pole", "cylinder", (POLE_RADIUS, 3), "0 0 1.5 0 0 0", "0.4 0.4 0.4 1")
    rows = [("pole", "pole", *pole, 1.5, "", "")]
    # Добавляем грузы, контейрнеы и платфорому
    rows.extend(add_cargos(world, config["cargo_count"], rng, area))
    rows.extend(add_containers(world, config["container_count"], rng, area, materials))
    add_platform(world, route[0], materials, float(drone["deck_z"]))
    # Загружаем описание текструр
    material_path = ROOT / "models/materials/scripts/tzone.material"
    material_path.write_text("\n".join(materials), encoding="utf-8")
    # Сохрачнем положмения обьектов
    world_path = ROOT / "worlds/polygon.world"
    ET.ElementTree(sdf).write(world_path, encoding="utf-8", xml_declaration=True)
    truth_path = ROOT / "ground_truth" / f"ground_truth_{seed}.csv"
    with truth_path.open("w", newline="", encoding="utf-8") as file:
        writer = csv.writer(file)
        writer.writerow(("name", "type", "x", "y", "z_top_or_pole_center", "color", "shape_or_code"))
        writer.writerows(rows)
    print(f"Generated seed={seed}: {world_path}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seed", type=int, default=42, help="Начальное значение генератора")
    generate(parser.parse_args().seed)
