#!/usr/bin/env python3
"""Генерирует полигон и запускает Gazebo с опциональной моделью Clover."""

import argparse
import os
import subprocess
import sys
import xml.etree.ElementTree as ET
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]


def package(name):
    path = subprocess.check_output(["rospack", "find", name], text=True)
    return Path(path.strip())

def write_aruco_launch():
    launch = ET.parse(package("clover") / "launch/aruco.launch")
    root = launch.getroot()
    for arg in root.findall("arg[@name='aruco_map']"):
        arg.set("default", "true")
    # Длина по умолчанию относится к посадочной метке. Размеры напольных меток задаёт карта.
    for arg in root.findall("arg[@name='length']"):
        arg.set("default", "0.4")
    for param in root.findall("node[@name='aruco_map']/param[@name='map']"):
        param.set("value", str(ROOT / "config/nto_map.txt"))

    path = ROOT / "launch/generated_aruco.launch"
    launch.write(path, encoding="utf-8")
    return path


def prepare_drone_launch():
    launch = ET.parse(package("clover_simulation") / "launch/simulator.launch")
    root = launch.getroot()
    world_configured = False
    for include in root.findall("include"):
        source = include.get("file", "")
        if "empty_world.launch" in source:
            for arg in include.findall("arg[@name='world_name']"):
                arg.set("value", str(ROOT / "worlds/polygon.world"))
                world_configured = True
        if source.endswith("/clover.launch"):
            # Свой launch с картой полигона подключаем ниже. Два экземпляра ArUco конфликтуют.
            for arg in include.findall("arg[@name='aruco']"):
                include.remove(arg)
            ET.SubElement(include, "arg", name="aruco", value="false")
    if not world_configured:
        raise RuntimeError("Unsupported simulator.launch: world_name not found")

    aruco_path = write_aruco_launch()
    ET.SubElement(root, "include", file=str(aruco_path))
    node = ET.SubElement(
        root, "node", pkg="polygon", type="platform_controller.py",
        name="platform_controller", output="screen",
    )
    ET.SubElement(node, "rosparam", command="load", file=str(ROOT / "config/platform.yaml"))
    path = ROOT / "launch/generated_simulation.launch"
    launch.write(path, encoding="utf-8")
    return path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seed", type=int, default=42, help="Начальное значение генератора")    
    #parser.add_argument("--drone", action="store_true", help="Подключить модель Clover")
    args = parser.parse_args()

    generator = ROOT / "scripts/generate_world.py"
    subprocess.check_call([sys.executable, str(generator), "--seed", str(args.seed)])
    #target = [str(prepare_drone_launch())] if args.drone else ["polygon", "polygon.launch"]
    target = ["polygon", "polygon.launch"]
    # roslaunch получает сигналы терминала напрямую и останавливает дочерние узлы по Ctrl+C.
    os.execvp("roslaunch", ["roslaunch", *target])


if __name__ == "__main__":
    main()
