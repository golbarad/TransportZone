#!/usr/bin/env python3
"""Генерирует полигон и запускает симуляцию B1 или B2."""

import argparse
import os
import shutil
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
PORTS = {11345: "Gazebo", 11311: "ROS master", 4560: "PX4 SITL"}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seed", type=int, default=42, help="Начальное значение генератора")
    parser.add_argument("--task", type=int, choices=(1, 2), default=1, help="Номер задачи: 1 — B1, 2 — B2")
    args = parser.parse_args()    
    if args.task == 1:
        # Запуск генерации мира
        generator = ROOT / "scripts/generate_world.py"
        subprocess.check_call([sys.executable, str(generator), "--seed", str(args.seed)])
        target = ["polygon", "transport_zone.launch"]
    else:
        # Запуск автономной миссии в существующем мире
        target = ["polygon", "autonomic_mission.launch", f"seed:={args.seed}","start_world:=false"]
    os.execvp("roslaunch", ["roslaunch", *target])

if __name__ == "__main__":
    main()
