#!/usr/bin/env python3
"""Генерирует полигон и запускает Gazebo с тележкой и, по флагу, дроном Clover."""

import argparse
import os
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seed", type=int, default=42, help="Начальное значение генератора")
    parser.add_argument("--task",type=int,choices=(1, 2),default=1, help="Номер задачи: 1 — B1, 2 — B2")
    args = parser.parse_args()

    # Запуск генерации
    generator = ROOT / "scripts/generate_world.py"
    subprocess.check_call([sys.executable, str(generator), "--seed", str(args.seed)])

    launch_file = "transport_zone.launch" if args.task == 1 else "autonomic_mission.launch"
    target = ["polygon", launch_file]
    if args.task == 2:
        target.append(f"seed:={args.seed}")
    # Запуск roslaunch
    os.execvp("roslaunch", ["roslaunch", *target])

if __name__ == "__main__":
    main()
