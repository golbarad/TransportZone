#!/usr/bin/env python3
"""Генерирует полигон и запускает Gazebo с тележкой и, по флагу, дроном Clover."""

import argparse
import os
import subprocess
import sys
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]


def main():
    """
        Генерирует мир по seed и запускает roslaunch
    """
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seed", type=int, default=42, help="Начальное значение генератора")
    args = parser.parse_args()
    # Мир пересоздаётся перед каждым запуском: положение объектов зависит от seed.
    generator = ROOT / "scripts/generate_world.py"
    subprocess.check_call([sys.executable, str(generator), "--seed", str(args.seed)])
    target = ["polygon", "simulation.launch"]
    # roslaunch получает сигналы терминала напрямую и останавливает дочерние узлы по Ctrl+C.
    os.execvp("roslaunch", ["roslaunch", *target])


if __name__ == "__main__":
    main()
