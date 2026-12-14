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

# def simulation_conflicts(proc=Path("/proc")):
#     """Проверяет процессы и TCP-слушатели Linux без подключения к симулятору."""
#     conflicts = []
#     for entry in proc.iterdir():
#         if not entry.name.isdigit():
#             continue
#         try:
#             # Имя в /proc/PID/stat может содержать пробелы и круглые скобки.
#             head, _, fields = (entry / "stat").read_bytes().rpartition(b") ")
#         except (FileNotFoundError, ProcessLookupError, PermissionError):
#             continue  # Процесс уже завершился или недоступен.
#         name = head.partition(b"(")[2]
#         if name in (b"gzserver", b"gzclient", b"px4") and fields[:1] not in (b"Z", b"X"):
#             conflicts.append(f"{name.decode()} (PID {entry.name})")

#     listening = set()
#     for table in ("tcp", "tcp6"):
#         path = proc / "net" / table
#         if table == "tcp6" and not path.exists():
#             continue
#         for line in path.read_text().splitlines()[1:]:
#             fields = line.split()
#             if fields[3] == "0A":  # LISTEN. TIME_WAIT не мешает повторному запуску.
#                 listening.add(int(fields[1].split(":")[1], 16))
#     for port, service in PORTS.items():
#         if port in listening:
#             conflicts.append(f"TCP {port} ({service})")
#     return conflict

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seed", type=int, default=42, help="Начальное значение генератора")
    parser.add_argument("--task", type=int, choices=(1, 2), default=1, help="Номер задачи: 1 — B1, 2 — B2")
    args = parser.parse_args()    
    # Запуск генерации
    generator = ROOT / "scripts/generate_world.py"
    subprocess.check_call([sys.executable, str(generator), "--seed", str(args.seed)])
    launch_file = "transport_zone.launch" if args.task == 1 else "autonomic_mission.launch"
    target = ["polygon", launch_file]    
    target.append(f"seed:={args.seed}")
    # Запуск roslaunch
    os.execvp("roslaunch", ["roslaunch", *target])

if __name__ == "__main__":
    main()
