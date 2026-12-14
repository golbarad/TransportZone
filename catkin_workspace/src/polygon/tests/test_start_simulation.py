"""Проверка повторного запуска без ROS и Gazebo."""

import importlib.util
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

script = Path(__file__).resolve().parents[1] / "scripts/start_simulation.py"
spec = importlib.util.spec_from_file_location("start_simulation", script)
start = importlib.util.module_from_spec(spec)
spec.loader.exec_module(start)


class StartSimulationTest(unittest.TestCase):
    def test_linux_processes_and_tcp_states(self):
        with tempfile.TemporaryDirectory() as folder:
            proc = Path(folder)
            for pid, name, state in [(1, "gzserver", "Z"), (2, "gzclient", "S"),
                                     (3, "px4", "R"), (4, "gzserver", "S"),
                                     (5, "other (app)", "S")]:
                entry = proc / str(pid)
                entry.mkdir()
                (entry / "stat").write_text(f"{pid} ({name}) {state} 1")
            (proc / "net").mkdir()
            (proc / "net/tcp").write_text(
                "header\n0: 00000000:2C51 00000000:0000 0A\n"
                "1: 0100007F:2C2F 0100007F:FFFF 06\n"
            )
            active = ["gzclient (PID 2)", "px4 (PID 3)", "gzserver (PID 4)", "TCP 11345 (Gazebo)"]
            self.assertCountEqual(start.simulation_conflicts(proc), active)
            (proc / "net/tcp6").write_text(
                "header\n0: 00000000:11D0 00000000:0000 0A\n"
                "1: 00000000:2C2F 00000000:0000 0A\n"
            )
            self.assertCountEqual(start.simulation_conflicts(proc),
                                  active + ["TCP 4560 (PX4 SITL)", "TCP 11311 (ROS master)"])

    def test_retry_when_previous_process_exits(self):
        with patch.object(start, "simulation_conflicts", side_effect=[["gzserver (PID 4)"], []]), \
                patch.object(start.time, "sleep") as sleep, patch.object(start.sys, "stderr"):
            start.wait_for_simulation(30)
            sleep.assert_called_once()

    def test_conflict_does_not_overwrite_world_or_launch_ros(self):
        with patch.object(start.sys, "argv", ["start_simulation.py", "--wait-timeout", "0"]), \
                patch.object(start, "simulation_conflicts", return_value=["TCP 4560 (PX4 SITL)"]), \
                patch.object(start.subprocess, "check_call") as generate, \
                patch.object(start.os, "execvp") as launch:
            with self.assertRaisesRegex(SystemExit, "TCP 4560"):
                start.main()
            generate.assert_not_called()
            launch.assert_not_called()

    @patch.dict(start.os.environ, {"DISPLAY": ":1"})
    def test_clear_resources_preserve_task_and_seed(self):
        for task, filename in [(1, "transport_zone.launch"), (2, "autonomic_mission.launch")]:
            argv = ["start_simulation.py", "--seed", "77", "--task", str(task)]
            with patch.object(start.sys, "argv", argv), \
                    patch.object(start, "simulation_conflicts", return_value=[]), \
                    patch.object(start.subprocess, "check_call") as generate, \
                    patch.object(start.os, "execvp") as launch:
                start.main()
                self.assertEqual(generate.call_args[0][0][-2:], ["--seed", "77"])
                extra = ["seed:=77"] if task == 2 else []
                launch.assert_called_once_with("roslaunch", ["roslaunch", "polygon", filename] + extra)

    @patch.dict(start.os.environ, {}, clear=True)
    def test_virtual_display_for_camera(self):
        with patch.object(start.sys, "argv", ["start_simulation.py", "--task", "2"]), \
                patch.object(start, "simulation_conflicts", return_value=[]), \
                patch.object(start.shutil, "which", return_value="/usr/bin/xvfb-run"), \
                patch.object(start.subprocess, "check_call"), patch.object(start.os, "execvp") as launch:
            start.main()
            self.assertEqual(start.os.environ["LIBGL_ALWAYS_SOFTWARE"], "1")
            launch.assert_called_once_with("xvfb-run", [
                "xvfb-run", "-a", "-s", "-screen 0 1600x1200x24",
                "roslaunch", "polygon", "autonomic_mission.launch", "seed:=42",
            ])

    @patch.dict(start.os.environ, {"DISPLAY": ""})
    def test_missing_xvfb_stops_before_generation(self):
        with patch.object(start.sys, "argv", ["start_simulation.py"]), \
                patch.object(start, "simulation_conflicts", return_value=[]), \
                patch.object(start.shutil, "which", return_value=None), \
                patch.object(start.subprocess, "check_call") as generate:
            with self.assertRaisesRegex(SystemExit, "xvfb-run"):
                start.main()
            generate.assert_not_called()


if __name__ == "__main__":
    unittest.main()
