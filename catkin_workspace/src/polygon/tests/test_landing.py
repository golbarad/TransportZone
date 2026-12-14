"""Проверка handle_landing без запуска ROS и Gazebo."""

import runpy
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch


class LandingTest(unittest.TestCase):
    def setUp(self):
        names = ("rospy", "tf2_ros", "clover.srv", "mavros_msgs.msg", "mavros_msgs.srv",
                 "sensor_msgs.msg", "std_srvs.srv", "numpy", "object_detector", "clover_controller")
        deps = {name: Mock() for name in names}
        with patch.dict(sys.modules, deps):
            module = runpy.run_path(str(Path(__file__).resolve().parents[1] / "scripts/autonomic_mission.py"))
        self.ros = deps["rospy"]
        self.ros.get_param.side_effect = lambda name, *default: 0.4 if name == "~deck_z" else default[0]
        self.state = module["MissionState"]
        self.ground = module["ExtendedState"].LANDED_STATE_ON_GROUND
        self.mission = module["AutonomousMission"]()
        self.mission.state = self.state.LANDING
        self.controller = self.mission.controller
        self.t = 0.0
        self.height = self.mission.flight_z - self.mission.deck_z
        self.armed = True

    def measure(self, height):
        stamp = Mock()
        stamp.to_sec.return_value = self.t
        self.mission._on_range(SimpleNamespace(header=SimpleNamespace(stamp=stamp),
                               range=height - 0.04, min_range=0.03, max_range=4.0))

    def approach(self, loss_height, *, drift=0.0, edge=False):
        def tick():
            self.t += 0.1

        def marker(max_age):
            self.measure(self.height)
            if self.height <= loss_height:
                return None
            # Скачок скорости TF после устойчивого выравнивания над неподвижной меткой.
            if self.t > 1.0:
                self.mission.p120_vel = (0.26, 0.0)
            return self.t, 1.0, 0.5, self.mission.deck_z + 0.24

        def telemetry(frame):
            # Высота в aruco_map смещена на 24 см и меняется после касания.
            z = self.mission.deck_z + self.height + 0.24
            if not self.armed:
                # После схода с края карта ошибочно показывает высоту площадки.
                z = 0.46 if edge else 0.99
            x = 1.0 if self.height > loss_height else 1.0 + drift
            return SimpleNamespace(connected=True, armed=self.armed, mode="OFFBOARD", x=x, y=0.5, z=z)

        def move(x, y, z, speed):
            self.controller.land.assert_not_called()
            self.height = z - self.mission.deck_z

        def touchdown(*args, **kwargs):
            self.controller.land.assert_called_once_with()
            self.assertLessEqual(self.height, loss_height)
            if edge:
                tick()
                self.measure(self.height + self.mission.deck_z)
            tick()
            self.measure(0.14)
            self.armed = False
            return SimpleNamespace(landed_state=self.ground)

        self.ros.get_time.side_effect = lambda: self.t
        self.ros.Rate.return_value.sleep.side_effect = tick
        self.ros.is_shutdown.side_effect = lambda: self.t > 8.0
        self.ros.wait_for_message.side_effect = touchdown
        self.mission.get_platform_120 = marker
        self.controller.telemetry.side_effect = telemetry
        self.controller.fly_to.side_effect = move
        self.mission.handle_landing()
        self.controller.disarm.assert_not_called()

    def test_low_loss_finishes_landing_despite_map_drift(self):
        self.approach(0.65)
        self.controller.land.assert_called_once_with()
        self.assertEqual(self.mission.state, self.state.WAIT_ON_PLATFORM)
        self.assertEqual(self.mission.landing_coords, (1.0, 0.5))

    def test_high_loss_returns_to_search(self):
        self.approach(0.85)
        self.controller.land.assert_not_called()
        self.assertEqual(self.mission.state, self.state.SEARCH_PLATFORM)

    def test_low_loss_off_center_does_not_trigger_landing(self):
        self.approach(0.65, drift=0.3)
        self.controller.land.assert_not_called()
        self.assertEqual(self.mission.state, self.state.SEARCH_PLATFORM)

    def test_leaving_deck_before_touchdown_is_not_success(self):
        self.approach(0.65, edge=True)
        self.assertEqual(self.mission.state, self.state.REPORT)
        self.assertIsNone(self.mission.landing_coords)


if __name__ == "__main__":
    unittest.main()
