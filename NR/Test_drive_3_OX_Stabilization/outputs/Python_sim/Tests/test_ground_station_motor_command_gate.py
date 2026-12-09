import unittest
from types import SimpleNamespace

from Ground_Station.ground_station.ui.main_window import GroundStation


class GroundStationMotorCommandGateTests(unittest.TestCase):
    def setUp(self):
        self.station = SimpleNamespace(
            caps=SimpleNamespace(
                limits={"wheel_rpm": (-3000.0, 3000.0)},
                device="CUBE",
                commands={"SET_WHEEL_RPM", "STOP_WHEELS"},
            ),
            read_only=False,
            connected=True,
            _is_legacy_diagnostics=lambda: False,
        )

    def check(self, msg_id, data, timed=False, manual=False):
        return GroundStation._check_device_limits(
            self.station, msg_id, data, timed_motor_run=timed,
            manual_motor_control=manual)

    def test_nonzero_rpm_requires_manual_or_timed_control_path(self):
        with self.assertRaisesRegex(ValueError, "Control-tab manual or timed"):
            self.check("SET_WHEEL_RPM", {"target_rpm": 300.0})
        self.check("SET_WHEEL_RPM", {"target_rpm": 300.0}, timed=True)
        self.check("SET_WHEEL_RPM", {"target_rpm": 300.0}, manual=True)

    def test_zero_target_stop_remains_available_without_timed_token(self):
        self.check("SET_WHEEL_RPM", {"target_rpm": 0.0})


if __name__ == "__main__":
    unittest.main()
