"""The Ground Station selects and requests; Cube firmware owns target math."""
from types import SimpleNamespace
import unittest

from Ground_Station.ground_station.features.stabilization.ground_station_controller import (
    StabilizationControllerMixin,
)


class Value:
    def __init__(self, value=""):
        self.value = value

    def get(self):
        return self.value

    def set(self, value):
        self.value = value


class FakeStation(StabilizationControllerMixin):
    def __init__(self):
        self.connected = True
        self.caps = SimpleNamespace(commands=frozenset({
            "STABILIZATION_COMMAND", "GET_STABILIZATION_STATUS",
        }))
        self.face_calibration = SimpleNamespace(phase="done")
        self.stabilization_face_var = Value("+X")
        self.stabilization_axis_var = Value("+OX")
        self.stabilization_preview_var = Value()
        self.device_pid_active = "SAFE"
        self.device_pid_selection = Value("SAFE")
        self.device_pid_presets = [{"name": "SAFE"}]
        self.stabilization_device_status = None
        self.battery_motion_locked = False
        self.sent = []

    def _estimator_sources_error(self):
        return None

    def command(self, name, payload, **_kwargs):
        self.sent.append((name, payload))
        return 1


class GroundStationStabilizationOwnerTests(unittest.TestCase):
    def test_start_does_not_require_ground_station_attitude_sample(self):
        station = FakeStation()
        station._start_stabilization_target()
        self.assertEqual(station.sent, [("STABILIZATION_COMMAND", {
            "intent": "START", "face": "+X", "origin_axis": "+OX",
            "pid_preset": "SAFE",
        })])

    def test_preview_shows_selection_without_computing_attitude_error(self):
        station = FakeStation()
        station._refresh_stabilization_preview()
        preview = station.stabilization_preview_var.get().lower()
        self.assertIn("selected target +x to +ox", preview)
        self.assertIn("cube calculates target", preview)
        self.assertNotIn("error", preview)


if __name__ == "__main__":
    unittest.main()
