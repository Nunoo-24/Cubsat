"""Display-free tests for the Ground Station's device capability model."""
import unittest

from Ground_Station.ground_station.protocol import capabilities as K
from Shared.python.tmtc_commands import COMMANDS


def payload(**over):
    base = {"device": "CUBE", "icd": "0.5", "commands": ["STOP", "TURN_BY", "HOLD", "FUTURE_COMMAND"],
            "limits": {"spin_rate_deg_s": [-20, 20]}, "sensors": ["MAGNETOMETER"],
            "zero_reference": "MAGNETIC_NORTH", "camera": "POINT_ONLY", "link_loss_action": "HOLD"}
    base.update(over)
    return base


class DeviceCapabilityTests(unittest.TestCase):
    def test_unknown_only_supports_discovery_telemetry_and_stop(self):
        for name in COMMANDS:
            self.assertEqual(K.supports(K.UNKNOWN, name), name in K.ALWAYS_AVAILABLE, name)
        self.assertEqual(K.UNKNOWN.device, "UNKNOWN")
        self.assertEqual(K.limit(K.UNKNOWN, "spin_rate_deg_s", (-90.0, 90.0)), (-90.0, 90.0))

    def test_from_payload_filters_unknown_names_and_reads_limits(self):
        caps = K.from_payload(payload())
        self.assertEqual(caps.device, "CUBE")
        self.assertEqual(caps.commands, frozenset({"STOP", "TURN_BY", "HOLD"}))      # FUTURE_COMMAND ignored
        self.assertTrue(K.supports(caps, "STOP"))
        self.assertFalse(K.supports(caps, "SPIN"))
        self.assertEqual(caps.sensors, ("MAGNETOMETER",))

    def test_limit_prefers_the_device_value(self):
        caps = K.from_payload(payload())
        self.assertEqual(K.limit(caps, "spin_rate_deg_s", (-90.0, 90.0)), (-20.0, 20.0))
        self.assertEqual(K.limit(caps, "turn_rate_deg_s", (1.0, 90.0)), (1.0, 90.0))

    def test_direct_rpm_cube_without_axis_metadata_defaults_to_x_only(self):
        caps = K.from_payload(payload(
            commands=["GET_CAPABILITIES", "SET_WHEEL_RPM", "STOP_WHEELS"],
            limits={"wheel_rpm": [-3000, 3000]}))
        self.assertEqual(caps.wheel_indices, (1,))

    def test_explicit_direct_rpm_axis_metadata_is_preserved(self):
        caps = K.from_payload(payload(
            commands=["GET_CAPABILITIES", "SET_WHEEL_RPM", "STOP_WHEELS"],
            limits={"wheel_rpm": [-3000, 3000]}, wheel_indices=[1, 3]))
        self.assertEqual(caps.wheel_indices, (1, 3))

    def test_garbage_payloads_raise_value_error(self):
        for bad in ({}, [], None, "x", payload(device="ROVER"), payload(commands="STOP"), {**payload(), "extra": 1},
                    payload(limits={"a": [3, 1]}), payload(wheel_indices=[1, 1]),
                    payload(wheel_indices=[0]), payload(wheel_indices=["X"])):
            with self.subTest(bad=str(bad)[:50]), self.assertRaises(ValueError):
                K.from_payload(bad)

    def test_zero_note(self):
        self.assertIn("magnetometer", K.zero_note(K.from_payload(payload())))
        self.assertEqual(K.zero_note(K.from_payload(payload(zero_reference="POWER_ON"))), "")
        self.assertEqual(K.zero_note(K.UNKNOWN), "")


if __name__ == "__main__":
    unittest.main()
