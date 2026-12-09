import unittest

from Ground_Station.ground_station.features.pid.presets import validate_pid_preset_status, validate_pid_presets


def row(name="SAFE", generation=1, values=None):
    return {"name": name, "generation": generation,
            "values": values or [.08, 0.0, .06, .01, 30.0, 40.0]}


class DevicePidPresetValidationTests(unittest.TestCase):
    def test_valid_compact_catalog_preserves_order_and_values(self):
        parsed = validate_pid_presets({"status": "OK", "presets": [row()], "corrupt_records": 0})
        self.assertEqual(parsed["presets"][0]["name"], "SAFE")
        self.assertEqual(parsed["presets"][0]["configuration"], {
            "kp_nm_rad": .08, "ki_nm_per_rad_s": 0.0, "kd_nm_s_rad": .06,
            "max_torque_nm": .01, "max_reference_rate_deg_s": 30.0,
            "max_wheel_rad_s": 40.0})

    def test_catalog_is_limited_to_five_and_names_are_unique(self):
        with self.assertRaises(ValueError):
            validate_pid_presets({"status": "OK", "presets": [row(str(i)) for i in range(6)],
                                  "corrupt_records": 0})
        with self.assertRaises(ValueError):
            validate_pid_presets({"status": "OK", "presets": [row(), row()], "corrupt_records": 0})

    def test_rejects_bad_value_arity_range_and_nonfinite_values(self):
        for values in ([.08], [0, 0, .06, .01, 30, 40], [.08, 0, .06, .01, 30, float("nan")]):
            with self.subTest(values=values), self.assertRaises(ValueError):
                validate_pid_presets({"status": "OK", "presets": [row(values=values)], "corrupt_records": 0})

    def test_activate_success_requires_a_valid_configuration(self):
        configuration = {"name": "SAFE", "generation": 2, "kp_nm_rad": .08,
                         "ki_nm_per_rad_s": 0.0, "kd_nm_s_rad": .06,
                         "max_torque_nm": .01, "max_reference_rate_deg_s": 30.0,
                         "max_wheel_rad_s": 40.0}
        self.assertEqual(validate_pid_preset_status({"operation": "ACTIVATE", "status": "OK",
                                                     "name": "SAFE", "configuration": configuration})["status"], "OK")
        with self.assertRaises(ValueError):
            validate_pid_preset_status({"operation": "ACTIVATE", "status": "OK", "name": "SAFE"})

    def test_failure_status_can_omit_configuration(self):
        self.assertEqual(validate_pid_preset_status({"operation": "DELETE", "status": "ACTIVE_PRESET",
                                                     "name": "SAFE"})["status"], "ACTIVE_PRESET")

    def test_status_rejects_invalid_name_and_unexpected_configuration(self):
        for name in ("", " padded", "bad/name", "café", "x\nstatus"):
            with self.subTest(name=name), self.assertRaises(ValueError):
                validate_pid_preset_status({"operation": "SAVE", "status": "INVALID_NAME", "name": name})
        configuration = {"name": "SAFE", "generation": 2, "kp_nm_rad": .08,
                         "ki_nm_per_rad_s": 0.0, "kd_nm_s_rad": .06,
                         "max_torque_nm": .01, "max_reference_rate_deg_s": 30.0,
                         "max_wheel_rad_s": 40.0}
        with self.assertRaises(ValueError):
            validate_pid_preset_status({"operation": "DELETE", "status": "OK", "name": "SAFE",
                                        "configuration": configuration})


if __name__ == "__main__":
    unittest.main()
