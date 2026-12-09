"""ICD 0.5 vocabulary: payload validation, ranges and downlink validators."""
import unittest

from Shared.python.tmtc_commands import (
    COMMANDS, GAIN_FIELDS, CommandError, validate_camera_data, validate_capabilities,
    validate_command, validate_command_rejected, validate_control_status, validate_motor_check_status,
    validate_sensor_calibration_status, validate_estimator_sources_status,
)
from Shared.python.tmtc_protocol import create_message, encode_message


def status(**over):
    base = {"mode": "HOLD", "detail": "Commanded - holding", "search_pattern": "NONE",
            "point_visible": False,
            "gains": {k: 1.0 for k in GAIN_FIELDS}, "error_rad": 0.0,
            "requested_motor_torque_nm": [0.0, 0.0, 0.0], "wheel_limited": False}
    base.update(over)
    return base


class CommandVocabularyTests(unittest.TestCase):
    def test_every_example_is_valid(self):
        for msg_id, spec in COMMANDS.items():
            with self.subTest(msg_id=msg_id):
                validate_command(msg_id, spec.example)

    def test_sensor_calibration_payload_requires_integer_version_and_exact_schema(self):
        payload = dict(COMMANDS["APPLY_SENSOR_CALIBRATION"].example)
        self.assertEqual(validate_command("APPLY_SENSOR_CALIBRATION", payload), payload)
        payload["schema_version"] = 1.0
        with self.assertRaises(CommandError):
            validate_command("APPLY_SENSOR_CALIBRATION", payload)

    def test_stabilization_commands_require_complete_start_target_and_bare_stop(self):
        start = {"intent": "START", "face": "+X", "origin_axis": "+OX", "pid_preset": "SAFE"}
        self.assertEqual(validate_command("STABILIZATION_COMMAND", start), start)
        self.assertEqual(validate_command("STABILIZATION_COMMAND", {"intent": "STOP"}),
                         {"intent": "STOP"})
        for payload in ({"intent": "START"}, {"intent": "START", "face": "+X",
                         "origin_axis": "+OX"}, {"intent": "START", "face": "+X",
                         "origin_axis": "+OX", "pid_preset": "SAFE", "extra": 1},
                        {"intent": "STOP", "face": "+X"},
                        {"intent": "START", "face": "+X", "origin_axis": "+OQ",
                         "pid_preset": "SAFE"}):
            with self.subTest(payload=payload), self.assertRaises(ValueError):
                validate_command("STABILIZATION_COMMAND", payload)

    def test_estimator_source_ablation_command_and_applied_status_are_strict(self):
        enabled = {"gyro_enabled": True, "magnetometer_enabled": True, "camera_enabled": True}
        self.assertEqual(validate_command("SET_ESTIMATOR_SOURCES", enabled), enabled)
        for bad in ({**enabled, "gyro_enabled": 1}, {"gyro_enabled": True},
                    {**enabled, "unexpected": False}):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                validate_command("SET_ESTIMATOR_SOURCES", bad)
        status_payload = {**enabled,
                          "gyro_configurable": False,
                          "magnetometer_configurable": True,
                          "camera_configurable": False,
                          "applied": True, "detail": "Sources applied"}
        self.assertTrue(validate_estimator_sources_status(status_payload))
        for bad in ({**status_payload, "camera_enabled": 1},
                    {**status_payload, "camera_configurable": 1},
                    {**status_payload, "extra": True}, {**status_payload, "detail": 9}):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                validate_estimator_sources_status(bad)
        incomplete = dict(status_payload)
        del incomplete["camera_configurable"]
        with self.assertRaises(ValueError):
            validate_estimator_sources_status(incomplete)

    def test_stabilization_status_cannot_claim_completion_for_a_queued_request(self):
        from Shared.python.tmtc_commands import validate_stabilization_status
        idle = {"state": "IDLE", "accepted": False, "stabilized": False,
                "intent": "", "face": "", "origin_axis": "", "pid_preset": "",
                "detail": "No stabilization request"}
        self.assertTrue(validate_stabilization_status(idle))
        rejected = {"state": "REJECTED", "accepted": False, "stabilized": False,
                    "intent": "START", "face": "+X", "origin_axis": "+OX",
                    "pid_preset": "SAFE", "detail": "Calibration required"}
        self.assertTrue(validate_stabilization_status(rejected))
        queued = {"state": "QUEUED", "accepted": True, "stabilized": False,
                  "intent": "START", "face": "+X", "origin_axis": "+OX",
                  "pid_preset": "SAFE", "detail": "Queued for control task"}
        self.assertTrue(validate_stabilization_status(queued))
        for bad in ({**queued, "stabilized": True}, {**queued, "state": "STABILIZED"},
                    {**queued, "accepted": 1}, {**queued, "accepted": False},
                    {**rejected, "accepted": True}, {**queued, "extra": False}):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                validate_stabilization_status(bad)
        payload = dict(COMMANDS["APPLY_SENSOR_CALIBRATION"].example)
        payload["unrecognized"] = 1
        with self.assertRaises(CommandError):
            validate_command("APPLY_SENSOR_CALIBRATION", payload)


class CalibrationTransferStatusTests(unittest.TestCase):
    def test_only_queued_non_authorizing_v1_status_is_accepted(self):
        payload = {"status": "QUEUED_FOR_OWNER_TASK", "control_authorized": False,
                   "schema_version": 1}
        self.assertTrue(validate_sensor_calibration_status(payload))
        payload["control_authorized"] = True
        with self.assertRaises(ValueError):
            validate_sensor_calibration_status(payload)

    def test_defaults_are_filled_and_partial_gains_allowed(self):
        self.assertEqual(validate_command("SEARCH_START", {"pattern": "YAW_CIRCLE"}),
                         {"pattern": "YAW_CIRCLE", "rate_deg_s": 20.0, "elevation_deg": 0.0})
        self.assertEqual(validate_command("SET_CONTROL_GAINS", {"kp_nm_rad": 0.1}), {"kp_nm_rad": 0.1})

    def test_rejections(self):
        bad = [("SET_CONTROL_GAINS", {}), ("SET_CONTROL_GAINS", {"kp_nm_rad": 0}),
               ("SET_CONTROL_GAINS", {"ki_nm_per_rad_s": -0.1}), ("SET_CONTROL_GAINS", {"kp_nm_rad": True}),
               ("SET_CONTROL_GAINS", {"kp_nm_rad": float("nan")}), ("SET_CONTROL_GAINS", {"nope": 1}),
               ("POINT_AT", {"azimuth_deg": 0}), ("POINT_AT", {"azimuth_deg": 181, "elevation_deg": 0}),
               ("POINT_AT", {"azimuth_deg": 0, "elevation_deg": 91}),
               ("SEARCH_START", {}), ("SEARCH_START", {"pattern": "SPIRAL"}),
               ("SEARCH_START", {"pattern": "COMBINED", "rate_deg_s": 500}),
               ("SET_CONTROL_TELEMETRY", {"enabled": 1}), ("HOLD", {"x": 1}), ("NOPE", {}), ("HOLD", [])]
        for msg_id, data in bad:
            with self.subTest(msg_id=msg_id, data=data), self.assertRaises(ValueError):
                validate_command(msg_id, data)

    def test_zero_integral_gain_is_allowed_but_not_zero_proportional(self):
        validate_command("SET_CONTROL_GAINS", {"ki_nm_per_rad_s": 0.0})
        with self.assertRaises(ValueError):
            validate_command("SET_CONTROL_GAINS", {"kd_nm_s_rad": 0.0})


class DownlinkValidatorTests(unittest.TestCase):
    def test_control_status(self):
        self.assertTrue(validate_control_status(status()))
        for over in ({"mode": "FLY"}, {"detail": ""}, {"search_pattern": "X"}, {"point_visible": 1}, {"point_placed": False},
                     {"error_rad": -1.0}, {"requested_motor_torque_nm": [0.0, 0.0]},
                     {"gains": {"kp_nm_rad": 1.0}}):
            with self.subTest(over=over), self.assertRaises(ValueError):
                validate_control_status(status(**over))

    def test_camera_data(self):
        good = {"width": 160, "height": 120, "hfov_deg": 100.0, "point": None}
        self.assertTrue(validate_camera_data(good))
        self.assertTrue(validate_camera_data({**good, "point": {"x_px": 10.5, "y_px": 119.0}}))
        for bad in ({**good, "point": {"x_px": 160.0, "y_px": 1.0}}, {**good, "point": {"x_px": 1.0}},
                    {**good, "width": 1}, {**good, "extra": 1}):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                validate_camera_data(bad)

    def test_motor_check_command_is_bounded_and_status_is_explicit(self):
        self.assertEqual(validate_command("MOTOR_CHECK_START", {"power_percent": 10}),
                         {"power_percent": 10.0})
        self.assertEqual(validate_command("MOTOR_CHECK_START", {"power_percent": 50}),
                         {"power_percent": 50.0})
        with self.assertRaises(ValueError):
            validate_command("MOTOR_CHECK_START", {"power_percent": 50.1})
        self.assertEqual(validate_command("MOTOR_CHECK_ABORT", {}), {})
        self.assertTrue(validate_motor_check_status({"state": "RUNNING", "motor_number": 2,
                                                     "power_percent": 10.0, "detail": "motor 2"}))
        self.assertTrue(validate_motor_check_status({"state": "RUNNING", "motor_number": 2,
                                                     "power_percent": 50.0, "detail": "motor 2"}))
        for bad in ({"state": "RUNNING", "motor_number": 0, "power_percent": 10.0, "detail": "bad"},
                    {"state": "COMPLETE", "motor_number": 3, "power_percent": 10.0, "detail": "bad"},
                    {"state": "FAULT", "motor_number": 0, "power_percent": 50.1, "detail": "bad"}):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                validate_motor_check_status(bad)

    def test_pid_preset_commands_are_exact_and_bounded(self):
        payload = {"name": "Low power", "kp_rpm_per_rad": .08,
                   "ki_rpm_per_rad_s": 0.0, "kd_rpm_s_per_rad": .06}
        self.assertEqual(validate_command("GET_PID_PRESETS", {}), {})
        self.assertEqual(validate_command("SAVE_PID_PRESET", payload), payload)
        self.assertEqual(validate_command("ACTIVATE_PID_PRESET", {"name": "Low power"}),
                         {"name": "Low power"})
        self.assertEqual(validate_command("DELETE_PID_PRESET", {"name": "Low power"}),
                         {"name": "Low power"})
        bad = [({}, "BAD_PAYLOAD"), ({**payload, "extra": 1}, "BAD_PAYLOAD"),
               ({**payload, "name": ""}, "BAD_PAYLOAD"),
               ({**payload, "name": " leading"}, "BAD_PAYLOAD"),
               ({**payload, "name": "bad/name"}, "BAD_PAYLOAD"),
               ({**payload, "name": "x" * 25}, "BAD_PAYLOAD"),
               ({**payload, "kp_rpm_per_rad": True}, "BAD_PAYLOAD"),
               ({**payload, "kp_rpm_per_rad": -0.001}, "OUT_OF_RANGE"),
               ({**payload, "kd_rpm_s_per_rad": 6001}, "OUT_OF_RANGE")]
        for data, reason in bad:
            with self.subTest(data=data), self.assertRaises(CommandError) as ctx:
                validate_command("SAVE_PID_PRESET", data)
            self.assertEqual(ctx.exception.reason, reason)
        for msg_id in ("ACTIVATE_PID_PRESET", "DELETE_PID_PRESET"):
            for data in ({}, {"name": "x", "extra": 1}, {"name": "bad/name"}):
                with self.subTest(msg_id=msg_id, data=data), self.assertRaises(CommandError):
                    validate_command(msg_id, data)


def capabilities(**over):
    base = {"device": "SIMULATOR", "icd": "0.5",
            "commands": ["STOP", "TURN_BY", "SPIN", "RETURN_TO_ZERO", "POINT_AT", "SEARCH_START", "SEARCH_STOP",
                         "HOLD", "SET_CONTROL_GAINS", "SET_CONTROL_TELEMETRY", "GET_CAPABILITIES"],
            "limits": {"delta_deg": [-180, 180], "spin_rate_deg_s": [-72, 72], "turn_rate_deg_s": [1, 90]},
            "sensors": ["MAGNETOMETER"], "zero_reference": "MAGNETIC_NORTH", "camera": "POINT_ONLY",
            "link_loss_action": "HOLD"}
    base.update(over)
    return base


class RemovedCommandTests(unittest.TestCase):
    def test_removed_commands_are_unknown_ids(self):
        for name in ("PLACE_POINT", "CLEAR_POINT", "RESET_SIMULATION"):
            with self.subTest(name=name), self.assertRaises(CommandError) as ctx:
                validate_command(name, {})
            self.assertEqual(ctx.exception.reason, "UNKNOWN_COMMAND")
            self.assertNotIn(name, COMMANDS)

    def test_camera_data_rejects_the_removed_point_placed_field(self):
        good = {"width": 160, "height": 120, "hfov_deg": 100.0, "point": None}
        with self.assertRaises(ValueError):
            validate_camera_data({**good, "point_placed": False})


class MotionCommandTests(unittest.TestCase):
    def test_new_commands_exist(self):
        for name in ("STOP", "TURN_BY", "SPIN", "RETURN_TO_ZERO", "GET_CAPABILITIES"):
            self.assertIn(name, COMMANDS)

    def test_turn_by_and_spin_ranges(self):
        for delta in (180, -180, .5):
            validate_command("TURN_BY", {"axis": "YAW", "delta_deg": delta})
        validate_command("SPIN", {"axis": "ROLL", "rate_deg_s": -90})
        self.assertEqual(validate_command("TURN_BY", {"axis": "PITCH", "delta_deg": 10})["rate_deg_s"], 20.0)
        bad = [("TURN_BY", {"axis": "YAW", "delta_deg": 0}), ("TURN_BY", {"axis": "YAW", "delta_deg": 181}),
               ("TURN_BY", {"axis": "X", "delta_deg": 5}), ("TURN_BY", {"axis": "YAW", "delta_deg": 5, "rate_deg_s": .5}),
               ("SPIN", {"axis": "YAW", "rate_deg_s": 0}), ("SPIN", {"axis": "YAW", "rate_deg_s": .5}),
               ("SPIN", {"axis": "YAW", "rate_deg_s": 91}), ("SPIN", {"axis": "YAW"}), ("STOP", {"x": 1})]
        for msg_id, data in bad:
            with self.subTest(msg_id=msg_id, data=data), self.assertRaises(CommandError):
                validate_command(msg_id, data)

    def test_reason_codes(self):
        cases = (("NOPE", {}, "UNKNOWN_COMMAND"), ("HOLD", {"x": 1}, "BAD_PAYLOAD"), ("HOLD", [], "BAD_PAYLOAD"),
                 ("SET_CONTROL_GAINS", {"kp_nm_rad": True}, "BAD_PAYLOAD"),
                 ("SET_CONTROL_GAINS", {"kp_nm_rad": float("nan")}, "BAD_PAYLOAD"),
                 ("TURN_BY", {"axis": "YAW", "delta_deg": 0}, "OUT_OF_RANGE"),
                 ("POINT_AT", {"azimuth_deg": 0, "elevation_deg": 91}, "OUT_OF_RANGE"),
                 ("POINT_AT", {"azimuth_deg": 0}, "BAD_PAYLOAD"))
        for msg_id, data, reason in cases:
            with self.subTest(msg_id=msg_id, data=data), self.assertRaises(CommandError) as ctx:
                validate_command(msg_id, data)
            self.assertEqual(ctx.exception.reason, reason)

    def test_new_control_modes_are_valid_in_status(self):
        for mode in ("TURN", "SPIN", "RETURN", "STOPPED"):
            self.assertTrue(validate_control_status(status(mode=mode)))


class DeviceMessageValidatorTests(unittest.TestCase):
    def test_capabilities_validator(self):
        self.assertTrue(validate_capabilities(capabilities()))
        self.assertTrue(validate_capabilities(capabilities(camera="JPEG_CHUNKS")))
        self.assertTrue(validate_capabilities(capabilities(commands=["STOP", "FUTURE_COMMAND"])))   # newer device
        self.assertTrue(validate_capabilities(capabilities(
            device="CUBE", commands=["SET_WHEEL_RPM", "STOP_WHEELS"], wheel_indices=[1, 2, 3])))
        self.assertLessEqual(len(encode_message(create_message(1, "CAPABILITIES", capabilities(), t_ms=0))), 1025)
        bad = [{**capabilities(), "extra": 1}, capabilities(device="ROVER"), capabilities(limits={"a": [5, 1]}),
               capabilities(commands="STOP"), capabilities(commands=["STOP"]*41), capabilities(zero_reference="EAST"),
               capabilities(camera="VIDEO"), capabilities(link_loss_action="DANCE"), capabilities(sensors="x"),
               capabilities(limits={"a": [1]}), capabilities(wheel_indices=[1, 1]),
               capabilities(wheel_indices=[0]), capabilities(wheel_indices=[1]), {}, []]
        for data in bad:
            with self.subTest(data=str(data)[:60]), self.assertRaises(ValueError):
                validate_capabilities(data)

    def test_command_rejected_validator(self):
        good = {"ref_seq": 17, "reason": "OUT_OF_RANGE", "detail": "delta_deg must be in [-180, 180]"}
        self.assertTrue(validate_command_rejected(good))
        for over in ({"reason": "NOPE"}, {"detail": ""}, {"detail": "x"*81}, {"ref_seq": -1}, {"ref_seq": True},
                     {"extra": 1}):
            with self.subTest(over=over), self.assertRaises(ValueError):
                validate_command_rejected({**good, **over})
        with self.assertRaises(ValueError):
            validate_command_rejected({"ref_seq": 1, "reason": "OUT_OF_RANGE"})


if __name__ == "__main__":
    unittest.main()
