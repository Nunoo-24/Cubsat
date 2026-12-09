"""Contract and freshness checks for independently reported wheel speeds."""

import copy
import math
import unittest

from Ground_Station.ground_station.features.motors.telemetry_model import MotorTelemetryModel
from Ground_Station.ground_station.features.motors.rpm_plot_model import (
    MAX_RPM,
    WheelRpmPlotModel,
)
from Ground_Station.ground_station.features.motor_check.controller import MotorCheckController
from Ground_Station.ground_station.telemetry.motor_validation import (
    validate_motor_speeds, validate_motor_feedback_timeout_status,
)
from Ground_Station.ground_station.telemetry.sensor_validation import validate_motor_diagnostics
from Ground_Station.ground_station.ui.features.wheel_rpm_control import WheelRpmControlPanel


PAYLOAD = {
    "timestamp_us": 1_000_000, "source": "HARDWARE", "wheel_indices": [1, 2, 3],
    "sample_timestamp_us": [990_000, 990_000, None],
    "relative_rad_s": [2 * math.pi, -2 * math.pi, None],
    "valid": [True, True, False],
}


class CanvasRecorder:
    def __init__(self):
        self.lines = []
        self.ovals = []

    def create_line(self, *coords, **_kwargs):
        self.lines.append(coords)

    def create_oval(self, *coords, **_kwargs):
        self.ovals.append(coords)

    def create_text(self, *_args, **_kwargs):
        pass


class MotorSpeedTests(unittest.TestCase):
    def test_graph_scale_remains_fixed_at_the_user_selected_3000_rpm(self):
        self.assertEqual(MAX_RPM, 3000.0)
        x, y = WheelRpmControlPanel._xy(10.0, 1500.0, 10.0,
                                        0, 100, 0, 100, MAX_RPM)
        self.assertEqual(x, 100.0)
        self.assertEqual(y, 25.0)

    def test_graph_draws_one_target_as_a_hold_line_and_marks_sparse_samples(self):
        canvas = CanvasRecorder()
        WheelRpmControlPanel._target_series(
            canvas, [(9.5, 50.0)], 50.0, 10.0,
            40, 412, 8, 73, 100.0, "target")
        self.assertEqual(len(canvas.lines), 1)
        self.assertAlmostEqual(canvas.lines[0][1], canvas.lines[0][3])
        self.assertAlmostEqual(canvas.lines[0][2], 412.0)
        self.assertLess(canvas.lines[0][0], canvas.lines[0][2])

        canvas = CanvasRecorder()
        WheelRpmControlPanel._measured_series(
            canvas, [(9.0, 0.0), (9.2, 10.0), (10.0, 20.0)], 10.1,
            40, 412, 8, 73, 100.0, "measured")
        self.assertEqual(len(canvas.ovals), 3)
        self.assertEqual(len(canvas.lines), 1)  # gap > freshness bound is not bridged

    def test_rpm_plot_keeps_acknowledged_targets_separate_from_measured_feedback(self):
        model = WheelRpmPlotModel()
        self.assertTrue(model.acknowledge_target(1, 120.0, 10.0))
        payload = validate_motor_speeds(PAYLOAD)
        self.assertTrue(model.update_measured(payload, 10.1))
        self.assertEqual(model.target[0], 120.0)
        self.assertAlmostEqual(model.measured_history[0][-1][1], 60.0)
        self.assertAlmostEqual(model.measured_history[1][-1][1], -60.0)
        self.assertFalse(model.measured_history[2])
        self.assertTrue(model.measured_is_fresh(1, 10.59))
        self.assertFalse(model.measured_is_fresh(1, 10.61))

    def test_rpm_plot_rejects_bad_target_and_duplicate_sample_does_not_refresh(self):
        model = WheelRpmPlotModel()
        self.assertFalse(model.acknowledge_target(0, 20, 1.0))
        self.assertFalse(model.acknowledge_target(1, 3000.1, 1.0))
        payload = validate_motor_speeds(PAYLOAD)
        model.update_measured(payload, 1.0)
        duplicate = dict(payload, timestamp_us=payload["timestamp_us"] + 100_000)
        model.update_measured(duplicate, 1.2)
        self.assertEqual(len(model.measured_history[0]), 1)
        self.assertFalse(model.measured_is_fresh(1, 1.51))
        model.clear()
        self.assertIsNone(model.target[0])
        self.assertFalse(model.measured_history[0])

    def test_shared_rpm_command_schema_is_strict_and_keeps_wheel_index_integer(self):
        from Shared.python.tmtc_commands import CommandError, validate_command
        self.assertEqual(validate_command("SET_WHEEL_RPM", {"wheel_index": 2, "target_rpm": 150.0}),
                         {"wheel_index": 2, "target_rpm": 150.0})
        for data in ({"wheel_index": 1.0, "target_rpm": 10},
                     {"wheel_index": 4, "target_rpm": 10},
                     {"wheel_index": 1, "target_rpm": 3000.1},
                     {"wheel_index": 1, "target_rpm": 10, "extra": True}):
            with self.subTest(data=data), self.assertRaises(CommandError):
                validate_command("SET_WHEEL_RPM", data)

    def test_cube_feedback_timeout_command_is_bounded_and_integer(self):
        from Shared.python.tmtc_commands import CommandError, validate_command
        self.assertEqual(validate_command("SET_MOTOR_FEEDBACK_TIMEOUT", {"timeout_ms": 1250}),
                         {"timeout_ms": 1250})
        self.assertEqual(validate_command("GET_MOTOR_FEEDBACK_TIMEOUT", {}), {})
        for value in (99, 1501, 500.0, True):
            with self.subTest(value=value), self.assertRaises(CommandError):
                validate_command("SET_MOTOR_FEEDBACK_TIMEOUT", {"timeout_ms": value})

    def test_timeout_readback_updates_ground_station_freshness_models(self):
        status = {"timeout_ms": 1250, "minimum_ms": 250,
                  "maximum_ms": 1500, "applied": True}
        self.assertTrue(validate_motor_feedback_timeout_status(status))
        telemetry = MotorTelemetryModel()
        telemetry.set_connection(True, 1)
        telemetry.update_speeds(validate_motor_speeds(PAYLOAD), 1.0)
        telemetry.max_fresh_age_s = status["timeout_ms"] / 1000
        self.assertEqual(telemetry.rows(1.7)[0].availability, "LIVE")
        plots = WheelRpmPlotModel()
        plots.max_fresh_age_s = status["timeout_ms"] / 1000
        plots.update_measured(validate_motor_speeds(PAYLOAD), 1.0)
        self.assertTrue(plots.measured_is_fresh(1, 1.7))
        with self.assertRaises(ValueError):
            validate_motor_feedback_timeout_status(dict(status, timeout_ms=2000))

    def test_check_controller_requires_device_completion(self):
        sent = []
        controller = MotorCheckController(lambda kind, data: sent.append((kind, data)) or len(sent))
        controller.set_connection(True)
        self.assertTrue(controller.start(10))
        self.assertFalse(controller.start(10))
        controller.device_status("RUNNING", 10, "Sequential motor check running")
        self.assertTrue(controller.abort())
        self.assertIsNone(controller.last_completed_power_percent)
        controller.device_status("RUNNING", 10, "Waiting for fresh stop feedback")
        self.assertEqual(controller.state, "ABORTING")
        controller.device_status("ABORTED", 10, "idle feedback confirmed")
        self.assertIsNone(controller.last_completed_power_percent)
        self.assertTrue(controller.start(10))
        controller.device_status("COMPLETE", 10, "all three stopped")
        self.assertEqual(controller.last_completed_power_percent, 10)

    def test_signed_rpm_and_unavailable_wheel(self):
        model = MotorTelemetryModel()
        model.set_connection(True, 1)
        model.update_speeds(validate_motor_speeds(PAYLOAD), 10.0)
        rows = model.rows(10.0)
        self.assertEqual(tuple(row.axis for row in rows), ("X", "Y", "Z"))
        self.assertAlmostEqual(rows[0].rpm, 60)
        self.assertAlmostEqual(rows[1].rpm, -60)
        self.assertEqual(rows[2].availability, "NO DATA")
        self.assertIsNone(rows[2].rpm)
        simulated = copy.deepcopy(PAYLOAD)
        simulated["source"] = "SIMULATED"
        model.update_speeds(validate_motor_speeds(simulated), 10.1)
        self.assertEqual(model.rows(10.1)[0].availability, "SIMULATED")

    def test_controller_firmware_versions_flow_into_shared_motor_rows(self):
        model = MotorTelemetryModel()
        model.set_connection(True, 7)
        model.update_speeds(validate_motor_speeds({
            "timestamp_us": 1_000_000, "source": "HARDWARE", "wheel_indices": [1, 2, 3],
            "sample_timestamp_us": [1_000_000] * 3,
            "relative_rad_s": [0.0, 0.0, 0.0], "valid": [True, True, True],
        }), 10.0)
        diagnostic = {
            "timestamp_us": 1_000_000, "wheel_indices": [1, 2, 3],
            "sample_timestamp_us": [1_000_000] * 3, "controller_valid": [True] * 3,
            "mode": [0] * 3, "fault": [0] * 3, "valid_fields": [0] * 3,
            "output_torque_nm": [None] * 3, "measured_q_current_a": [None] * 3,
            "input_voltage_v": [None] * 3, "board_temperature_c": [None] * 3,
            "motor_temperature_c": [None] * 3,
            "firmware_version": [0x010200, 0x010304, None],
        }
        model.update_diagnostics(validate_motor_diagnostics(diagnostic), 10.0)
        rows = model.rows(10.0)
        self.assertEqual(tuple(row.firmware_version for row in rows), (0x010200, 0x010304, None))

    def test_repeated_timestamp_does_not_refresh_and_reconnect_clears(self):
        model = MotorTelemetryModel()
        model.set_connection(True, 1)
        model.update_speeds(validate_motor_speeds(PAYLOAD), 10.0)
        repeated = copy.deepcopy(PAYLOAD)
        repeated["timestamp_us"] += 100_000
        model.update_speeds(validate_motor_speeds(repeated), 10.1)
        conflicting = copy.deepcopy(repeated)
        conflicting["timestamp_us"] += 10_000
        conflicting["relative_rad_s"][0] = 0.0
        model.update_speeds(validate_motor_speeds(conflicting), 10.2)
        self.assertAlmostEqual(model.rows(10.2)[0].rpm, 60)
        self.assertEqual(model.rows(10.51)[0].availability, "STALE")
        # Sparse CAN replies should leave the last real measurement visible,
        # explicitly labeled stale, rather than looking like no reading ever
        # arrived. Its age does not get refreshed by duplicate timestamps.
        self.assertAlmostEqual(model.rows(10.51)[0].rpm, 60)
        self.assertGreater(model.rows(10.51)[0].age_s, 0.5)
        model.set_connection(True, 2)
        self.assertEqual(model.rows(10.52)[0].availability, "NO DATA")
        model.set_connection(False, 2)
        self.assertEqual(model.rows(10.53)[0].availability, "DISCONNECTED")

    def test_real_zero_and_separate_diagnostic_age(self):
        model = MotorTelemetryModel()
        model.set_connection(True, 1)
        sample = copy.deepcopy(PAYLOAD)
        sample["relative_rad_s"][0] = 0.0
        model.update_speeds(validate_motor_speeds(sample), 10.0)
        self.assertEqual(model.rows(10.0)[0].rpm, 0.0)
        diagnostics = {"timestamp_us": 1_000_000, "sample_timestamp_us": (1_000_000, None, None),
                       "controller_valid": (True, False, False),
                       "measured_q_current_a": (0.5, None, None),
                       "output_torque_nm": (None,) * 3,
                       "input_voltage_v": (None,) * 3,
                       "board_temperature_c": (None,) * 3,
                       "motor_temperature_c": (None,) * 3,
                       "mode": (9, 0, 0), "fault": (0, 0, 0)}
        model.update_diagnostics(diagnostics, 10.0)
        self.assertAlmostEqual(model.rows(10.4)[0].diagnostics_age_s, 0.4)
        newer = copy.deepcopy(sample)
        newer["timestamp_us"] += 100_000
        newer["sample_timestamp_us"][0] += 100_000
        model.update_speeds(validate_motor_speeds(newer), 10.4)
        self.assertIsNone(model.rows(10.6)[0].current_a)
        self.assertAlmostEqual(model.rows(10.6)[0].diagnostics_age_s, 0.6)

    def test_partial_speed_and_diagnostics_age_independently_per_controller(self):
        model = MotorTelemetryModel()
        model.set_connection(True, 1)
        partial = {"timestamp_us": 1_000_000, "source": "HARDWARE", "wheel_indices": [1, 2, 3],
                   "sample_timestamp_us": [990_000, None, None],
                   "relative_rad_s": [2 * math.pi, None, None],
                   "valid": [True, False, False]}
        model.update_speeds(validate_motor_speeds(partial), 10.0)
        rows = model.rows(10.0)
        self.assertAlmostEqual(rows[0].rpm, 60)
        self.assertEqual(rows[1].availability, "NO DATA")
        diag = {"timestamp_us": 1_000_000, "sample_timestamp_us": (1_000_000, None, None),
                "controller_valid": (True, False, False),
                "mode": (10, None, None), "fault": (0, None, None),
                "valid_fields": (2, 0, 0), "measured_q_current_a": (0.4, None, None),
                "output_torque_nm": (None,) * 3, "input_voltage_v": (None,) * 3,
                "board_temperature_c": (None,) * 3, "motor_temperature_c": (None,) * 3}
        model.update_diagnostics(diag, 10.0)
        self.assertEqual(model.rows(10.0)[0].current_a, 0.4)
        self.assertIsNone(model.rows(10.0)[1].mode)
        # A newer reply for slot 1 must not make its older slot-2 data look fresh.
        newer = dict(diag, timestamp_us=1_200_000, sample_timestamp_us=(1_200_000, None, None),
                     measured_q_current_a=(0.5, None, None))
        model.update_diagnostics(newer, 10.2)
        self.assertIsNone(model.rows(10.71)[0].current_a)

    def test_strict_schema_and_invalid_values(self):
        for key, value in (("source", "UNKNOWN"), ("wheel_indices", [True, 2, 3]),
                           ("sample_timestamp_us", [1_000_001, 990_000, None]),
                           ("relative_rad_s", [float("nan"), 0.0, None]),
                           ("valid", [1, True, False])):
            bad = copy.deepcopy(PAYLOAD)
            bad[key] = value
            with self.subTest(key=key), self.assertRaises(ValueError):
                validate_motor_speeds(bad)
        bad = copy.deepcopy(PAYLOAD)
        bad["relative_rad_s"][2] = 0.0
        with self.assertRaises(ValueError):
            validate_motor_speeds(bad)


if __name__ == "__main__":
    unittest.main()
