import unittest

from Ground_Station.ground_station.telemetry.sensor_validation import (
    nearest_magnetometer_field, sensor_read_summary, validate_imu_data, validate_link_status, validate_mag_data,
    validate_motor_diagnostics, validate_motor_poll_timing, validate_sensor_status,
)


class SensorTelemetryTests(unittest.TestCase):
    def test_sensor_status_reports_mcp_ram_scratch_readback(self):
        status = {
            "imu": {"init": 1, "last_read": 1, "samples": 8, "not_ready": 0,
                    "bus_errors": 0, "invalid": 0},
            "magnetometer": {"init": 1, "last_read": 1, "samples": 8, "not_ready": 0,
                             "bus_errors": 0, "invalid": 0},
            "battery": {"init": 1, "last_read": 1, "samples": 8, "not_ready": 0,
                        "bus_errors": 0, "invalid": 0},
            "imu_init_stage": 8,
            "observation_timing": {
                "period_us": 1000, "starts": 82000, "skipped": 100000,
                "max_lateness_us": 21000, "max_duration_us": 20000,
                "overruns": 55000, "clock_fault": False,
                "imu_read": {"calls": 82000, "total_us": 39000000, "max_us": 17909},
                "magnetometer_read": {"calls": 82000, "total_us": 33000000, "max_us": 5321},
            },
            "mpu_probe_68": {"i2c_status": 1, "who_am_i": 255},
            "mpu_probe_69": {"i2c_status": 0, "who_am_i": 112},
            "mcp_spi": {"status": 1, "devid": 0, "oscillator": 0, "controller": 0,
                        "mode": 3, "ram_test_status": 1, "ram_test_readback": 0xA55A3CC3,
                        "ram_restore_readback": 0x1234ABCD},
        }
        result = validate_sensor_status(status)
        self.assertEqual(result["mcp_spi"]["ram_test_status"], "pass")
        self.assertEqual(result["mcp_spi"]["ram_test_readback"], 0xA55A3CC3)
        self.assertEqual(result["mcp_spi"]["ram_restore_readback"], 0x1234ABCD)
        self.assertEqual(result["mcp_spi"]["mode"], 3)
        self.assertEqual(result["observation_timing"]["period_us"], 1000)
        self.assertEqual(result["observation_timing"]["imu_read"]["max_us"], 17909)
        for test_status in range(9):
            status["mcp_spi"]["ram_test_status"] = test_status
            self.assertEqual(validate_sensor_status(status)["mcp_spi"]["ram_test_status"],
                             {0: "not run", 1: "pass", 2: "initial read failed",
                              3: "test write failed", 4: "test read failed",
                              5: "test readback mismatch", 6: "restore write failed",
                              7: "restore read failed", 8: "restore readback mismatch"}[test_status])
        status["mcp_spi"]["ram_test_status"] = True
        with self.assertRaises(ValueError):
            validate_sensor_status(status)
        status["mcp_spi"]["ram_test_status"] = 1
        status["mcp_spi"]["ram_restore_readback"] = -1
        with self.assertRaises(ValueError):
            validate_sensor_status(status)
        status["mcp_spi"]["ram_restore_readback"] = 0x1234ABCD
        status["observation_timing"]["imu_read"]["max_us"] = 50_000_000
        with self.assertRaises(ValueError):
            validate_sensor_status(status)
        del status["observation_timing"]
        self.assertNotIn("observation_timing", validate_sensor_status(status))

    def test_wifi_link_status_is_credential_free_and_typed(self):
        self.assertEqual(validate_link_status({"state": 0, "rssi_dbm": None, "ipv4": None,
                                                "disconnect_reason": None, "startup_error": 8,
                                                "startup_attempted": True}),
                         {"state": "unavailable", "rssi_dbm": None, "ipv4": None,
                          "disconnect_reason": None, "startup_error": 8,
                          "startup_attempted": True})
        self.assertEqual(validate_link_status({"state": 2, "rssi_dbm": -48, "ipv4": None,
                                                "disconnect_reason": 201, "startup_error": None,
                                                "startup_attempted": True}),
                         {"state": "associated; no IPv4", "rssi_dbm": -48, "ipv4": None,
                          "disconnect_reason": 201, "startup_error": None,
                          "startup_attempted": True})
        self.assertEqual(validate_link_status({"state": 3, "rssi_dbm": -57, "ipv4": "192.168.1.12",
                                                "disconnect_reason": None, "startup_error": None,
                                                "startup_attempted": True}),
                         {"state": "connected", "rssi_dbm": -57, "ipv4": "192.168.1.12",
                          "disconnect_reason": None, "startup_error": None,
                          "startup_attempted": True})
        for bad in (
            {"state": 4, "rssi_dbm": None, "ipv4": None, "disconnect_reason": None, "startup_error": None, "startup_attempted": True},
            {"state": 1, "rssi_dbm": -60, "ipv4": None, "disconnect_reason": 201, "startup_error": None, "startup_attempted": True},
            {"state": 3, "rssi_dbm": -50, "ipv4": None, "disconnect_reason": None, "startup_error": None, "startup_attempted": True},
            {"state": 2, "rssi_dbm": None, "ipv4": "192.168.1.12", "disconnect_reason": None, "startup_error": None, "startup_attempted": True},
            {"state": 3, "rssi_dbm": 1, "ipv4": "192.168.1.12", "disconnect_reason": None, "startup_error": None, "startup_attempted": True},
            {"state": 3, "rssi_dbm": -50, "ipv4": "999.1.1.1", "disconnect_reason": None, "startup_error": None, "startup_attempted": True},
            {"state": 3, "rssi_dbm": -50, "ipv4": "192.168.1.12", "disconnect_reason": None,
             "startup_error": None,
             "startup_attempted": True,
             "ssid": "private"},
            {"state": 1, "rssi_dbm": None, "ipv4": None, "disconnect_reason": 0, "startup_error": None, "startup_attempted": True},
            {"state": 0, "rssi_dbm": None, "ipv4": None, "disconnect_reason": None, "startup_error": 16, "startup_attempted": True},
            {"state": 0, "rssi_dbm": None, "ipv4": None, "disconnect_reason": None, "startup_error": None, "startup_attempted": 1},
        ):
            with self.subTest(data=bad), self.assertRaises(ValueError):
                validate_link_status(bad)

    def test_not_ready_poll_does_not_hide_an_active_stream(self):
        self.assertEqual(sensor_read_summary({"last_read": "waiting for fresh sample", "samples": 124_637}),
                         "No new sample on latest poll; stream active (124,637 samples)")
        self.assertEqual(sensor_read_summary({"last_read": "waiting for fresh sample", "samples": 0}),
                         "Waiting for first sample")
        self.assertEqual(sensor_read_summary({"last_read": "sample received", "samples": 1}),
                         "sample received")

    def test_valid_sensor_samples_keep_acquisition_timestamp_and_units(self):
        imu = {"timestamp_us": 1234, "gyro_rad_s": [0.1, -0.2, 0.3],
               "specific_force_m_s2": [1, 2, 9.8]}
        mag = {"timestamp_us": 1230, "field_T": [2.5e-5, 0, -4.0e-5]}
        self.assertEqual(validate_imu_data(imu)["gyro_rad_s"], (0.1, -0.2, 0.3))
        self.assertEqual(validate_imu_data(imu)["timestamp_us"], 1234)
        self.assertEqual(validate_mag_data(mag)["field_T"], (2.5e-5, 0.0, -4.0e-5))

    def test_rejects_missing_extra_bad_or_nonfinite_values(self):
        valid = {"timestamp_us": 1, "gyro_rad_s": [0, 0, 0],
                 "specific_force_m_s2": [0, 0, 9.8]}
        for bad in (None, {}, {**valid, "extra": 1}, {**valid, "timestamp_us": True},
                    {**valid, "gyro_rad_s": [0, 0]},
                    {**valid, "specific_force_m_s2": [0, 0, float("nan")]},
                    {**valid, "gyro_rad_s": [False, 0, 0]}):
            with self.subTest(data=bad), self.assertRaises(ValueError):
                validate_imu_data(bad)

    def test_pairs_asynchronous_sensor_samples_with_bounded_age(self):
        samples = [(0.0, (1.0, 0.0, 0.0), 1_000_000),
                   (0.1, (0.0, 1.0, 0.0), 1_100_000)]
        self.assertEqual(nearest_magnetometer_field(1_080_000, samples),
                         (0.0, 1.0, 0.0))
        self.assertIsNone(nearest_magnetometer_field(1_250_001, samples))
        # The nearest sample may be slightly in the future due to independent
        # sensor scheduling; samples outside the bound are never reused.
        self.assertEqual(nearest_magnetometer_field(1_020_000, samples),
                         (1.0, 0.0, 0.0))

    def test_motor_diagnostics_preserve_unavailable_values_as_none(self):
        sample = {
            "timestamp_us": 42, "wheel_indices": [1, 2, 3],
            "sample_timestamp_us": [42, 42, None],
            "controller_valid": [True, True, False],
            "mode": [0, 0, None], "fault": [0, 0, None],
            "valid_fields": [31, 2, 0],
            "output_torque_nm": [0.1, None, None],
            "measured_q_current_a": [1.2, 0.8, None],
            "input_voltage_v": [22.4, None, None],
            "board_temperature_c": [24.0, None, None],
            "motor_temperature_c": [35.0, None, None],
            "firmware_version": [0x010200, 0x010304, None],
        }
        result = validate_motor_diagnostics(sample)
        self.assertEqual(result["measured_q_current_a"], (1.2, 0.8, None))
        self.assertEqual(result["motor_temperature_c"], (35.0, None, None))
        self.assertEqual(result["valid_fields"], (31, 2, 0))
        self.assertEqual(result["controller_valid"], (True, True, False))
        self.assertEqual(result["firmware_version"], (0x010200, 0x010304, None))

    def test_motor_poll_stats_are_typed_and_optional(self):
        sample = {
            "timestamp_us": 42, "wheel_indices": [1, 2, 3],
            "sample_timestamp_us": [42, 42, 42], "controller_valid": [True, True, True],
            "mode": [0, 0, 0], "fault": [0, 0, 0], "valid_fields": [0, 0, 0],
            "output_torque_nm": [None, None, None],
            "measured_q_current_a": [None, None, None],
            "input_voltage_v": [None, None, None],
            "board_temperature_c": [None, None, None],
            "motor_temperature_c": [None, None, None],
            "poll_stats": {
                "wheel_queries_sent": [100, 100, 100],
                "wheel_replies_accepted": [99, 98, 97],
                "wheel_reply_timeouts": [1, 2, 3],
                "wheel_reply_errors": [0, 1, 0],
                "bus_receive_errors": [0, 0, 1], "bus_rx_overflows": [0, 0, 1],
                "bus_drained_frames": [1, 2, 3], "bus_unmatched_frames": [0, 1, 0],
            },
        }
        result = validate_motor_diagnostics(sample)
        self.assertEqual(result["poll_stats"]["wheel_replies_accepted"], (99, 98, 97))
        self.assertEqual(result["poll_stats"]["bus_rx_overflows"], (0, 0, 1))
        for bad in (
            {**sample, "poll_stats": {**sample["poll_stats"], "bus_rx_overflows": [0, -1, 0]}},
            {**sample, "poll_stats": {**sample["poll_stats"], "wheel_queries_sent": [True, 1, 1]}},
            {**sample, "poll_stats": {**sample["poll_stats"], "unexpected": [0, 0, 0]}},
        ):
            with self.subTest(data=bad), self.assertRaises(ValueError):
                validate_motor_diagnostics(bad)

    def test_motor_poll_timing_is_read_only_typed_and_per_wheel(self):
        stat_names = (
            "wheel_queries_sent", "wheel_replies_accepted", "wheel_reply_timeouts",
            "wheel_reply_errors", "wheel_reply_latency_count", "wheel_reply_latency_sum_us",
            "wheel_reply_latency_min_us", "wheel_reply_latency_max_us",
            "wheel_reply_latency_last_us", "bus_receive_errors", "bus_rx_overflows",
            "bus_drained_frames", "bus_unmatched_frames",
        )
        sample = {
            "timestamp_us": 123456, "wheel_indices": [1, 2, 3],
            "latency_basis": "poller_observed_query_to_read",
            "poll_stats": {key: [10, 10, 10] for key in stat_names},
        }
        sample["poll_stats"].update({
            "wheel_replies_accepted": [10, 9, 6], "wheel_reply_timeouts": [0, 1, 4],
            "wheel_reply_latency_count": [10, 9, 6],
            "wheel_reply_latency_sum_us": [10000, 18000, 60000],
            "wheel_reply_latency_min_us": [500, 700, 1000],
            "wheel_reply_latency_max_us": [1500, 4000, 25000],
            "wheel_reply_latency_last_us": [900, 1200, 25000],
        })
        result = validate_motor_poll_timing(sample)
        self.assertEqual(result["poll_stats"]["wheel_reply_latency_count"], (10, 9, 6))
        self.assertEqual(result["poll_stats"]["wheel_reply_latency_max_us"], (1500, 4000, 25000))
        for bad in (
            {**sample, "latency_basis": "hardware_timestamp"},
            {**sample, "wheel_indices": [1, True, 3]},
            {**sample, "poll_stats": {**sample["poll_stats"], "wheel_reply_latency_count": [0, 9, 6]}},
            {**sample, "poll_stats": {**sample["poll_stats"], "wheel_reply_latency_min_us": [1600, 700, 1000]}},
            {**sample, "poll_stats": {**sample["poll_stats"], "unexpected": [0, 0, 0]}},
        ):
            with self.subTest(data=bad), self.assertRaises(ValueError):
                validate_motor_poll_timing(bad)

    def test_legacy_complete_diagnostics_schema_stays_readable(self):
        sample = {
            "timestamp_us": 42, "wheel_indices": [1, 2, 3],
            "mode": [0, 0, 0], "fault": [0, 0, 0], "valid_fields": [0, 0, 0],
            "output_torque_nm": [None, None, None],
            "measured_q_current_a": [None, None, None],
            "input_voltage_v": [None, None, None],
            "board_temperature_c": [None, None, None],
            "motor_temperature_c": [None, None, None],
        }
        result = validate_motor_diagnostics(sample)
        self.assertEqual(result["controller_valid"], (True, True, True))
        self.assertEqual(result["sample_timestamp_us"], (42, 42, 42))

    def test_motor_diagnostics_reject_invalid_schema_masks_and_values(self):
        valid = {
            "timestamp_us": 42, "wheel_indices": [1, 2, 3],
            "sample_timestamp_us": [42, None, None],
            "controller_valid": [True, False, False],
            "mode": [0, None, None], "fault": [0, None, None],
            "valid_fields": [2, 0, 0],
            "output_torque_nm": [None, None, None],
            "measured_q_current_a": [1.2, None, None],
            "input_voltage_v": [None, None, None],
            "board_temperature_c": [None, None, None],
            "motor_temperature_c": [None, None, None],
        }
        mutations = (
            {**valid, "timestamp_us": True},
            {**valid, "wheel_indices": [1, 2, 4]},
            {**valid, "valid_fields": [32, 0, 0]},
            {**valid, "mode": [False, 0, 0]},
            {**valid, "controller_valid": [True, 1, False]},
            {**valid, "sample_timestamp_us": [43, None, None]},
            {**valid, "mode": [0, 0, None]},
            {**valid, "measured_q_current_a": [float("inf"), None, None]},
            {**valid, "measured_q_current_a": [None, None, None]},
            {**valid, "firmware_version": [0x010200, 0x010200, None]},
            {**valid, "firmware_version": [True, None, None]},
            {**valid, "firmware_version": [0x100000000, None, None]},
            {**valid, "output_torque_nm": [0.0, None, None]},
            {key: value for key, value in valid.items() if key != "fault"},
        )
        for bad in mutations:
            with self.subTest(data=bad), self.assertRaises(ValueError):
                validate_motor_diagnostics(bad)


if __name__ == "__main__":
    unittest.main()
