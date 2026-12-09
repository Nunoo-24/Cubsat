"""Regression coverage for bringing a saved calibration live on async sensors."""
import unittest
from collections import deque
from types import SimpleNamespace

from Ground_Station.ground_station.ui.main_window import GroundStation
from Ground_Station.ground_station.features.calibration.virtual_cube_calibration import FaceCalibrationSession
from Ground_Station.ground_station.telemetry.sensor_validation import nearest_magnetometer_field


class RestoredAttitudeTests(unittest.TestCase):
    def test_restored_calibration_initializes_with_25ms_sensor_skew(self):
        gravity = 9.80665
        captures = [
            {"face": "+X", "timestamp_us": 1_000_000, "accel": [gravity, 0, 0],
             "gyro_bias": [0, 0, 0], "mag": [20e-6, 0, -40e-6]},
            {"face": "+Y", "timestamp_us": 1_500_000, "accel": [0, gravity, 0],
             "gyro_bias": [0, 0, 0], "mag": [20e-6, 0, -40e-6]},
            {"face": "-Z", "timestamp_us": 2_000_000, "accel": [0, 0, -gravity],
             "gyro_bias": [0, 0, 0], "mag": [20e-6, 0, -40e-6]},
        ]
        calibration = FaceCalibrationSession()
        calibration.restore(captures)
        result = calibration.result
        imu_time = 2_100_000
        mag_samples = deque([(0.0, result["initial_mag_sensor"], imu_time - 25_000)])
        station = SimpleNamespace(
            face_calibration=calibration,
            cubo_mag_samples=mag_samples,
            usb_attitude_tracker=None,
            usb_attitude_q=None,
            usb_attitude_rx=None,
            _paired_mag_for_imu=lambda timestamp: nearest_magnetometer_field(
                timestamp, mag_samples, max_skew_us=100_000),
            _update_usb_attitude_panels=lambda _q: None,
        )

        GroundStation._update_sensor_attitude(
            station, imu_time, (0.0, 0.0, 0.0), result["initial_accel_sensor"], 12.0)

        self.assertIsNotNone(station.usb_attitude_tracker)
        self.assertIsNotNone(station.usb_attitude_q)
        self.assertEqual(station.usb_attitude_rx, 12.0)


if __name__ == "__main__":
    unittest.main()
