import contextlib
import io
import tempfile
import unittest
from pathlib import Path

from Ground_Station.ground_station.features.event_log.sensor_trace import write_sensor_trace
from tools.analyze_stationary_imu import analyze


class StationaryImuAnalysisTests(unittest.TestCase):
    def test_reports_bias_noise_drift_and_magnetometer_summary(self):
        imu = []
        mag = []
        for index in range(200):
            received = index * 0.01
            timestamp_us = index * 10_000
            noise = 0.002 if index % 2 else -0.002
            imu.append((received, (0.01 + noise, -0.02, 0.03),
                        (0.0, 0.0, 9.80665), timestamp_us))
            if index % 10 == 0:
                mag.append((received, (20e-6, 0.0, -40e-6), timestamp_us))
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "stationary.csv"
            write_sensor_trace(path, imu, mag, now=2.0, window_s=10)
            output = io.StringIO()
            with contextlib.redirect_stdout(output):
                analyze(path)
        report = output.getvalue()
        self.assertIn("IMU records: 200", report)
        self.assertIn("median=+0.0100000 rad/s", report)
        self.assertIn("raw mean-only drift=+1.140 deg", report)
        self.assertIn("Gyro-only after per-axis median bias removal", report)
        self.assertIn("Instant accel+MAG TRIAD relative orientation", report)
        self.assertIn("AttitudeTracker replay using full-trace median bias", report)
        self.assertIn("MAG records: 20", report)

    def test_rejects_trace_without_enough_imu_data(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "short.csv"
            write_sensor_trace(path, [], [], now=1)
            with self.assertRaisesRegex(ValueError, "three valid IMU samples"):
                analyze(path)


if __name__ == "__main__":
    unittest.main()
