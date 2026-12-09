import csv
import tempfile
import unittest
from pathlib import Path

from Ground_Station.ground_station.features.event_log.sensor_trace import TRACE_COLUMNS, sensor_trace_rows, write_sensor_trace


class SensorTraceTests(unittest.TestCase):
    def setUp(self):
        self.imu = [
            (1.0, (0.1, 0.2, 0.3), (1.0, 2.0, 9.7), 1_000_000),
            (9.0, (-0.1, -0.2, -0.3), (1.1, 2.1, 9.6), 9_000_000),
            (10.1, (9.0, 9.0, 9.0), (0.0, 0.0, 0.0), 10_100_000),
        ]
        self.mag = [
            (2.0, (20e-6, 1e-6, -40e-6), 2_000_000),
            (9.5, (21e-6, 2e-6, -41e-6), 9_500_000),
        ]

    def test_keeps_unfiltered_samples_in_requested_receive_window(self):
        rows = sensor_trace_rows(self.imu, self.mag, now=10.0, window_s=10.0)
        self.assertEqual([row[0] for row in rows], ["IMU", "MAG", "IMU", "MAG"])
        self.assertEqual(rows[0][3:6], (0.1, 0.2, 0.3))
        self.assertEqual(rows[-1][1], 9_500_000)
        self.assertEqual(len(rows[0]), len(TRACE_COLUMNS))

    def test_writes_header_and_raw_rows(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "trace.csv"
            count = write_sensor_trace(path, self.imu, self.mag, now=10.0)
            with path.open(newline="", encoding="utf-8") as stream:
                data = list(csv.reader(stream))
        self.assertEqual(count, 4)
        self.assertEqual(data[0], list(TRACE_COLUMNS))
        self.assertEqual(data[1][0], "IMU")
        self.assertEqual(data[1][3:6], ["0.1", "0.2", "0.3"])

    def test_rejects_invalid_window_and_sample_shape(self):
        with self.assertRaises(ValueError):
            sensor_trace_rows([], [], now=1, window_s=0)
        with self.assertRaises(ValueError):
            sensor_trace_rows([(0, (0, 0, 0), (0, 0, 0))], [], now=1)


if __name__ == "__main__":
    unittest.main()
