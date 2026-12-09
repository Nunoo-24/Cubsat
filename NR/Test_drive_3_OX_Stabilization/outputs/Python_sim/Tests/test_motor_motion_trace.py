import json
import tempfile
import unittest
from pathlib import Path

from Ground_Station.ground_station.features.motors.motion_trace import (
    MAX_MOTION_TRACE_RECORDS,
    append_motion_record,
    new_motion_trace,
    write_motion_trace,
)


class MotorMotionTraceTests(unittest.TestCase):
    def test_keeps_timestamped_motor_sensor_and_command_frames(self):
        records = new_motion_trace()
        payload = {"wheel_index": 1, "target_rpm": 600.0}
        self.assertTrue(append_motion_record(
            records, "tx", {"msg_id": "SET_WHEEL_RPM", "seq": 7, "data": payload},
            12.5, wall_time="2026-12-05T12:00:00+00:00"))
        self.assertTrue(append_motion_record(
            records, "rx", {"msg_id": "MOTOR_SPEEDS", "seq": 8,
                             "data": {"valid": [True, False, False]}},
            12.6, wall_time="2026-12-05T12:00:00.1+00:00"))
        self.assertTrue(append_motion_record(
            records, "rx", {"msg_id": "IMU_DATA", "seq": 9,
                             "data": {"gx": 0.1}}, 12.7))
        self.assertFalse(append_motion_record(
            records, "rx", {"msg_id": "CAMERA_FRAME_CHUNK", "seq": 10,
                             "data": {"chunk": "large"}}, 12.8))

        payload["target_rpm"] = 0.0
        self.assertEqual(len(records), 3)
        self.assertEqual(records[0]["data"]["target_rpm"], 600.0)
        self.assertEqual(records[0]["host_monotonic_s"], 12.5)

    def test_exports_jsonl_records_without_dropping_payload_fields(self):
        records = new_motion_trace()
        append_motion_record(records, "rx", {
            "msg_id": "MOTOR_DIAGNOSTICS", "seq": 4,
            "data": {"measured_q_current_a": [0.0, None, None], "mode": [0, None, None]},
        }, 42.0, wall_time="2026-12-05T12:00:00+00:00")
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "trace.jsonl"
            self.assertEqual(write_motion_trace(path, records), 1)
            exported = [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines()]
        self.assertEqual(exported[0]["msg_id"], "MOTOR_DIAGNOSTICS")
        self.assertEqual(exported[0]["data"]["measured_q_current_a"], [0.0, None, None])
        self.assertLessEqual(records.maxlen, MAX_MOTION_TRACE_RECORDS)


if __name__ == "__main__":
    unittest.main()
