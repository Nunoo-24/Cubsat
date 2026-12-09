"""Summaries preserve per-wheel freshness and camera end-to-end ages."""

import unittest

from tools.ground_station_telemetry_watch import summarize


class GroundStationTelemetryWatchTests(unittest.TestCase):
    def test_summary_reports_protocol_and_camera_receive_gaps(self):
        events = [
            {"type": "RX_SEQUENCE", "msg_id": "MOTOR_SPEEDS", "seq": 100,
             "missing_before": 0},
            {"type": "RX_SEQUENCE", "msg_id": "MOTOR_SPEEDS", "seq": 103,
             "missing_before": 2},
            {"type": "RX_SEQUENCE", "msg_id": "MOTOR_SPEEDS", "seq": 102,
             "missing_before": 0,
             "out_of_order_or_reset": True},
            {"type": "CAMERA_FRAME_SEQUENCE", "frame_id": 10,
             "missing_before": 0},
            {"type": "CAMERA_FRAME_SEQUENCE", "frame_id": 12,
             "missing_before": 1},
            {"type": "CAMERA_FRAME_SUMMARY", "frame_id": 10,
             "host_rx_monotonic_s": 1.0, "transfer_ms": 10,
             "frame_bytes": 100, "chunk_count": 2, "duplicate_chunks": 2},
            {"type": "CAMERA_FRAME_INCOMPLETE", "frame_id": 12,
             "missing_chunk_indices": [1, 3], "duplicate_chunks": 1},
        ]

        integrity = summarize(events)["receive_integrity"]

        self.assertEqual(integrity["observed_incoming_messages"], 3)
        self.assertEqual(integrity["sequence_gap_count"], 1)
        self.assertEqual(integrity["missing_sequence_numbers"], 2)
        self.assertEqual(integrity["largest_sequence_gap"], 2)
        self.assertEqual(integrity["out_of_order_or_reset_count"], 1)
        self.assertEqual(integrity["camera_frames"], {
            "observed_frame_ids": 2,
            "missing_frame_id_count": 1,
            "frame_id_gap_count": 1,
            "largest_frame_id_gap": 1,
            "incomplete_observed_frames_at_capture_end": 1,
            "missing_chunks_at_capture_end": 2,
            "duplicate_chunks": 3,
        })

    def test_summary_reports_per_wheel_poll_reply_latency_window(self):
        def diagnostics(t, counts, sums, replies, timeouts, last, drained, unmatched):
            return {
                "type": "RX", "msg_id": "MOTOR_POLL_TIMING",
                "host_rx_monotonic_s": t, "wire_json_bytes": 100,
                "data": {
                    "controller_valid": [True, True, True],
                    "poll_stats": {
                        "wheel_queries_sent": counts,
                        "wheel_replies_accepted": replies,
                        "wheel_reply_timeouts": timeouts,
                        "wheel_reply_errors": [0, 0, 0],
                        "wheel_reply_latency_count": replies,
                        "wheel_reply_latency_sum_us": sums,
                        "wheel_reply_latency_min_us": [500, 700, 900],
                        "wheel_reply_latency_max_us": [2500, 5000, 90000],
                        "wheel_reply_latency_last_us": last,
                        "bus_drained_frames": drained,
                        "bus_unmatched_frames": unmatched,
                        "bus_receive_errors": [0, 0, 0],
                        "bus_rx_overflows": [0, 0, 0],
                    },
                },
            }

        result = summarize([
            diagnostics(1.0, [10, 10, 10], [10_000, 20_000, 30_000],
                        [10, 10, 8], [0, 0, 2], [1000, 2000, 4000],
                        [0, 0, 14], [0, 0, 7]),
            diagnostics(2.0, [20, 20, 18], [20_000, 42_000, 54_000],
                        [20, 20, 12], [0, 0, 6], [1500, 2500, 90000],
                        [0, 0, 28], [0, 0, 14]),
        ])

        self.assertEqual(result["motor_poll_window"]["duration_s"], 1.0)
        self.assertEqual(result["motor_poll_window"]["wheels"][2], {
            "queries": 8, "replies_accepted": 4, "timeouts": 4,
            "reply_errors": 0, "reply_latency_count": 4,
            "reply_latency_sum_us": 24000, "reply_latency_mean_us": 6000.0,
            "reply_latency_min_since_boot_us": 900,
            "reply_latency_max_since_boot_us": 90000,
            "reply_latency_last_us": 90000,
        })
        self.assertEqual(result["motor_poll_window"]["bus_drained_frames"], [0, 0, 14])

    def test_summary_reports_wheel_validity_and_camera_chunk_ages(self):
        events = [
            {
                "type": "RX", "msg_id": "MOTOR_SPEEDS",
                "host_rx_monotonic_s": 1.0, "wire_json_bytes": 100,
                "cube_timestamp_us": 900_000,
                "per_wheel_sample_age_at_publish_ms": [10, 20, 30],
                "data": {"valid": [True, True, False]},
            },
            {
                "type": "RX", "msg_id": "MOTOR_SPEEDS",
                "host_rx_monotonic_s": 1.1, "wire_json_bytes": 100,
                "cube_timestamp_us": 1_000_000,
                "per_wheel_sample_age_at_publish_ms": [15, 25, 35],
                "data": {"valid": [True, False, True]},
            },
            {
                "type": "RX", "msg_id": "SENSOR_STATUS",
                "host_rx_monotonic_s": 1.0, "wire_json_bytes": 200,
                "cube_envelope_ms": 1000,
                "data": {
                    "imu": {"samples": 20, "not_ready": 30, "bus_errors": 0, "invalid": 0},
                    "magnetometer": {"samples": 8, "not_ready": 42, "bus_errors": 0, "invalid": 0},
                    "observation_timing": {"period_us": 4000, "starts": 100},
                },
            },
            {
                "type": "RX", "msg_id": "SENSOR_STATUS",
                "host_rx_monotonic_s": 2.0, "wire_json_bytes": 200,
                "cube_envelope_ms": 2000,
                "data": {
                    "imu": {"samples": 220, "not_ready": 80, "bus_errors": 0, "invalid": 0},
                    "magnetometer": {"samples": 88, "not_ready": 332, "bus_errors": 0, "invalid": 0},
                    "observation_timing": {"period_us": 4000, "starts": 200, "skipped": 0},
                },
            },
            {
                "type": "CAMERA_FRAME_SUMMARY", "frame_id": 1,
                "host_rx_monotonic_s": 1.0, "transfer_ms": 50,
                "frame_bytes": 1000, "chunk_count": 2,
            },
            {
                "type": "CAMERA_FRAME_SUMMARY", "frame_id": 2,
                "host_rx_monotonic_s": 2.0, "transfer_ms": 60,
                "frame_bytes": 1100, "chunk_count": 2,
            },
            {
                "type": "RX", "msg_id": "CAMERA_FRAME_CHUNK",
                "frame_id": 1, "chunk_index": 0, "chunk_count": 2,
                "host_rx_monotonic_s": 0.9, "wire_json_bytes": 50,
                "cube_sample_age_at_publish_ms": 20,
            },
            {
                "type": "RX", "msg_id": "CAMERA_FRAME_CHUNK",
                "frame_id": 1, "chunk_index": 1, "chunk_count": 2,
                "host_rx_monotonic_s": 0.95, "wire_json_bytes": 50,
                "cube_sample_age_at_publish_ms": 70,
            },
            {
                "type": "RX", "msg_id": "CAMERA_FRAME_CHUNK",
                "frame_id": 2, "chunk_index": 0, "chunk_count": 2,
                "host_rx_monotonic_s": 1.9, "wire_json_bytes": 50,
                "cube_sample_age_at_publish_ms": 30,
            },
            {
                "type": "RX", "msg_id": "CAMERA_FRAME_CHUNK",
                "frame_id": 2, "chunk_index": 1, "chunk_count": 2,
                "host_rx_monotonic_s": 1.95, "wire_json_bytes": 50,
                "cube_sample_age_at_publish_ms": 90,
            },
        ]

        result = summarize(events)

        self.assertEqual(
            result["topics"]["MOTOR_SPEEDS"]["per_wheel_valid"],
            [
                {"valid": 2, "total": 2, "percent": 100.0},
                {"valid": 1, "total": 2, "percent": 50.0},
                {"valid": 1, "total": 2, "percent": 50.0},
            ],
        )
        self.assertEqual(
            result["camera"]["first_chunk_age_median_p95_ms"],
            {"median": 25.0, "p95": 30},
        )
        self.assertEqual(
            result["camera"]["last_chunk_age_median_p95_ms"],
            {"median": 80.0, "p95": 90},
        )
        self.assertEqual(
            result["sensor_polling"]["rates_per_s"]["imu"],
            {"samples_per_s": 200.0, "not_ready_per_s": 50.0,
             "bus_errors_per_s": 0.0, "invalid_per_s": 0.0,
             "read_attempts_per_s": 250.0},
        )
        self.assertEqual(
            result["sensor_polling"]["latest_observation_timing"]["period_us"], 4000
        )


if __name__ == "__main__":
    unittest.main()
