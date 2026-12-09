"""Read-only Ground Station telemetry and camera timing capture.

This logger deliberately starts the normal UI in read-only mode. It records
sensor/motor frames and camera chunk metadata, but never stores JPEG payloads
or issues actuator commands.
"""

from __future__ import annotations

import argparse
import math
from collections import defaultdict
from datetime import datetime, timezone
import json
from pathlib import Path
import statistics
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from Ground_Station.ground_station.ui.main_window import GroundStation, main

CAPTURE_IDS = {
    "IMU_DATA", "MAG_DATA", "BATTERY_DATA", "MOTOR_SPEEDS",
    "MOTOR_DIAGNOSTICS", "MOTOR_POLL_TIMING", "SENSOR_STATUS", "LINK_STATUS",
    "CAMERA_FRAME_CHUNK", "ACK", "CAPABILITIES", "SYSTEM_STATUS",
}


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--duration", type=float, default=30.0)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--transport", choices=("serial", "tcp"), default="serial")
    parser.add_argument("--port", default="/dev/ttyACM0")
    parser.add_argument("--host", default="192.168.4.1")
    parser.add_argument("--tcp-port", type=int, default=5000)
    parser.add_argument("--baudrate", type=int, default=115200)
    return parser.parse_args(argv)


def summarize(events):
    by_id = defaultdict(list)
    for event in events:
        if event.get("type") == "RX" and event.get("msg_id") in CAPTURE_IDS:
            by_id[event["msg_id"]].append(event)
    summary = {"type": "SUMMARY", "counts": {}, "topics": {}}
    sequence_events = [e for e in events if e.get("type") == "RX_SEQUENCE"]
    seq_gaps = [e.get("missing_before", 0) for e in sequence_events]
    summary["receive_integrity"] = {
        "observed_incoming_messages": len(sequence_events),
        "sequence_gap_count": sum(gap > 0 for gap in seq_gaps),
        "missing_sequence_numbers": sum(seq_gaps),
        "largest_sequence_gap": max(seq_gaps, default=0),
        "out_of_order_or_reset_count": sum(
            bool(e.get("out_of_order_or_reset")) for e in sequence_events),
    }
    frame_sequence_events = [e for e in events if e.get("type") == "CAMERA_FRAME_SEQUENCE"]
    frame_gaps = [e.get("missing_before", 0) for e in frame_sequence_events]
    incomplete_frames = [e for e in events if e.get("type") == "CAMERA_FRAME_INCOMPLETE"]
    completed_frames = [e for e in events if e.get("type") == "CAMERA_FRAME_SUMMARY"]
    summary["receive_integrity"]["camera_frames"] = {
        "observed_frame_ids": len(frame_sequence_events),
        "missing_frame_id_count": sum(frame_gaps),
        "frame_id_gap_count": sum(gap > 0 for gap in frame_gaps),
        "largest_frame_id_gap": max(frame_gaps, default=0),
        "incomplete_observed_frames_at_capture_end": len(incomplete_frames),
        "missing_chunks_at_capture_end": sum(
            len(e.get("missing_chunk_indices", ())) for e in incomplete_frames),
        "duplicate_chunks": sum(e.get("duplicate_chunks", 0) for e in
                                 completed_frames + incomplete_frames),
    }
    for msg_id, records in by_id.items():
        summary["counts"][msg_id] = len(records)
        times = [r["host_rx_monotonic_s"] for r in records]
        gaps = [b - a for a, b in zip(times, times[1:]) if b > a]
        sizes = [r["wire_json_bytes"] for r in records]
        unique_rx = len(set(times))
        if gaps:
            ordered = sorted(gaps)
            summary["topics"][msg_id] = {
                "median_gap_ms": round(statistics.median(gaps) * 1000, 3),
                "p95_gap_ms": round(ordered[min(len(ordered) - 1,
                    max(0, math.ceil(0.95 * len(ordered)) - 1))] * 1000, 3),
                "mean_json_bytes": round(statistics.mean(sizes), 1),
                "approx_kbps": round(sum(sizes) * 8 /
                    max(times[-1] - times[0], 1e-6) / 1000, 2),
                "distinct_receive_timestamps": unique_rx,
                "messages_sharing_receive_timestamps": len(records) - unique_rx,
            }
        cube_times = [r["cube_timestamp_us"] / 1000.0 for r in records
                      if type(r.get("cube_timestamp_us")) is int]
        cube_gaps = [b - a for a, b in zip(cube_times, cube_times[1:]) if b > a]
        if cube_gaps:
            ordered_cube = sorted(cube_gaps)
            summary["topics"].setdefault(msg_id, {})["cube_timestamp_median_gap_ms"] = round(
                statistics.median(cube_gaps), 3)
            summary["topics"][msg_id]["cube_timestamp_p95_gap_ms"] = round(
                ordered_cube[min(len(ordered_cube) - 1,
                    max(0, math.ceil(0.95 * len(ordered_cube)) - 1))], 3)
        ages = [r["cube_sample_age_at_publish_ms"] for r in records
                if isinstance(r.get("cube_sample_age_at_publish_ms"), (int, float))]
        if ages:
            ordered_ages = sorted(ages)
            summary["topics"].setdefault(msg_id, {})["sample_age_at_publish_ms"] = {
                "median": round(statistics.median(ages), 3),
                "p95": round(ordered_ages[min(len(ordered_ages) - 1,
                    max(0, math.ceil(0.95 * len(ordered_ages)) - 1))], 3),
                "max": round(max(ages), 3),
            }
        wheel_ages = [[], [], []]
        for record in records:
            for index, age in enumerate(record.get("per_wheel_sample_age_at_publish_ms", ())[:3]):
                if isinstance(age, (int, float)):
                    wheel_ages[index].append(age)
        if any(wheel_ages):
            summary["topics"].setdefault(msg_id, {})["per_wheel_sample_age_at_publish_ms"] = []
            for axis_ages in wheel_ages:
                if not axis_ages:
                    summary["topics"][msg_id]["per_wheel_sample_age_at_publish_ms"].append(None)
                    continue
                ordered_axis = sorted(axis_ages)
                summary["topics"][msg_id]["per_wheel_sample_age_at_publish_ms"].append({
                    "median": round(statistics.median(axis_ages), 3),
                    "p95": round(ordered_axis[min(len(ordered_axis) - 1,
                        max(0, math.ceil(0.95 * len(ordered_axis)) - 1))], 3),
                    "max": round(max(axis_ages), 3),
                })
        validity_key = "valid" if msg_id == "MOTOR_SPEEDS" else (
            "controller_valid" if msg_id == "MOTOR_DIAGNOSTICS" else None)
        if validity_key:
            samples = [record.get("data", {}).get(validity_key, ()) for record in records]
            axis_counts = [sum(1 for sample in samples
                               if isinstance(sample, (list, tuple)) and
                               len(sample) > axis and sample[axis] is True)
                           for axis in range(3)]
            summary["topics"].setdefault(msg_id, {})["per_wheel_valid"] = [
                {"valid": count, "total": len(records),
                 "percent": round(100.0 * count / len(records), 2) if records else 0.0}
                for count in axis_counts
            ]
    motor_poll_records = by_id.get("MOTOR_POLL_TIMING", [])
    if len(motor_poll_records) < 2:
        motor_poll_records = by_id.get("MOTOR_DIAGNOSTICS", [])
    if len(motor_poll_records) >= 2:
        first_stats = motor_poll_records[0].get("data", {}).get("poll_stats", {})
        last_stats = motor_poll_records[-1].get("data", {}).get("poll_stats", {})

        def deltas(name, length):
            start = first_stats.get(name, ())
            end = last_stats.get(name, ())
            return [
                (end[i] - start[i] if len(start) > i and len(end) > i and
                 type(start[i]) is int and type(end[i]) is int and end[i] >= start[i]
                 else None)
                for i in range(length)
            ]

        queries = deltas("wheel_queries_sent", 3)
        accepted = deltas("wheel_replies_accepted", 3)
        timeouts = deltas("wheel_reply_timeouts", 3)
        errors = deltas("wheel_reply_errors", 3)
        latency_count = deltas("wheel_reply_latency_count", 3)
        latency_sum = deltas("wheel_reply_latency_sum_us", 3)
        latency_min = last_stats.get("wheel_reply_latency_min_us", ())
        latency_max = last_stats.get("wheel_reply_latency_max_us", ())
        latency_last = last_stats.get("wheel_reply_latency_last_us", ())
        summary["motor_poll_window"] = {
            "duration_s": round(
                motor_poll_records[-1]["host_rx_monotonic_s"] -
                motor_poll_records[0]["host_rx_monotonic_s"], 3),
            "wheels": [
                {
                    "queries": queries[i], "replies_accepted": accepted[i],
                    "timeouts": timeouts[i], "reply_errors": errors[i],
                    "reply_latency_count": latency_count[i],
                    "reply_latency_sum_us": latency_sum[i],
                    "reply_latency_mean_us": (
                        round(latency_sum[i] / latency_count[i], 1)
                        if latency_count[i] and latency_sum[i] is not None else None),
                    "reply_latency_min_since_boot_us": (
                        latency_min[i] if len(latency_min) > i and latency_count[i] else None),
                    "reply_latency_max_since_boot_us": (
                        latency_max[i] if len(latency_max) > i and latency_count[i] else None),
                    "reply_latency_last_us": (
                        latency_last[i] if len(latency_last) > i and latency_count[i] else None),
                }
                for i in range(3)
            ],
            "bus_drained_frames": deltas("bus_drained_frames", 3),
            "bus_unmatched_frames": deltas("bus_unmatched_frames", 3),
            "bus_receive_errors": deltas("bus_receive_errors", 3),
            "bus_rx_overflows": deltas("bus_rx_overflows", 3),
        }
    sensor_records = by_id.get("SENSOR_STATUS", [])
    if len(sensor_records) >= 2:
        first = sensor_records[0].get("data", {})
        last = sensor_records[-1].get("data", {})
        first_ms = sensor_records[0].get("cube_envelope_ms")
        last_ms = sensor_records[-1].get("cube_envelope_ms")
        elapsed_s = ((last_ms - first_ms) / 1000.0
                     if type(first_ms) is int and type(last_ms) is int and last_ms > first_ms
                     else None)
        polling_rates = {}
        if elapsed_s:
            for name in ("imu", "magnetometer"):
                before = first.get(name, {})
                after = last.get(name, {})
                counter_rates = {}
                for counter in ("samples", "not_ready", "bus_errors", "invalid"):
                    start = before.get(counter)
                    end = after.get(counter)
                    if type(start) is int and type(end) is int:
                        delta = ((end - start) & 0xFFFFFFFF)
                        counter_rates[counter + "_per_s"] = round(delta / elapsed_s, 2)
                if counter_rates:
                    counter_rates["read_attempts_per_s"] = round(sum(
                        counter_rates.get(key + "_per_s", 0.0)
                        for key in ("samples", "not_ready", "bus_errors", "invalid")), 2)
                    polling_rates[name] = counter_rates
        summary["sensor_polling"] = {
            "status_interval_s": round(elapsed_s, 3) if elapsed_s else None,
            "rates_per_s": polling_rates,
            "latest_observation_timing": last.get("observation_timing"),
        }
    frames = [e for e in events if e.get("type") == "CAMERA_FRAME_SUMMARY"]
    if frames:
        chunk_ages = defaultdict(dict)
        for event in events:
            if event.get("msg_id") != "CAMERA_FRAME_CHUNK":
                continue
            frame_id = event.get("frame_id")
            index = event.get("chunk_index")
            age = event.get("cube_sample_age_at_publish_ms")
            if not isinstance(frame_id, int) or not isinstance(index, int) or not isinstance(age, (int, float)):
                continue
            if index == 0:
                chunk_ages[frame_id]["first_chunk_age_ms"] = age
            if index == event.get("chunk_count", 0) - 1:
                chunk_ages[frame_id]["last_chunk_age_ms"] = age
        for frame in frames:
            recovered = chunk_ages.get(frame.get("frame_id"), {})
            for key, value in recovered.items():
                frame.setdefault(key, value)
        transfers = [f["transfer_ms"] for f in frames]
        payloads = [f["frame_bytes"] for f in frames]
        ordered_transfers = sorted(transfers)
        p95 = lambda values: sorted(values)[min(len(values) - 1,
            max(0, math.ceil(0.95 * len(values)) - 1))]
        summary["camera"] = {
            "complete_frames": len(frames),
            "mean_transfer_ms": round(statistics.mean(transfers), 3),
            "median_transfer_ms": round(statistics.median(transfers), 3),
            "p95_transfer_ms": round(p95(transfers), 3),
            "max_transfer_ms": round(max(transfers), 3),
            "mean_jpeg_bytes": round(statistics.mean(payloads), 1),
            "max_jpeg_bytes": max(payloads),
            "first_chunk_age_median_p95_ms": {
                "median": round(statistics.median(
                    f["first_chunk_age_ms"] for f in frames
                    if isinstance(f.get("first_chunk_age_ms"), (int, float))), 3),
                "p95": round(p95([f["first_chunk_age_ms"] for f in frames
                    if isinstance(f.get("first_chunk_age_ms"), (int, float))]), 3),
            } if any(isinstance(f.get("first_chunk_age_ms"), (int, float)) for f in frames) else None,
            "last_chunk_age_median_p95_ms": {
                "median": round(statistics.median(
                    f["last_chunk_age_ms"] for f in frames
                    if isinstance(f.get("last_chunk_age_ms"), (int, float))), 3),
                "p95": round(p95([f["last_chunk_age_ms"] for f in frames
                    if isinstance(f.get("last_chunk_age_ms"), (int, float))]), 3),
            } if any(isinstance(f.get("last_chunk_age_ms"), (int, float)) for f in frames) else None,
            "observed_fps": round((len(frames) - 1) /
                max(frames[-1]["host_rx_monotonic_s"] -
                    frames[0]["host_rx_monotonic_s"], 1e-6), 3)
                if len(frames) > 1 else 0.0,
        }
    tx_by_seq = {e["seq"]: e["host_tx_monotonic_s"] for e in events
                 if e.get("type") == "TX" and type(e.get("seq")) is int}
    rtts = []
    for event in events:
        if event.get("msg_id") == "ACK":
            tx = tx_by_seq.get(event.get("data", {}).get("ref_seq"))
            if tx is not None:
                rtts.append((event["host_rx_monotonic_s"] - tx) * 1000)
    if rtts:
        rtts.sort()
        summary["read_query_rtt_ms"] = {
            "count": len(rtts), "median": round(statistics.median(rtts), 3),
            "p95": round(rtts[min(len(rtts) - 1,
                max(0, math.ceil(0.95 * len(rtts)) - 1))], 3),
        }
    return summary


def run(argv=None):
    args = parse_args(argv)
    if not 5 <= args.duration <= 600:
        raise SystemExit("--duration must be from 5 through 600 seconds")
    path = args.output if args.output.is_absolute() else ROOT / args.output
    path.parent.mkdir(parents=True, exist_ok=True)
    out = path.open("w", encoding="utf-8", buffering=1)
    events = []
    active_frames = {}
    started = time.monotonic()
    out.write(json.dumps({
        "type": "SESSION", "utc": datetime.now(timezone.utc).isoformat(),
        "transport": args.transport,
        "endpoint": args.port if args.transport == "serial" else f"{args.host}:{args.tcp_port}",
        "read_only": True,
        "duration_s": args.duration,
    }, separators=(",", ":")) + "\n")

    original_rx = GroundStation._handle_rx
    original_init = GroundStation.__init__
    original_send = GroundStation._send
    last_rx_seq = None
    last_frame_id = None
    observed_frame_ids = set()

    def send(self, msg_id, data, quiet=False):
        before = time.monotonic()
        seq = original_send(self, msg_id, data, quiet=quiet)
        if msg_id in ("GET_STATUS", "GET_CAPABILITIES"):
            event = {"type": "TX", "host_tx_monotonic_s": before,
                     "host_tx_done_monotonic_s": time.monotonic(),
                     "msg_id": msg_id, "seq": seq}
            events.append(event)
            out.write(json.dumps(event, separators=(",", ":")) + "\n")
        return seq

    def handle_rx(self, message, received_monotonic_s):
        nonlocal last_rx_seq, last_frame_id
        msg_id = message.get("msg_id")
        seq = message.get("seq")
        if type(seq) is int:
            missing_before = (max(0, seq - last_rx_seq - 1)
                              if last_rx_seq is not None and seq > last_rx_seq else 0)
            sequence_event = {
                "type": "RX_SEQUENCE", "host_rx_monotonic_s": received_monotonic_s,
                "msg_id": msg_id, "seq": seq, "missing_before": missing_before,
                "out_of_order_or_reset": last_rx_seq is not None and seq <= last_rx_seq,
            }
            events.append(sequence_event)
            out.write(json.dumps(sequence_event, separators=(",", ":")) + "\n")
            last_rx_seq = seq
        if msg_id in CAPTURE_IDS:
            data = message.get("data", {})
            event = {
                "type": "RX", "utc": datetime.now(timezone.utc).isoformat(),
                "host_rx_monotonic_s": received_monotonic_s,
                "msg_id": msg_id, "seq": message.get("seq"),
                "cube_timestamp_us": data.get("timestamp_us"),
                "cube_envelope_ms": message.get("t_ms"),
                "wire_json_bytes": len(json.dumps(message, separators=(",", ":")).encode()) + 1,
            }
            if type(event["cube_timestamp_us"]) is int and type(event["cube_envelope_ms"]) is int:
                if msg_id in ("IMU_DATA", "MAG_DATA", "BATTERY_DATA", "CAMERA_FRAME_CHUNK"):
                    # These payload timestamps and envelope t_ms share the
                    # firmware monotonic clock. Camera timestamp is documented
                    # as since boot by esp_camera.h/cam_hal.c.
                    event["cube_sample_age_at_publish_ms"] = round(
                        event["cube_envelope_ms"] - event["cube_timestamp_us"] / 1000.0, 3)
                elif msg_id in ("MOTOR_SPEEDS", "MOTOR_DIAGNOSTICS"):
                    event["per_wheel_sample_age_at_publish_ms"] = [
                        (round(max(0.0, event["cube_envelope_ms"] - stamp / 1000.0), 3)
                         if type(stamp) is int else None)
                        for stamp in data.get("sample_timestamp_us", [None] * 3)
                    ]
            if msg_id == "CAMERA_FRAME_CHUNK":
                frame_id = data.get("frame_id")
                index = data.get("chunk_index")
                count = data.get("chunk_count")
                state = active_frames.get(frame_id)
                if state is None:
                    state = {"first": received_monotonic_s, "last": received_monotonic_s,
                             "received_indices": set(), "duplicate_chunks": 0,
                             "frame_bytes": data.get("frame_bytes"),
                             "chunk_count": count, "first_cube_age_ms": None,
                             "last_cube_age_ms": None}
                    active_frames[frame_id] = state
                if isinstance(frame_id, int) and frame_id not in observed_frame_ids:
                    missing_ids = (max(0, frame_id - last_frame_id - 1)
                                   if last_frame_id is not None and frame_id > last_frame_id else 0)
                    frame_sequence_event = {
                        "type": "CAMERA_FRAME_SEQUENCE", "frame_id": frame_id,
                        "missing_before": missing_ids,
                        "out_of_order_or_reset": last_frame_id is not None and frame_id <= last_frame_id,
                    }
                    events.append(frame_sequence_event)
                    out.write(json.dumps(frame_sequence_event, separators=(",", ":")) + "\n")
                    observed_frame_ids.add(frame_id)
                    if last_frame_id is None or frame_id > last_frame_id:
                        last_frame_id = frame_id
                if index == 0:
                    state["first"] = received_monotonic_s
                    state["first_cube_age_ms"] = event.get("cube_sample_age_at_publish_ms")
                if index == count - 1:
                    state["last"] = received_monotonic_s
                    state["last_cube_age_ms"] = event.get("cube_sample_age_at_publish_ms")
                if isinstance(index, int):
                    if index in state["received_indices"]:
                        state["duplicate_chunks"] += 1
                    state["received_indices"].add(index)
                event.update({"frame_id": frame_id, "chunk_index": index,
                              "chunk_count": count, "frame_bytes": data.get("frame_bytes"),
                              "chunk_wire_json_bytes": event["wire_json_bytes"]})
                if isinstance(count, int) and count > 0 and len(state["received_indices"]) == count:
                    frame = {
                        "type": "CAMERA_FRAME_SUMMARY", "frame_id": frame_id,
                        "host_rx_monotonic_s": received_monotonic_s,
                        "transfer_ms": round((received_monotonic_s - state["first"]) * 1000, 3),
                        "frame_bytes": state["frame_bytes"],
                        "chunk_count": state["chunk_count"],
                        "duplicate_chunks": state["duplicate_chunks"],
                        "first_chunk_age_ms": state["first_cube_age_ms"],
                        "last_chunk_age_ms": state["last_cube_age_ms"],
                    }
                    events.append(frame)
                    out.write(json.dumps(frame, separators=(",", ":")) + "\n")
                    active_frames.pop(frame_id, None)
            else:
                event["data"] = data
            events.append(event)
            out.write(json.dumps(event, separators=(",", ":")) + "\n")
        return original_rx(self, message, received_monotonic_s)

    def init(self, *positional, **kwargs):
        original_init(self, *positional, **kwargs)
        self.after(round(args.duration * 1000), self._close)

    GroundStation._handle_rx = handle_rx
    GroundStation.__init__ = init
    GroundStation._send = send
    try:
        cli = ["--transport", args.transport, "--auto-connect", "--read-only"]
        if args.transport == "serial":
            cli.extend(["--serial-port", args.port, "--baudrate", str(args.baudrate)])
        else:
            cli.extend(["--host", args.host, "--port", str(args.tcp_port)])
        main(cli)
    finally:
        GroundStation._handle_rx = original_rx
        GroundStation.__init__ = original_init
        GroundStation._send = original_send
        for frame_id, state in sorted(active_frames.items()):
            count = state.get("chunk_count")
            received = state.get("received_indices", set())
            expected = set(range(count)) if isinstance(count, int) and count > 0 else set()
            incomplete = {
                "type": "CAMERA_FRAME_INCOMPLETE", "frame_id": frame_id,
                "chunk_count": count, "received_chunks": len(received),
                "missing_chunk_indices": sorted(expected - received),
                "duplicate_chunks": state.get("duplicate_chunks", 0),
                "at_capture_end": True,
            }
            events.append(incomplete)
            out.write(json.dumps(incomplete, separators=(",", ":")) + "\n")
        elapsed = time.monotonic() - started
        summary = summarize(events)
        summary["duration_s"] = round(elapsed, 3)
        out.write(json.dumps(summary, separators=(",", ":")) + "\n")
        out.close()
        print(json.dumps(summary, indent=2, sort_keys=True))
        print(f"capture={path}")


if __name__ == "__main__":
    run()
