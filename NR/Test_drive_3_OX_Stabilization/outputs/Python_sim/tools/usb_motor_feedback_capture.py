"""Capture timestamped motor telemetry over USB without sending actuator commands."""

import argparse
import json
from pathlib import Path
import sys
import time

PROJECT_ROOT = Path(__file__).resolve().parents[1]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from Ground_Station.ground_station.transports.usb_serial_tmtc import open_serial
from Shared.python.tmtc_protocol import create_message, encode_message


CAPTURED_IDS = {
    "ACK", "BATTERY_DATA", "CAPABILITIES", "MOTOR_DIAGNOSTICS",
    "MOTOR_POLL_TIMING",
    "LINK_STATUS", "MOTOR_SPEEDS", "SENSOR_STATUS", "SYSTEM_STATUS",
}


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", default="/dev/ttyACM0")
    parser.add_argument("--baudrate", type=int, default=115200)
    parser.add_argument("--duration", type=float, default=30.0)
    parser.add_argument("--output", type=Path, required=True)
    return parser.parse_args()


def summarize(samples):
    result = {"motor_speed_frames": 0, "diagnostic_frames": 0,
              "poll_timing_frames": 0, "latest_poll_timing": None,
              "valid_speed_count": [0, 0, 0],
              "first_sample_timestamp_us": [None, None, None],
              "last_sample_timestamp_us": [None, None, None],
              "last_valid_host_elapsed_s": [None, None, None]}
    for record in samples:
        kind = record["msg_id"]
        data = record["data"]
        if kind == "MOTOR_SPEEDS":
            result["motor_speed_frames"] += 1
            for index, valid in enumerate(data.get("valid", ())[:3]):
                stamp = data.get("sample_timestamp_us", [None] * 3)[index]
                if valid and type(stamp) is int:
                    result["valid_speed_count"][index] += 1
                    if result["first_sample_timestamp_us"][index] is None:
                        result["first_sample_timestamp_us"][index] = stamp
                    result["last_sample_timestamp_us"][index] = stamp
                    result["last_valid_host_elapsed_s"][index] = record["host_elapsed_s"]
        elif kind == "MOTOR_DIAGNOSTICS":
            result["diagnostic_frames"] += 1
        elif kind == "MOTOR_POLL_TIMING":
            result["poll_timing_frames"] += 1
            result["latest_poll_timing"] = data
    result["valid_speed_fraction"] = [
        count / result["motor_speed_frames"] if result["motor_speed_frames"] else 0.0
        for count in result["valid_speed_count"]]
    return result


def main():
    args = parse_args()
    if not (0 < args.duration <= 600):
        raise SystemExit("--duration must be in the range (0, 600] seconds")
    args.output.parent.mkdir(parents=True, exist_ok=True)
    link = open_serial(args.port, baudrate=args.baudrate, timeout=0.2)
    start = time.monotonic()
    deadline = start + args.duration
    next_request = start
    seq = 1
    buffer = bytearray()
    samples = []
    try:
        with args.output.open("w", encoding="utf-8") as output:
            while time.monotonic() < deadline:
                now = time.monotonic()
                if now >= next_request:
                    # These bootstrap queries only read Cube status/capabilities.
                    for msg_id in ("GET_CAPABILITIES", "GET_STATUS"):
                        link.sendall(encode_message(create_message(seq, msg_id, {})))
                        seq += 1
                    next_request = now + 3.0
                try:
                    buffer.extend(link.recv(4096))
                except Exception:
                    continue
                while b"\n" in buffer:
                    raw, _, tail = buffer.partition(b"\n")
                    buffer = bytearray(tail)
                    try:
                        message = json.loads(raw.decode("utf-8"))
                    except (UnicodeDecodeError, json.JSONDecodeError):
                        continue
                    kind = message.get("msg_id")
                    if kind not in CAPTURED_IDS:
                        continue
                    record = {"host_elapsed_s": round(time.monotonic() - start, 6),
                              "msg_id": kind, "data": message.get("data", {})}
                    samples.append(record)
                    output.write(json.dumps(record, separators=(",", ":")) + "\n")
            summary = {"msg_id": "CAPTURE_SUMMARY",
                       "duration_s": round(time.monotonic() - start, 3),
                       **summarize(samples)}
            output.write(json.dumps(summary, separators=(",", ":")) + "\n")
    finally:
        link.close()
    print(json.dumps(summary, indent=2, sort_keys=True))
    print(f"capture={args.output}")


if __name__ == "__main__":
    main()
