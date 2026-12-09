"""Read-only USB TMTC smoke probe for the currently attached Cube."""
import json
from pathlib import Path
import sys
import time

# Support the documented direct invocation `python tools/usb_tmtc_probe.py`.
PROJECT_ROOT = Path(__file__).resolve().parents[1]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from Ground_Station.ground_station.transports.usb_serial_tmtc import open_serial
from Shared.python.tmtc_protocol import create_message, encode_message


def main():
    link = open_serial("/dev/ttyACM0", timeout=0.2)
    try:
        # Retry read-only bootstrap requests after startup, since a USB reset
        # can temporarily leave the host connected while firmware reboots.
        deadline = time.monotonic() + 15.0
        next_request = time.monotonic()
        seq = 1
        buf = bytearray()
        counts = {}
        samples = {}
        motor_speed_valid_counts = [0, 0, 0]
        motor_speed_invalid_counts = [0, 0, 0]
        motor_speed_latest = None
        motor_diagnostics_latest = None
        motor_poll_timing_latest = None
        capabilities = []
        status_uptime = []
        logs = []
        while time.monotonic() < deadline:
            if time.monotonic() >= next_request:
                link.sendall(encode_message(create_message(seq, "GET_CAPABILITIES", {})))
                seq += 1
                link.sendall(encode_message(create_message(seq, "GET_STATUS", {})))
                seq += 1
                next_request = time.monotonic() + 3.0
            try:
                buf.extend(link.recv(4096))
            except Exception:
                continue
            while b"\n" in buf:
                raw, _, tail = buf.partition(b"\n")
                buf = bytearray(tail)
                line = raw.decode("utf-8", "replace")
                try:
                    message = json.loads(line)
                except Exception:
                    # Preserve every human-readable runtime log line. Filtering
                    # only known sensor keywords hid CAN/controller startup
                    # information during hardware discovery.
                    if line.strip():
                        logs.append(line)
                    continue
                kind = message.get("msg_id", "?")
                counts[kind] = counts.get(kind, 0) + 1
                data = message.get("data", {})
                if kind == "MOTOR_SPEEDS":
                    valid = data.get("valid", [])
                    speeds = data.get("relative_rad_s", [])
                    for index in range(min(3, len(valid))):
                        if valid[index] is True:
                            motor_speed_valid_counts[index] += 1
                        else:
                            motor_speed_invalid_counts[index] += 1
                    motor_speed_latest = {
                        "valid": valid,
                        "relative_rad_s": speeds,
                        "timestamp_us": data.get("timestamp_us"),
                    }
                elif kind == "MOTOR_DIAGNOSTICS":
                    motor_diagnostics_latest = data
                elif kind == "MOTOR_POLL_TIMING":
                    motor_poll_timing_latest = data
                if kind == "SYSTEM_STATUS" and isinstance(data.get("uptime_ms"), int):
                    status_uptime.append(data["uptime_ms"])
                if kind == "CAPABILITIES":
                    capabilities.append(data)
                if kind not in samples:
                    if kind == "CAMERA_FRAME_CHUNK":
                        data = {k: (len(v) if isinstance(v, str) else v)
                                for k, v in data.items() if k != "data"}
                        data["data_chars"] = len(message.get("data", {}).get("data", ""))
                    samples[kind] = data
        print("counts=" + json.dumps(counts, sort_keys=True))
        print("status_uptime_ms=" + json.dumps(status_uptime))
        print("capabilities=" + json.dumps(capabilities, sort_keys=True))
        print("samples=" + json.dumps(samples, sort_keys=True)[:6000])
        print("motor_speed_valid_counts=" + json.dumps(motor_speed_valid_counts))
        print("motor_speed_invalid_counts=" + json.dumps(motor_speed_invalid_counts))
        print("motor_speed_latest=" + json.dumps(motor_speed_latest, sort_keys=True))
        print("motor_diagnostics_latest=" + json.dumps(motor_diagnostics_latest, sort_keys=True))
        print("motor_poll_timing_latest=" + json.dumps(motor_poll_timing_latest, sort_keys=True))
        print("logs=" + json.dumps(logs[-30:]))
    finally:
        link.close()


if __name__ == "__main__":
    main()
