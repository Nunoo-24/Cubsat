"""Bounded raw Ground Station trace for supervised motor-motion diagnosis."""

from __future__ import annotations

from collections import deque
from copy import deepcopy
from datetime import datetime, timezone
import json
from pathlib import Path


MAX_MOTION_TRACE_RECORDS = 50_000
MOTION_TRACE_RX_IDS = frozenset({
    "ACK",
    "BATTERY_DATA",
    "COMMAND_REJECTED",
    "IMU_DATA",
    "MAG_DATA",
    "MOTOR_DIAGNOSTICS",
    "MOTOR_FEEDBACK_TIMEOUT_STATUS",
    "MOTOR_SPEEDS",
    "SENSOR_STATUS",
    "SYSTEM_STATUS",
})
MOTION_TRACE_TX_IDS = frozenset({
    "MOTOR_CHECK_ABORT",
    "MOTOR_CHECK_START",
    "SET_MOTOR_FEEDBACK_TIMEOUT",
    "SET_WHEEL_RPM",
    "STOP_WHEELS",
})


def new_motion_trace():
    """Create bounded session storage, keeping the newest relevant records."""
    return deque(maxlen=MAX_MOTION_TRACE_RECORDS)


def append_motion_record(records, direction, message, monotonic_s, *, wall_time=None):
    """Store a decoded message and both clocks without mutating its payload."""
    if direction not in ("rx", "tx") or not isinstance(message, dict):
        raise ValueError("trace direction and message are invalid")
    msg_id = message.get("msg_id")
    if msg_id not in (MOTION_TRACE_RX_IDS if direction == "rx" else MOTION_TRACE_TX_IDS):
        return False
    if type(monotonic_s) not in (int, float):
        raise ValueError("trace monotonic timestamp must be numeric")
    timestamp = wall_time or datetime.now(timezone.utc).isoformat()
    records.append({
        "direction": direction,
        "host_utc": timestamp,
        "host_monotonic_s": float(monotonic_s),
        "msg_id": msg_id,
        "seq": message.get("seq"),
        "data": deepcopy(message.get("data", {})),
    })
    return True


def write_motion_trace(path, records):
    """Write the bounded decoded TMTC trace as JSON Lines; return row count."""
    destination = Path(path)
    destination.parent.mkdir(parents=True, exist_ok=True)
    count = 0
    with destination.open("w", encoding="utf-8", newline="\n") as stream:
        for record in records:
            stream.write(json.dumps(record, separators=(",", ":"), allow_nan=True))
            stream.write("\n")
            count += 1
    return count
