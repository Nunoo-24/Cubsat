#!/usr/bin/env python3
"""Decode a saved passive Cube-demo WebSocket capture into owner-only reports.

This program is offline: it never opens a socket or sends a command.
"""
from __future__ import annotations

import argparse
import base64
import csv
from collections import Counter
from datetime import datetime, timezone
import hashlib
import json
import os
from pathlib import Path
from typing import Any

from cubo_demo_observer import _decode_telem


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def exclusive_text(path: Path):
    path.parent.mkdir(parents=True, exist_ok=True, mode=0o700)
    fd = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
    os.chmod(path, 0o600)
    return os.fdopen(fd, "w", encoding="utf-8", newline="")


def flatten(data: dict[str, Any]) -> dict[str, Any]:
    row: dict[str, Any] = {
        "cube_sequence": data["sequence"],
        "firmware_uptime_ms": data["firmware_uptime_ms"],
        "attitude_quaternion_wxyz": json.dumps(data["attitude_quaternion_wxyz"]),
        "gyro_rad_s": json.dumps(data["gyro_rad_s"]),
        "accel_m_s2": json.dumps(data["accel_m_s2"]),
        "mag_uT": json.dumps(data["mag_uT"]),
        "estimated_wheel_rpm_xyz": json.dumps(data["estimated_wheel_rpm"]),
        "command_values_xyz": json.dumps(data["wheel_command_values"]),
        "battery_voltage_v": data["battery_voltage_v"],
        "battery_voltage_raw_v": data["battery_voltage_raw_v"],
        "battery_percent": data["battery_percent"],
        "battery_limit_v": data["battery_limit_v"],
        "internal_mode": data["internal_mode"],
        "link_mode": data["link_mode"],
        "wheel_mode_raw": data["wheel_mode_raw"],
        "flags": data["flags"],
        "low_battery_flag": data["low_battery_flag"],
        "can_tx": data["can_tx"],
        "can_rx": data["can_rx"],
        "can_drop": data["can_drop"],
    }
    for wheel in data["wheels"]:
        axis = wheel["axis_slot"].lower()
        for key in ("requested_rpm", "requested_torque_nm", "measured_rpm", "position_rev",
                    "torque_nm", "bus_voltage_v", "q_current_a", "temperature_c",
                    "fault", "controller_mode", "requested_mode"):
            row[f"{axis}_{key}"] = wheel[key]
    return row


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--capture", required=True, type=Path,
                        help="raw JSONL written by cubo_demo_observer.py")
    parser.add_argument("--output-prefix", required=True, type=Path,
                        help="new prefix; output files are never overwritten")
    args = parser.parse_args()
    raw_rows = [json.loads(line) for line in args.capture.read_text(encoding="utf-8").splitlines()
                if line.strip()]

    telemetry: list[tuple[str, int, dict[str, Any]]] = []
    ack_rows = []
    for row in raw_rows:
        if row.get("event") != "server_message":
            continue
        if row.get("decoded_ack"):
            ack_rows.append({"utc": row["utc"], **row["decoded_ack"]})
        if row.get("prefix_ascii") == "CBTM":
            data = _decode_telem(base64.b64decode(row["payload_b64"], validate=True))
            telemetry.append((row["utc"], int(row["monotonic_ns"]), data))

    telem_path = Path(str(args.output_prefix) + "-telemetry.csv")
    ack_path = Path(str(args.output_prefix) + "-acks.csv")
    summary_path = Path(str(args.output_prefix) + "-summary.json")
    flat_rows = [{"utc": stamp, "monotonic_ns": mono, **flatten(data)}
                 for stamp, mono, data in telemetry]
    if flat_rows:
        with exclusive_text(telem_path) as stream:
            writer = csv.DictWriter(stream, fieldnames=list(flat_rows[0]))
            writer.writeheader()
            writer.writerows(flat_rows)
    else:
        with exclusive_text(telem_path) as stream:
            stream.write("utc,monotonic_ns\n")
    with exclusive_text(ack_path) as stream:
        writer = csv.DictWriter(stream, fieldnames=["utc", "command_id", "sequence", "status"])
        writer.writeheader()
        writer.writerows(ack_rows)

    command_counts = Counter((int(a["command_id"]), int(a["status"])) for a in ack_rows)
    axes: dict[str, Any] = {}
    for index, axis in enumerate("XYZ"):
        wheels = [data["wheels"][index] for _, _, data in telemetry]
        axes[axis] = {
            "target_rpm_values": sorted({round(float(w["requested_rpm"] or 0.0), 3) for w in wheels}),
            "measured_rpm_min": min((w["measured_rpm"] for w in wheels), default=None),
            "measured_rpm_max": max((w["measured_rpm"] for w in wheels), default=None),
            "max_abs_q_current_a": max((abs(w["q_current_a"]) for w in wheels), default=None),
            "bus_voltage_min_v": min((w["bus_voltage_v"] for w in wheels), default=None),
            "bus_voltage_max_v": max((w["bus_voltage_v"] for w in wheels), default=None),
            "controller_modes": sorted({w["controller_mode"] for w in wheels}),
            "faults": sorted({w["fault"] for w in wheels}),
        }

    segments = []
    previous = None
    current: list[tuple[str, int, dict[str, Any]]] = []
    def finish_segment() -> None:
        if not current or previous is None or not any(abs(float(v)) > 0.1 for v in previous):
            return
        segments.append({
            "start_utc": current[0][0], "end_utc": current[-1][0],
            "target_rpm_xyz": list(previous), "telemetry_frames": len(current),
            "measured_rpm_min_xyz": [min(x[2]["wheels"][i]["measured_rpm"] for x in current)
                                     for i in range(3)],
            "measured_rpm_max_xyz": [max(x[2]["wheels"][i]["measured_rpm"] for x in current)
                                     for i in range(3)],
        })
    for stamp, mono, data in telemetry:
        target = tuple(round(float(w["requested_rpm"] or 0.0), 3) for w in data["wheels"])
        if target != previous:
            finish_segment()
            previous = target
            current = []
        current.append((stamp, mono, data))
    finish_segment()

    battery_values = [data["battery_voltage_v"] for _, _, data in telemetry]
    summary = {
        "format": "cubo-demo-capture-report-v1",
        "created_at_utc": datetime.now(timezone.utc).isoformat(),
        "capture_path": str(args.capture),
        "capture_sha256": sha256(args.capture),
        "capture_bytes": args.capture.stat().st_size,
        "capture_start_utc": next((row["utc"] for row in raw_rows if row.get("event") == "capture_start"), None),
        "capture_end_utc": next((row["utc"] for row in reversed(raw_rows) if row.get("event") == "capture_end"), None),
        "server_messages": sum(row.get("event") == "server_message" for row in raw_rows),
        "cbtm_records": len(telemetry), "ack_records": len(ack_rows),
        "ack_counts_by_command_id_and_status": [
            {"command_id": command, "status": status, "count": count}
            for (command, status), count in sorted(command_counts.items())],
        "battery_voltage_range_v": [min(battery_values), max(battery_values)] if battery_values else None,
        "axes": axes,
        "nonzero_target_segments": segments,
        "decoded_telemetry_csv": str(telem_path),
        "acknowledgements_csv": str(ack_path),
        "scope": "decoded browser-visible Cube telemetry and ACKs; no firmware-internal CAN visibility",
    }
    with exclusive_text(summary_path) as stream:
        json.dump(summary, stream, indent=2)
        stream.write("\n")
    print(f"CBTM records: {len(telemetry)}; ACK records: {len(ack_rows)}; nonzero segments: {len(segments)}")
    print(f"telemetry CSV: {telem_path}\nACK CSV: {ack_path}\nsummary: {summary_path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
