#!/usr/bin/env python3
"""Correlate browser-side CBC1 sends with Cube ACKs and CBTM telemetry.

This analysis tool is offline: it opens no sockets and sends no commands.
"""
from __future__ import annotations

import argparse
import base64
import csv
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


def utc(value: str) -> datetime:
    result = datetime.fromisoformat(value.replace("Z", "+00:00"))
    return result if result.tzinfo else result.replace(tzinfo=timezone.utc)


def exclusive_text(path: Path):
    path.parent.mkdir(parents=True, exist_ok=True, mode=0o700)
    fd = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
    os.chmod(path, 0o600)
    return os.fdopen(fd, "w", encoding="utf-8", newline="")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--browser-tx", required=True, type=Path,
                        help="JSON downloaded by cubo_demo_browser_command_probe.js")
    parser.add_argument("--server-log", required=True, type=Path,
                        help="JSONL captured by cubo_demo_observer.py")
    parser.add_argument("--output-prefix", required=True, type=Path,
                        help="new output prefix; existing outputs are never overwritten")
    args = parser.parse_args()

    browser = json.loads(args.browser_tx.read_text(encoding="utf-8"))
    if browser.get("format") != "cubo-demo-browser-command-trace-v1":
        raise SystemExit("unsupported browser trace format")
    server_rows = [json.loads(line) for line in args.server_log.read_text(encoding="utf-8").splitlines()
                   if line.strip()]

    acks: dict[tuple[int, int], dict[str, Any]] = {}
    telemetry: list[tuple[datetime, dict[str, Any]]] = []
    for row in server_rows:
        ack = row.get("decoded_ack")
        if ack:
            acks[(int(ack["command_id"]), int(ack["sequence"]))] = {
                "utc": row["utc"], "status": int(ack["status"]),
            }
        if row.get("event") == "server_message" and row.get("prefix_ascii") == "CBTM":
            payload = base64.b64decode(row["payload_b64"], validate=True)
            telemetry.append((utc(row["utc"]), _decode_telem(payload)))
    telemetry.sort(key=lambda item: item[0])

    command_names = {1: "PING", 2: "SET_MODE", 5: "SET_PWM", 6: "SET_STREAM",
                     8: "STOP", 10: "SET_BATT_LIMIT", 11: "SET_BUZZER",
                     12: "SET_FOCUS", 14: "SET_VISION", 17: "SET_WHEEL_MODES"}
    events = [row for row in browser.get("records", [])
              if row.get("event") == "browser_websocket_tx" and row.get("protocol") == "CBC1"]
    events.sort(key=lambda row: utc(row["utc"]))
    modes = [0, 0, 0]  # 0=velocity, 1=torque per the served UI source.
    merged = []
    for index, event in enumerate(events):
        command_id = int(event["command_id"])
        sequence = int(event["sequence"])
        values = [float(value) for value in event.get("arguments_float32_le", [])]
        if command_id == 17 and len(values) >= 3:
            modes = [int(value) for value in values[:3]]
        ack = acks.get((command_id, sequence))
        when = utc(event["utc"])
        next_time = utc(events[index + 1]["utc"]) if index + 1 < len(events) else None
        sample = next(((sample_time, data) for sample_time, data in telemetry
                       if sample_time >= when and (next_time is None or sample_time < next_time)), None)
        effective = []
        if command_id == 5:
            for axis, value, mode in zip("XYZ", values[:3], modes):
                effective.append({
                    "axis": axis,
                    "mode": "torque" if mode else "velocity",
                    "requested_value": value * (0.5 if mode else 6000.0),
                    "units": "Nm" if mode else "rpm",
                })
        item = {
            "utc": event["utc"], "performance_ms": event.get("performance_ms"),
            "websocket_url": event.get("url"), "command_id": command_id,
            "command_name": event.get("command_name", command_names.get(command_id, "UNKNOWN")),
            "sequence": sequence, "arguments_float32_le": values,
            "payload_hex": event.get("payload_hex"),
            "ack": ack, "effective_ui_targets": effective,
        }
        if sample:
            sample_time, data = sample
            item["first_cbtm_after_command"] = {
                "utc": sample_time.isoformat(), "sequence": data["sequence"],
                "axes": [{"axis": wheel["axis_slot"], "requested_rpm": wheel["requested_rpm"],
                          "measured_rpm": wheel["measured_rpm"], "torque_nm": wheel["torque_nm"],
                          "bus_voltage_v": wheel["bus_voltage_v"], "q_current_a": wheel["q_current_a"],
                          "temperature_c": wheel["temperature_c"], "fault": wheel["fault"],
                          "controller_mode": wheel["controller_mode"]}
                         for wheel in data["wheels"]],
                "battery_voltage_v": data["battery_voltage_v"],
                "can_tx": data["can_tx"], "can_rx": data["can_rx"],
                "can_drop": data["can_drop"],
            }
        merged.append(item)

    out_json = Path(str(args.output_prefix) + ".json")
    out_csv = Path(str(args.output_prefix) + ".csv")
    document = {
        "format": "cubo-demo-correlated-trace-v1",
        "created_at_utc": datetime.now(timezone.utc).isoformat(),
        "browser_trace": {"path": str(args.browser_tx), "sha256": sha256(args.browser_tx)},
        "server_log": {"path": str(args.server_log), "sha256": sha256(args.server_log)},
        "scope": "browser CBC1 sends correlated with CBA1 ACKs and subsequent CBTM; no firmware-internal CAN visibility",
        "commands": merged,
    }
    with exclusive_text(out_json) as stream:
        json.dump(document, stream, indent=2)
        stream.write("\n")
    with exclusive_text(out_csv) as stream:
        fields = ["utc", "command_id", "command_name", "sequence", "arguments_float32_le",
                  "ack_status", "ack_utc", "effective_ui_targets", "telemetry_utc",
                  "telemetry_axes", "payload_hex"]
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        for item in merged:
            sample = item.get("first_cbtm_after_command", {})
            writer.writerow({
                "utc": item["utc"], "command_id": item["command_id"],
                "command_name": item["command_name"], "sequence": item["sequence"],
                "arguments_float32_le": json.dumps(item["arguments_float32_le"]),
                "ack_status": item.get("ack", {}).get("status"),
                "ack_utc": item.get("ack", {}).get("utc"),
                "effective_ui_targets": json.dumps(item["effective_ui_targets"]),
                "telemetry_utc": sample.get("utc"),
                "telemetry_axes": json.dumps(sample.get("axes")),
                "payload_hex": item.get("payload_hex"),
            })
    print(f"commands: {len(merged)}")
    print(f"correlated ACKs: {sum(item['ack'] is not None for item in merged)}")
    print(f"commands with following CBTM: {sum('first_cbtm_after_command' in item for item in merged)}")
    print(f"JSON: {out_json}\nCSV: {out_csv}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
