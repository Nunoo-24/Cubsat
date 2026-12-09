"""Build a decoded record and target/measured plot from a passive Cube demo capture.

This tool reads a JSONL file written by cubo_demo_observer.py. It never opens a
socket or sends a command. Outputs are created exclusively with mode 0600.
"""
from __future__ import annotations

import argparse
import csv
from datetime import datetime, timezone
import hashlib
import json
import os
from pathlib import Path
import statistics


def epoch(value: str) -> float:
    return datetime.fromisoformat(value).timestamp()


def sha256(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            h.update(chunk)
    return h.hexdigest()


def create_exclusive(path: Path, data: str) -> None:
    fd = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
    with os.fdopen(fd, "w", encoding="utf-8", newline="") as stream:
        stream.write(data)
    os.chmod(path, 0o600)


def read_capture(path: Path) -> tuple[list[dict], list[dict]]:
    rows = [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines()]
    messages = [row for row in rows if row.get("event") == "server_message"]
    telemetry = [row for row in messages if row.get("prefix_ascii") == "CBTM"
                 and isinstance(row.get("decoded_cbtm"), dict)]
    if not telemetry:
        raise ValueError("capture has no decoded CBTM records")
    return rows, messages


def build(args: argparse.Namespace) -> dict:
    raw = args.capture.expanduser().resolve()
    rows, messages = read_capture(raw)
    axis_index = "XYZ".index(args.axis)
    cb = [row for row in messages if row.get("prefix_ascii") == "CBTM"
          and isinstance(row.get("decoded_cbtm"), dict)]
    records = [row["decoded_cbtm"] for row in cb]
    times = [epoch(row["utc"]) for row in cb]
    # The observer's wall-clock stamps have millisecond resolution; distinct
    # CBTM frames can legitimately receive the same formatted timestamp.
    if any(b < a for a, b in zip(times, times[1:])):
        raise ValueError("CBTM timestamps are out of order")
    set_time = epoch(args.set_utc)
    stop_time = epoch(args.stop_utc)
    if stop_time <= set_time:
        raise ValueError("STOP time must follow the setpoint time")

    fields = ["utc", "sequence", "uptime_ms", "battery_voltage_v", "battery_percent",
              "can_tx", "can_rx", "can_drop"]
    for axis in "XYZ":
        fields.extend([f"{axis}_requested_mode", f"{axis}_target_rpm",
                       f"{axis}_target_torque_nm", f"{axis}_measured_rpm",
                       f"{axis}_torque_nm", f"{axis}_bus_voltage_v",
                       f"{axis}_q_current_a", f"{axis}_temperature_c",
                       f"{axis}_fault", f"{axis}_controller_mode"])
    output_base = raw.with_name(raw.stem + "-decoded")
    # Avoid Path.with_suffix here: names like "step-0.5s" make it treat
    # the decimal part as a suffix and silently truncate the output name.
    csv_path = Path(str(output_base) + ".csv")
    csv_fd = os.open(csv_path, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
    with os.fdopen(csv_fd, "w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        for row in cb:
            data = row["decoded_cbtm"]
            flat = {"utc": row["utc"], "sequence": data["sequence"],
                    "uptime_ms": data["firmware_uptime_ms"],
                    "battery_voltage_v": data["battery_voltage_v"],
                    "battery_percent": data["battery_percent"],
                    "can_tx": data["can_tx"], "can_rx": data["can_rx"],
                    "can_drop": data["can_drop"]}
            for index, axis in enumerate("XYZ"):
                wheel = data["wheels"][index]
                flat.update({f"{axis}_requested_mode": wheel["requested_mode"],
                             f"{axis}_target_rpm": wheel["requested_rpm"],
                             f"{axis}_target_torque_nm": wheel["requested_torque_nm"],
                             f"{axis}_measured_rpm": wheel["measured_rpm"],
                             f"{axis}_torque_nm": wheel["torque_nm"],
                             f"{axis}_bus_voltage_v": wheel["bus_voltage_v"],
                             f"{axis}_q_current_a": wheel["q_current_a"],
                             f"{axis}_temperature_c": wheel["temperature_c"],
                             f"{axis}_fault": wheel["fault"],
                             f"{axis}_controller_mode": wheel["controller_mode"]})
            writer.writerow(flat)
    os.chmod(csv_path, 0o600)

    wheels = [data["wheels"][axis_index] for data in records]
    target_tolerance = max(1e-3, abs(args.target_rpm) * 1e-6)
    target_samples = [(time, wheel) for time, wheel in zip(times, wheels)
                      if wheel["requested_rpm"] is not None and
                      abs(wheel["requested_rpm"] - args.target_rpm) < target_tolerance]
    if not target_samples:
        raise ValueError("capture contains no selected-axis samples at requested target")
    first_target = target_samples[0][0]
    stop_samples = [(time, wheel) for time, wheel in zip(times, wheels) if time >= stop_time]
    first_under_2 = next(((time, wheel) for time, wheel in stop_samples
                          if abs(wheel["measured_rpm"]) < 2.0), None)
    settled_to_end = bool(first_under_2 and all(
        abs(wheel["measured_rpm"]) < 2.0 for time, wheel in stop_samples
        if time >= first_under_2[0]))
    last_over_2 = next(((time, wheel) for time, wheel in reversed(stop_samples)
                        if abs(wheel["measured_rpm"]) >= 2.0), None)
    final_under_2 = next(((time, wheel) for time, wheel in stop_samples
                          if last_over_2 is None or time > last_over_2[0]), None)
    final_under_2_dwell_s = (times[-1] - final_under_2[0]) if final_under_2 else 0.0
    acknowledgements = []
    for row in messages:
        ack = row.get("decoded_ack")
        if row.get("prefix_ascii") == "CBA1" and ack:
            acknowledgements.append({"utc": row["utc"], **ack})
    selected_command_acks = [ack for ack in acknowledgements
                             if ack["command_id"] in (2, 5, 8, 17)]
    gaps = [b - a for a, b in zip(times, times[1:])]
    battery = [data["battery_voltage_v"] for data in records]
    peak, peak_time = max((wheel["measured_rpm"], time)
                          for time, wheel in target_samples)
    post_stop_peak = max(((wheel["measured_rpm"], time)
                          for time, wheel in zip(times, wheels) if time >= stop_time),
                         default=(None, None))
    threshold = abs(args.target_rpm) * 0.9
    at_90 = next(((time, wheel) for time, wheel in target_samples
                  if abs(wheel["measured_rpm"]) >= threshold), None)
    all_axis_ranges = {}
    for index, axis in enumerate("XYZ"):
        values = [data["wheels"][index]["measured_rpm"] for data in records]
        all_axis_ranges[axis] = [min(values), max(values)]
    summary = {
        "axis": args.axis, "target_rpm": args.target_rpm,
        "duration_request_s": (stop_time - set_time),
        "setpoint_ui_event_utc": args.set_utc, "stop_ui_event_utc": args.stop_utc,
        "physical_observation": args.physical_observation,
        "capture_start_utc": rows[0].get("utc"), "capture_end_utc": rows[-1].get("utc"),
        "raw_capture": raw.name, "raw_sha256": sha256(raw),
        "CBTM_records": len(cb), "CBTM_rate_hz": len(cb)/(times[-1]-times[0]),
        "CBTM_max_gap_s": max(gaps) if gaps else None,
        "measured_rpm_ranges_all_axes": all_axis_ranges,
        "target_values_selected_axis": sorted({wheel["requested_rpm"] for wheel in wheels
                                                if wheel["requested_rpm"] is not None}),
        "selected_axis_peak_measured_rpm_during_target": peak,
        "selected_axis_peak_time_utc": datetime.fromtimestamp(peak_time, timezone.utc).isoformat(),
        "selected_axis_peak_measured_rpm_after_STOP": post_stop_peak[0],
        "selected_axis_peak_after_STOP_utc": (datetime.fromtimestamp(post_stop_peak[1], timezone.utc).isoformat()
                                                if post_stop_peak[1] is not None else None),
        "time_to_90pct_from_first_target_telemetry_ms":
            (1000 * (at_90[0] - first_target)) if at_90 else None,
        "first_measured_below_2rpm_after_STOP_ms":
            (1000 * (first_under_2[0] - stop_time)) if first_under_2 else None,
        "remained_below_2rpm_from_first_crossing_to_capture_end": settled_to_end,
        "last_sample_at_or_above_2rpm_after_STOP_utc":
            (datetime.fromtimestamp(last_over_2[0], timezone.utc).isoformat()
             if last_over_2 else None),
        "final_continuous_below_2rpm_started_after_STOP_ms":
            (1000 * (final_under_2[0] - stop_time)) if final_under_2 else None,
        "final_below_2rpm_dwell_to_capture_end_s": final_under_2_dwell_s,
        "final_below_2rpm_dwell_at_least_1s": final_under_2_dwell_s >= 1.0,
        "selected_axis_modes": sorted({wheel["controller_mode"] for wheel in wheels}),
        "selected_axis_faults": sorted({wheel["fault"] for wheel in wheels}),
        "selected_axis_q_current_range_a":
            [min(wheel["q_current_a"] for wheel in wheels),
             max(wheel["q_current_a"] for wheel in wheels)],
        "battery_voltage_range_v": [min(battery), max(battery)],
        "can_drop_delta": records[-1]["can_drop"] - records[0]["can_drop"],
        "can_tx_delta": records[-1]["can_tx"] - records[0]["can_tx"],
        "can_rx_delta": records[-1]["can_rx"] - records[0]["can_rx"],
        "command_acknowledgements": selected_command_acks,
        "all_control_ack_status_zero": all(ack["status"] == 0 for ack in selected_command_acks),
        "decoded_csv": csv_path.name, "decoded_csv_sha256": sha256(csv_path),
        "no_interpolation": True,
        "timing_limit": "CBTM is sampled at about 25 Hz; timestamps include telemetry transport delay.",
    }

    # Lightweight, dependency-free SVG chart cropped around the command/stop.
    left, right, panel_h, top, gap = 90, 930, 180, 70, 38
    t_min, t_max = set_time - 0.15, stop_time + 2.0
    parts = ['<svg xmlns="http://www.w3.org/2000/svg" width="1050" height="760" viewBox="0 0 1050 760">',
             '<rect width="100%" height="100%" fill="white"/>',
             '<style>text{font-family:Arial,sans-serif;fill:#222}.small{font-size:12px}.title{font-size:18px;font-weight:bold}.grid{stroke:#ddd}.axis{stroke:#444}</style>',
             f'<text x="45" y="30" class="title">{args.axis}: {args.target_rpm:g} RPM request, STOP and coast-down</text>',
             '<text x="45" y="50" class="small">Target and controller-measured RPM from CBTM; no interpolation.</text>']
    for index, axis in enumerate("XYZ"):
        y0 = top + index * (panel_h + gap)
        values = [data["wheels"][index]["measured_rpm"] for time, data in zip(times, records)
                  if t_min <= time <= t_max]
        bound = max(20.0, abs(args.target_rpm) * 0.05, max((abs(v) for v in values), default=0.0))
        if axis == args.axis:
            ymin, ymax = min(-20.0, -bound), max(args.target_rpm * 1.08, bound)
        else:
            ymin, ymax = -bound, bound
        parts.append(f'<text x="20" y="{y0+16}" font-weight="bold">{axis} RPM</text>')
        for value in (ymin, 0.0, ymax):
            y = y0 + panel_h - (value - ymin) / (ymax - ymin) * panel_h
            parts.append(f'<line x1="{left}" y1="{y:.1f}" x2="{right}" y2="{y:.1f}" class="grid"/>')
            parts.append(f'<text x="{left-10}" y="{y+4:.1f}" text-anchor="end" class="small">{value:.0f}</text>')
        points = {"target": [], "measured": []}
        for time, data in zip(times, records):
            if not t_min <= time <= t_max:
                continue
            wheel = data["wheels"][index]
            x = left + (time - t_min) / (t_max - t_min) * (right - left)
            for name, value in (("target", wheel["requested_rpm"] or 0.0),
                                ("measured", wheel["measured_rpm"])):
                y = y0 + panel_h - (value - ymin) / (ymax - ymin) * panel_h
                points[name].append(f"{x:.1f},{y:.1f}")
        for name, color, width in (("target", "#d95f02", 2), ("measured", "#1b75bc", 1.5)):
            if points[name]:
                parts.append(f'<polyline points="{" ".join(points[name])}" fill="none" stroke="{color}" stroke-width="{width}"/>')
        for time, color, label in ((set_time, "#d95f02", "set"), (stop_time, "#666", "STOP")):
            x = left + (time - t_min) / (t_max - t_min) * (right - left)
            parts.append(f'<line x1="{x:.1f}" y1="{y0}" x2="{x:.1f}" y2="{y0+panel_h}" stroke="{color}" stroke-dasharray="4,4"/><text x="{x+3:.1f}" y="{y0+13}" class="small">{label}</text>')
        parts.append(f'<line x1="{left}" y1="{y0+panel_h}" x2="{right}" y2="{y0+panel_h}" class="axis"/>')
    parts.extend(['<line x1="640" y1="742" x2="670" y2="742" stroke="#d95f02" stroke-width="2"/><text x="678" y="746" class="small">target RPM</text>',
                   '<line x1="795" y1="742" x2="825" y2="742" stroke="#1b75bc" stroke-width="2"/><text x="833" y="746" class="small">measured RPM</text>', '</svg>'])
    svg_path = Path(str(output_base) + ".svg")
    create_exclusive(svg_path, "\n".join(parts) + "\n")
    summary["plot_svg"] = svg_path.name
    summary["plot_svg_sha256"] = sha256(svg_path)
    summary_path = output_base.with_name(output_base.name + "-summary.json")
    create_exclusive(summary_path, json.dumps(summary, indent=2) + "\n")
    return {"csv": str(csv_path), "plot": str(svg_path), "summary": str(summary_path),
            "summary_data": summary}


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--capture", required=True, type=Path)
    parser.add_argument("--axis", required=True, choices="XYZ")
    parser.add_argument("--target-rpm", required=True, type=float)
    parser.add_argument("--set-utc", required=True, help="UTC ISO timestamp of UI setpoint action")
    parser.add_argument("--stop-utc", required=True, help="UTC ISO timestamp of UI STOP action")
    parser.add_argument("--physical-observation", default="pending operator report")
    args = parser.parse_args()
    result = build(args)
    summary = result.pop("summary_data")
    for key, path in result.items():
        print(f"{key}: {path}")
    print(json.dumps({key: summary[key] for key in (
        "axis", "target_rpm", "duration_request_s", "selected_axis_peak_measured_rpm_during_target",
        "first_measured_below_2rpm_after_STOP_ms", "remained_below_2rpm_from_first_crossing_to_capture_end",
        "selected_axis_faults", "can_drop_delta", "all_control_ack_status_zero")}, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
