#!/usr/bin/env python3
"""Summarize a Ground Station raw sensor trace captured with the Cube stationary.

Reports gyro bias/noise and gyro-only integration drift. The drift calculation
does not apply accelerometer, magnetometer, camera, or any attitude correction.
"""
from __future__ import annotations

import argparse
import csv
import math
import statistics
import sys
from pathlib import Path


def _calibration_helpers():
    """Load Ground Station estimation helpers after bootstrapping the repo path."""
    project_root = str(Path(__file__).resolve().parents[1])
    if project_root not in sys.path:
        sys.path.insert(0, project_root)
    from Ground_Station.ground_station.features.calibration.virtual_cube_calibration import (
        AttitudeTracker, CalibrationError, estimate_attitude,
        magnetic_reference_from_initial_pose,
    )
    return AttitudeTracker, CalibrationError, estimate_attitude, magnetic_reference_from_initial_pose


def _percentile(values, fraction):
    ordered = sorted(values)
    if not ordered:
        return math.nan
    index = (len(ordered) - 1) * fraction
    low = int(index)
    high = min(low + 1, len(ordered) - 1)
    return ordered[low] + (ordered[high] - ordered[low]) * (index - low)


def _records(path, sensor):
    result = []
    with Path(path).open(newline="", encoding="utf-8") as stream:
        for row in csv.DictReader(stream):
            if row.get("sensor") != sensor:
                continue
            try:
                timestamp = int(row["timestamp_us"])
                if sensor == "IMU":
                    values = tuple(float(row[f"gyro_{axis}_rad_s"]) for axis in "xyz")
                    accel = tuple(float(row[f"accel_{axis}_m_s2"]) for axis in "xyz")
                    result.append((timestamp, values, accel))
                else:
                    values = tuple(float(row[f"mag_{axis}_T"]) for axis in "xyz")
                    result.append((timestamp, values))
            except (KeyError, TypeError, ValueError):
                continue
    return sorted(result, key=lambda sample: sample[0])


def _allan_deviation(values, sample_period_s, tau_s):
    cluster = max(1, round(tau_s / sample_period_s))
    means = [statistics.fmean(values[i:i + cluster])
             for i in range(0, len(values) - cluster + 1, cluster)]
    if len(means) < 2:
        return math.nan
    return math.sqrt(0.5 * statistics.fmean((b - a) ** 2
                                             for a, b in zip(means, means[1:])))


def _qmul(a, b):
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return (aw*bw-ax*bx-ay*by-az*bz,
            aw*bx+ax*bw+ay*bz-az*by,
            aw*by-ax*bz+ay*bw+az*bx,
            aw*bz+ax*by-ay*bx+az*bw)


def _integrate_rotation(samples, bias):
    q = (1.0, 0.0, 0.0, 0.0)
    max_deg = 0.0
    integrated_s = 0.0
    for (t0, rate0, _), (t1, rate1, _) in zip(samples, samples[1:]):
        dt = (t1 - t0) * 1e-6
        if dt <= 0 or dt > 0.25:
            continue
        rate = tuple((rate0[i] + rate1[i]) * 0.5 - bias[i] for i in range(3))
        magnitude = math.sqrt(sum(value * value for value in rate))
        angle = magnitude * dt
        if magnitude > 1e-15:
            scale = math.sin(angle / 2.0) / magnitude
            dq = (math.cos(angle / 2.0), *(scale * value for value in rate))
            q = _qmul(q, dq)
            norm = math.sqrt(sum(value * value for value in q))
            q = tuple(value / norm for value in q)
        integrated_s += dt
        max_deg = max(max_deg, math.degrees(2.0 * math.acos(min(1.0, abs(q[0])))))
    final_deg = math.degrees(2.0 * math.acos(min(1.0, abs(q[0]))))
    return integrated_s, final_deg, max_deg


def _triad_stationary_deviation(imu, mag):
    """Return relative instantaneous TRIAD angle spread where MAG is time-near.

    An identity mounting matrix is used because its actual calibrated value is
    not embedded in a raw trace. Relative 3-D angle magnitude is invariant to a
    fixed sensor mounting rotation; axis-wise Euler errors are not reported.
    """
    if not mag:
        return None
    identity = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
    paired = []
    for sample in imu:
        nearest = min(mag, key=lambda item: abs(item[0] - sample[0]))
        if abs(nearest[0] - sample[0]) <= 20_000:
            paired.append((sample, nearest))
    if len(paired) < 3:
        return None
    _, CalibrationError, estimate_attitude, magnetic_reference_from_initial_pose = _calibration_helpers()
    try:
        first_imu, first_mag = paired[0]
        reference = magnetic_reference_from_initial_pose(first_imu[2], first_mag[1])
        initial = estimate_attitude(first_imu[2], first_mag[1], identity, reference)
        inverse_initial = (initial[0], -initial[1], -initial[2], -initial[3])
        angles = []
        for inertial, magnetic in paired:
            q = estimate_attitude(inertial[2], magnetic[1], identity, reference)
            relative = _qmul(q, inverse_initial)
            angles.append(math.degrees(2 * math.acos(min(1.0, abs(relative[0])))))
    except CalibrationError:
        return None
    return angles


def _tracker_stationary_deviation(imu, mag, bias):
    """Replay the Ground Station gyro+TRIAD tracker with measured static bias."""
    if not mag:
        return None
    AttitudeTracker, CalibrationError, estimate_attitude, magnetic_reference_from_initial_pose = _calibration_helpers()
    identity = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
    nearest_mag = [min(mag, key=lambda item: abs(item[0] - sample[0])) for sample in imu]
    first = next(((sample, field) for sample, field in zip(imu, nearest_mag)
                  if abs(field[0] - sample[0]) <= 20_000), None)
    if first is None:
        return None
    initial_sample, initial_mag = first
    try:
        reference = magnetic_reference_from_initial_pose(initial_sample[2], initial_mag[1])
        initial_q = estimate_attitude(initial_sample[2], initial_mag[1], identity, reference)
        tracker = AttitudeTracker(identity, bias, reference, initial_q, initial_sample[0])
        inverse_initial = (initial_q[0], -initial_q[1], -initial_q[2], -initial_q[3])
        angles = []
        for sample, field in zip(imu, nearest_mag):
            mag_value = field[1] if abs(field[0] - sample[0]) <= 20_000 else None
            q = tracker.update(sample[0], sample[1], sample[2], mag_value)
            relative = _qmul(q, inverse_initial)
            angles.append(math.degrees(2 * math.acos(min(1.0, abs(relative[0])))))
    except CalibrationError:
        return None
    return angles


def analyze(path):
    imu = _records(path, "IMU")
    mag = _records(path, "MAG")
    if len(imu) < 3:
        raise ValueError("trace needs at least three valid IMU samples")
    rates = [sample[1] for sample in imu]
    accel = [sample[2] for sample in imu]
    intervals = [(b[0] - a[0]) * 1e-6 for a, b in zip(imu, imu[1:])
                 if b[0] > a[0]]
    period = statistics.median(intervals)
    duration = (imu[-1][0] - imu[0][0]) * 1e-6
    bias = tuple(statistics.median(axis) for axis in zip(*rates))
    print(f"IMU records: {len(imu)}; duration: {duration:.3f} s; median sample period: {period:.6f} s")
    bias_norm = math.sqrt(sum(value * value for value in bias))
    print(f"Median gyro-bias vector magnitude: {bias_norm:.7f} rad/s; "
          f"constant-rate equivalent over capture: {math.degrees(bias_norm * duration):.3f} deg")
    print("Gyro bias estimate (axis median) and raw spread:")
    for i, axis in enumerate("xyz"):
        raw = [row[i] for row in rates]
        residual = [value - bias[i] for value in raw]
        raw_mean = statistics.fmean(raw)
        sigma = statistics.pstdev(raw)
        p95 = _percentile([abs(value) for value in residual], 0.95)
        drift = math.degrees(raw_mean * duration)
        print(f"  {axis}: mean={raw_mean:+.7f}, median={bias[i]:+.7f} rad/s, "
              f"sigma={sigma:.7f}, residual |rate| p95={p95:.7f} rad/s, "
              f"raw mean-only drift={drift:+.3f} deg")
        allan = [_allan_deviation(raw, period, tau) for tau in (0.1, 0.5, 1.0, 2.0)]
        print("     Allan deviation rad/s at tau 0.1, 0.5, 1, 2 s: " +
              ", ".join("n/a" if not math.isfinite(v) else f"{v:.7g}" for v in allan))
    integrated, final_deg, max_deg = _integrate_rotation(imu, bias)
    print(f"Gyro-only after per-axis median bias removal: integrated {integrated:.3f} s, "
          f"final attitude error={final_deg:.3f} deg, peak error={max_deg:.3f} deg")
    triad = _triad_stationary_deviation(imu, mag)
    if triad is not None:
        print(f"Instant accel+MAG TRIAD relative orientation: {len(triad)} paired samples, "
              f"median={statistics.median(triad):.3f} deg, "
              f"p95={_percentile(triad, 0.95):.3f} deg, peak={max(triad):.3f} deg "
              "(3-D angle only; mounting axis labels unavailable)")
    tracker = _tracker_stationary_deviation(imu, mag, bias)
    if tracker is not None:
        print(f"AttitudeTracker replay using full-trace median bias: median deviation="
              f"{statistics.median(tracker):.3f} deg, p95={_percentile(tracker, 0.95):.3f} deg, "
              f"final={tracker[-1]:.3f} deg, peak={max(tracker):.3f} deg "
              "(offline ideal-bias replay; not the lost GUI calibration bias)")
    norms = [math.sqrt(sum(value * value for value in row)) for row in accel]
    print(f"Accel norm: mean={statistics.fmean(norms):.5f} m/s^2, "
          f"std={statistics.pstdev(norms):.5f} m/s^2 (gravity nominal 9.80665)")
    if mag:
        mag_norm = [math.sqrt(sum(value * value for value in sample[1])) for sample in mag]
        print(f"MAG records: {len(mag)}; norm mean={statistics.fmean(mag_norm):.8g} T, "
              f"std={statistics.pstdev(mag_norm):.8g} T")
    print("Note: gyro-only attitude error ignores magnetometer/accelerometer correction and is not a filter acceptance result.")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trace_csv", help="CSV exported from Ground Station Diagnostics")
    args = parser.parse_args()
    analyze(args.trace_csv)


if __name__ == "__main__":
    main()
