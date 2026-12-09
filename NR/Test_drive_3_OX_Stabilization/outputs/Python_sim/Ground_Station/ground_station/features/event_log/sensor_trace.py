"""Export short raw sensor windows for stationary noise characterization."""
from __future__ import annotations

import csv
from pathlib import Path


TRACE_COLUMNS = (
    "sensor", "timestamp_us", "receive_time_s",
    "gyro_x_rad_s", "gyro_y_rad_s", "gyro_z_rad_s",
    "accel_x_m_s2", "accel_y_m_s2", "accel_z_m_s2",
    "mag_x_T", "mag_y_T", "mag_z_T",
)


def sensor_trace_rows(imu_samples, mag_samples, *, now, window_s=10.0):
    """Merge buffered records from ``(rx, values..., timestamp_us)`` tuples.

    ``receive_time_s`` is monotonic Ground Station time (suitable for sample
    spacing); ``timestamp_us`` is the sensor-provided device timestamp.
    Returned vectors are the original unfiltered SI telemetry values.
    """
    now = float(now)
    window_s = float(window_s)
    if window_s <= 0:
        raise ValueError("window_s must be positive")
    start = now - window_s
    rows = []
    for sample in imu_samples:
        if len(sample) != 4:
            raise ValueError("IMU trace sample must be (receive_time, gyro, accel, timestamp_us)")
        received, gyro, accel, timestamp_us = sample
        if received < start or received > now:
            continue
        rows.append((received, ("IMU", timestamp_us, received, *gyro, *accel, "", "", "")))
    for sample in mag_samples:
        if len(sample) != 3:
            raise ValueError("MAG trace sample must be (receive_time, field, timestamp_us)")
        received, field, timestamp_us = sample
        if received < start or received > now:
            continue
        rows.append((received, ("MAG", timestamp_us, received,
                                "", "", "", "", "", "", *field)))
    rows.sort(key=lambda item: item[0])
    return [row for _, row in rows]


def write_sensor_trace(path, imu_samples, mag_samples, *, now, window_s=10.0):
    """Write a timestamped raw sensor window as CSV; return record count."""
    rows = sensor_trace_rows(imu_samples, mag_samples, now=now, window_s=window_s)
    destination = Path(path)
    destination.parent.mkdir(parents=True, exist_ok=True)
    with destination.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(TRACE_COLUMNS)
        writer.writerows(rows)
    return len(rows)
