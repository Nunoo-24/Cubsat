"""Shared, receive-age-aware model for both motor display locations."""

import math
from dataclasses import dataclass

MAX_FRESH_AGE_S = 0.5
WHEEL_AXES = ("X", "Y", "Z")  # operator-confirmed by individual hand-turn telemetry


@dataclass(frozen=True)
class MotorRow:
    wheel: int
    axis: str | None
    node: int | None
    bus: int | None
    can_health: str | None
    source: str | None
    rpm: float | None
    rad_s: float | None
    current_a: float | None
    torque_nm: float | None
    voltage_v: float | None
    board_temperature_c: float | None
    motor_temperature_c: float | None
    firmware_version: int | None
    mode: int | None
    fault: int | None
    availability: str
    age_s: float | None
    diagnostics_age_s: float | None


class MotorTelemetryModel:
    def __init__(self):
        self.max_fresh_age_s = MAX_FRESH_AGE_S
        self.clear()

    def clear(self):
        self.connected = False
        self.session_id = None
        self.speed = self.diagnostics = None
        self.speed_rx = self.diagnostics_rx = None
        self.sample_timestamps = (None, None, None)
        self.sample_received = (None, None, None)
        self.last_valid_speeds = (None, None, None)
        self.diagnostic_sample_timestamps = (None, None, None)
        self.diagnostic_sample_received = (None, None, None)

    def set_connection(self, connected, session_id):
        if not connected or session_id != self.session_id or not self.connected:
            self.clear()
        self.connected = bool(connected)
        self.session_id = session_id if connected else None

    def update_speeds(self, data, received_monotonic_s):
        if not self.connected:
            return
        timestamps = data["sample_timestamp_us"]
        if self.speed is not None:
            if data["timestamp_us"] < self.speed["timestamp_us"]:
                return
            if any(old is not None and new is not None and new < old
                   for old, new in zip(self.sample_timestamps, timestamps)):
                return
            if any(new is not None and new == old and
                   self.speed["valid"][i] and data["valid"][i] and
                   data["relative_rad_s"][i] != self.speed["relative_rad_s"][i]
                   for i, (old, new) in enumerate(zip(self.sample_timestamps, timestamps))):
                return
        previous_received = self.sample_received
        self.sample_received = tuple(received_monotonic_s if valid and
                                     (old is None or new > old) else prior
                                     for valid, new, old, prior in zip(
                                         data["valid"], timestamps, self.sample_timestamps, previous_received))
        self.last_valid_speeds = tuple(
            data["relative_rad_s"][i] if data["valid"][i] else self.last_valid_speeds[i]
            for i in range(3))
        self.speed, self.speed_rx = data, received_monotonic_s
        self.sample_timestamps = tuple(new if new is not None else old
                                       for old, new in zip(self.sample_timestamps, timestamps))

    def update_diagnostics(self, data, received_monotonic_s):
        if not self.connected or (self.diagnostics is not None and
                                  data["timestamp_us"] < self.diagnostics["timestamp_us"]):
            return
        old_timestamps = self.diagnostic_sample_timestamps
        old_received = self.diagnostic_sample_received
        self.diagnostic_sample_received = tuple(
            received_monotonic_s if valid and (old is None or stamp > old) else prior
            for valid, stamp, old, prior in zip(data["controller_valid"],
                                                data["sample_timestamp_us"], old_timestamps, old_received))
        self.diagnostic_sample_timestamps = tuple(
            stamp if stamp is not None and (old is None or stamp > old) else old
            for stamp, old in zip(data["sample_timestamp_us"], old_timestamps))
        self.diagnostics, self.diagnostics_rx = data, received_monotonic_s

    def rows(self, now_monotonic_s):
        rows = []
        for index in range(3):
            speed = self.speed
            has_sample = self.last_valid_speeds[index] is not None and self.sample_timestamps[index] is not None
            age = None
            if has_sample:
                age = max(0.0, now_monotonic_s - self.sample_received[index]) + (
                    speed["timestamp_us"] - self.sample_timestamps[index]) / 1e6
            fresh = self.connected and has_sample and age <= self.max_fresh_age_s
            diag_stamp = self.diagnostic_sample_timestamps[index]
            diag_received = self.diagnostic_sample_received[index]
            diag_age = (max(0.0, now_monotonic_s - diag_received) +
                        (self.diagnostics["timestamp_us"] - diag_stamp) / 1e6
                        if self.connected and self.diagnostics is not None and
                        diag_stamp is not None and diag_received is not None else None)
            diag_fresh = (diag_age is not None and diag_age <= self.max_fresh_age_s and
                          self.diagnostics["controller_valid"][index])
            # Keep the last actual measurement visible when it ages out, but
            # mark the row STALE and retain its age. Hiding the numeric sample
            # made a sparse CAN reply pattern look like there had never been a
            # motor reading. Consumers must use `availability` before treating
            # this value as live feedback.
            rad_s = self.last_valid_speeds[index] if has_sample else None
            diag = self.diagnostics if diag_fresh else None
            rows.append(MotorRow(index + 1, WHEEL_AXES[index], None, None, None,
                                 speed["source"] if speed else None,
                                 rad_s * 60 / (2 * math.pi) if rad_s is not None else None,
                                 rad_s,
                                 diag["measured_q_current_a"][index] if diag else None,
                                 diag["output_torque_nm"][index] if diag else None,
                                 diag["input_voltage_v"][index] if diag else None,
                                 diag["board_temperature_c"][index] if diag else None,
                                 diag["motor_temperature_c"][index] if diag else None,
                                 diag.get("firmware_version", (None, None, None))[index] if diag else None,
                                 diag["mode"][index] if diag else None,
                                 diag["fault"][index] if diag else None,
                                 "DISCONNECTED" if not self.connected else
                                 "NO DATA" if not has_sample else "STALE" if not fresh else
                                 "SIMULATED" if speed["source"] == "SIMULATED" else "LIVE",
                                 age, diag_age))
        return tuple(rows)
