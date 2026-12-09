"""Bounded target-versus-measured histories for the three commissioning wheels."""

from collections import deque
import math

MAX_RPM = 3000.0
WINDOW_S = 20.0
MAX_POINTS = 600
MAX_FRESH_AGE_S = 0.5


class WheelRpmPlotModel:
    """Stores targets only after ACK and measured RPM only from valid telemetry."""

    def __init__(self):
        self.max_fresh_age_s = MAX_FRESH_AGE_S
        self.clear()

    def clear(self):
        self.target = [None, None, None]
        self.target_history = [deque(maxlen=MAX_POINTS) for _ in range(3)]
        self.measured_history = [deque(maxlen=MAX_POINTS) for _ in range(3)]
        self.last_wire_timestamp_us = None
        self.last_sample_timestamps = [None, None, None]
        self.last_measured_rx = [None, None, None]

    def acknowledge_target(self, wheel_index, rpm, rx_s):
        if type(wheel_index) is not int or wheel_index not in (1, 2, 3):
            return False
        if type(rpm) not in (int, float) or not math.isfinite(rpm) or abs(rpm) > MAX_RPM:
            return False
        i = wheel_index - 1
        self.target[i] = float(rpm)
        self.target_history[i].append((float(rx_s), float(rpm)))
        self._trim(float(rx_s))
        return True

    def update_measured(self, data, rx_s):
        stamp = data.get("timestamp_us")
        samples = data.get("sample_timestamp_us")
        speeds = data.get("relative_rad_s")
        valid = data.get("valid")
        if (type(stamp) is not int or stamp < 0 or self.last_wire_timestamp_us is not None
                and stamp < self.last_wire_timestamp_us or not all(isinstance(v, (list, tuple)) and len(v) == 3
                    for v in (samples, speeds, valid))):
            return False
        if any(type(ok) is not bool for ok in valid):
            return False
        # A stale/repeated sample cannot advance the plotted trace. Invalid slots
        # are gaps; they are never converted to an invented zero.
        for i in range(3):
            sample = samples[i]
            speed = speeds[i]
            if not valid[i] or sample is None:
                continue
            if type(sample) is not int or sample <= 0 or not isinstance(speed, (int, float)) or not math.isfinite(speed):
                continue
            old = self.last_sample_timestamps[i]
            if old is not None and sample <= old:
                continue
            rpm = float(speed) * 60.0 / (2.0 * math.pi)
            if not math.isfinite(rpm):
                continue
            self.last_sample_timestamps[i] = sample
            self.last_measured_rx[i] = float(rx_s)
            self.measured_history[i].append((float(rx_s), rpm))
        self.last_wire_timestamp_us = stamp if self.last_wire_timestamp_us is None else max(stamp, self.last_wire_timestamp_us)
        self._trim(float(rx_s))
        return True

    def measured_is_fresh(self, wheel_index, now_s):
        if type(wheel_index) is not int or wheel_index not in (1, 2, 3):
            return False
        received = self.last_measured_rx[wheel_index - 1]
        return received is not None and 0 <= float(now_s) - received <= self.max_fresh_age_s

    def _trim(self, now_s):
        cutoff = now_s - WINDOW_S
        for series in (*self.target_history, *self.measured_history):
            while series and series[0][0] < cutoff:
                series.popleft()
