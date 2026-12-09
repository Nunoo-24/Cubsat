"""Simulator-only fixtures, not replacements for canonical C++ S1 types.

These deliberately fictitious samples exercise the published S1 validity/time
semantics. No physics, estimator, controller, hardware or native S1 call is
claimed. A future C ABI adapter must consume the actual delivered S1 definitions.
"""
import math

from .samples import (
    MAX_INTERNAL_TIME_US, _time_us,
    SimulationSample as FixtureSample, check_sample as check_fixture,
)


class FixtureScenario:
    """Repeatable analytic attitude source; reads never advance/sample state.

    The sine profile is a test signal, not a reaction-wheel plant. A dropout
    interval deliberately exercises attitude suppression and receiver staleness.
    """
    def __init__(self, profile="sine", *, yaw_rad=0.0,
                 amplitude_rad=math.radians(20), period_s=8.0,
                 dropout_start_us=None, dropout_duration_us=0):
        if profile not in {"sine", "static", "unavailable"}:
            raise ValueError("unknown fixture profile")
        for value in (yaw_rad, amplitude_rad, period_s):
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
                raise ValueError("fixture parameters must be finite numbers")
        if not -math.pi <= yaw_rad < math.pi:
            raise ValueError("yaw must be in [-pi, pi)")
        if not 0 <= amplitude_rad < math.pi or period_s < 0.01:
            raise ValueError("amplitude must be in [0, pi); period must be at least 0.01 s")
        _time_us(dropout_duration_us, "dropout_duration_us")
        if dropout_start_us is not None:
            _time_us(dropout_start_us, "dropout_start_us")
            if dropout_start_us + dropout_duration_us > MAX_INTERNAL_TIME_US:
                raise ValueError("dropout interval overflows internal time")
        elif dropout_duration_us:
            raise ValueError("dropout duration needs a start instant")
        self.profile = profile
        self.yaw_rad = yaw_rad
        self.amplitude_rad = amplitude_rad
        self.period_s = period_s
        self.dropout_start_us = dropout_start_us
        self.dropout_duration_us = dropout_duration_us
        self.epoch = -1
        self.reset()

    def reset(self):
        self.epoch += 1
        self.time_us = 0
        self._sample = self._capture()
        return self._sample

    def step(self, dt_us):
        _time_us(dt_us, "dt_us")
        if dt_us == 0 or self.time_us + dt_us > MAX_INTERNAL_TIME_US:
            raise ValueError("step must be positive without timestamp overflow")
        self.time_us += dt_us
        self._sample = self._capture()
        return self._sample

    def snapshot(self):
        return self._sample

    def _capture(self):
        dropped = (self.dropout_start_us is not None and
                   self.dropout_start_us <= self.time_us <
                   self.dropout_start_us + self.dropout_duration_us)
        if self.profile == "unavailable" or dropped:
            return FixtureSample(0.0, 0.0, self.time_us, self.epoch,
                                 validity="Unavailable")
        yaw, rate = self.yaw_rad, 0.0
        if self.profile == "sine":
            omega = 2 * math.pi / self.period_s
            phase = omega * (self.time_us / 1_000_000)
            yaw = self.amplitude_rad * math.sin(phase)
            rate = self.amplitude_rad * omega * math.cos(phase)
        return FixtureSample(yaw, rate, self.time_us, self.epoch)
