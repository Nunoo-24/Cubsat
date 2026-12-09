"""Pure schedule model for a capability-gated sequential three-motor check.

This module never opens a transport or writes to a device. Power starts at 10%
and rises by at most 10 percentage points after each completed physical run.
The device must define this percentage against a configured safe torque ceiling,
verify its channel map, and enforce
its own one-second cutoff and abort behavior before advertising motor-check
capabilities.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

PULSE_SECONDS = 1.0
MOTOR_COUNT = 3
TOTAL_SECONDS = PULSE_SECONDS * MOTOR_COUNT
MAX_INITIAL_POWER_PERCENT = 10.0
MAX_POWER_PERCENT = 50.0
POWER_INCREMENT_PERCENT = 10.0


def max_power_for_next_run(last_completed_percent, device_max_percent):
    """Start at 10%; unlock at most +10 percentage points after each completed run."""
    if isinstance(device_max_percent, bool) or not isinstance(device_max_percent, (int, float)):
        return 0.0
    device_max = float(device_max_percent)
    if not math.isfinite(device_max) or not 1.0 <= device_max <= MAX_POWER_PERCENT:
        return 0.0
    if last_completed_percent is None:
        return min(MAX_INITIAL_POWER_PERCENT, device_max)
    if (isinstance(last_completed_percent, bool) or
            not isinstance(last_completed_percent, (int, float)) or
            not math.isfinite(float(last_completed_percent)) or
            not 1.0 <= float(last_completed_percent) <= device_max):
        return min(MAX_INITIAL_POWER_PERCENT, device_max)
    return min(device_max, float(last_completed_percent) + POWER_INCREMENT_PERCENT)


def device_supports_motor_check(caps, connected, diagnostic_console=False):
    """Only enable the physical test for an attached cube advertising both commands and a narrow limit."""
    pair = getattr(caps, "limits", {}).get("motor_check_power_percent")
    commands = getattr(caps, "commands", frozenset())
    return (bool(connected) and not diagnostic_console and getattr(caps, "device", None) == "CUBE" and
            {"MOTOR_CHECK_START", "MOTOR_CHECK_ABORT"}.issubset(commands) and pair is not None and
            len(pair) == 2 and 1.0 <= pair[0] <= min(pair[1], MAX_INITIAL_POWER_PERCENT) and
            pair[0] <= pair[1] <= MAX_POWER_PERCENT)


@dataclass(frozen=True)
class MotorCommandRequest:
    """A proposed output window; constructing one does not actuate a motor."""

    motor_number: int       # user-facing 1-based motor index
    power_percent: float    # requested percentage; meaning is not yet a device contract
    issued_at_s: float
    expires_at_s: float     # absolute host-monotonic time, exactly one second after this motor's slot begins


class MotorTestSequencer:
    IDLE = "IDLE"
    READY = "READY"
    RUNNING = "RUNNING"
    COMPLETE = "COMPLETE"
    STOPPED = "STOPPED"
    FAULT = "FAULT"

    def __init__(self):
        self.reset()

    @property
    def motor_number(self):
        """Current motor number (1..3), or None when no pulse is active."""
        return self._motor_index + 1 if self.state == self.RUNNING else None

    def configure(self, power_percent):
        """Validate/store a percentage and move to READY; no output is requested."""
        if isinstance(power_percent, bool) or not isinstance(power_percent, (int, float)):
            raise ValueError(f"power_percent must be a finite number from 0 through {MAX_INITIAL_POWER_PERCENT:g}")
        value = float(power_percent)
        if not math.isfinite(value) or not 0.0 < value <= MAX_POWER_PERCENT:
            raise ValueError(f"power_percent must be greater than 0 and at most {MAX_POWER_PERCENT:g}")
        if self.state not in (self.IDLE, self.READY):
            raise RuntimeError("reset a completed/stopped/faulted test before reconfiguring")
        self.power_percent = value
        self.state = self.READY
        self.reason = None

    def start(self, now_s):
        """Start the fixed three-second schedule at a monotonic timestamp."""
        if self.state != self.READY:
            raise RuntimeError("configure a motor test before starting it")
        now = self._time(now_s)
        self.state = self.RUNNING
        self.started_at_s = self.last_time_s = now
        self._motor_index = 0
        return self.command_request(now)

    def tick(self, now_s):
        """Advance the schedule; missed time is never added back to a motor slot."""
        if self.state != self.RUNNING:
            return self.state
        try:
            now = self._time(now_s)
        except ValueError as exc:
            self._fault(str(exc))
            return self.state
        if now < self.last_time_s:
            self._fault("monotonic clock moved backwards")
            return self.state
        self.last_time_s = now
        elapsed = now - self.started_at_s
        if elapsed >= TOTAL_SECONDS:
            self._motor_index = MOTOR_COUNT
            self.state = self.COMPLETE
        else:
            self._motor_index = min(MOTOR_COUNT - 1, int(elapsed // PULSE_SECONDS))
        return self.state

    def command_request(self, now_s):
        """Return the current one-second request window, or None outside RUNNING.

        The caller remains responsible for enforcing this expiry at the device.
        This class deliberately performs no I/O and cannot guarantee cutoff.
        """
        self.tick(now_s)
        if self.state != self.RUNNING:
            return None
        slot_start = self.started_at_s + self._motor_index * PULSE_SECONDS
        slot_end = slot_start + PULSE_SECONDS
        return MotorCommandRequest(self._motor_index + 1, self.power_percent,
                                   max(slot_start, self._time(now_s)), slot_end)

    def stop(self, reason="operator stop"):
        """Cancel future request windows immediately in this schedule model."""
        if self.state in (self.READY, self.RUNNING):
            self.state = self.STOPPED
            self.reason = str(reason)
        return self.state

    def reset(self):
        """Clear terminal state and all schedule/configuration data."""
        self.state = self.IDLE
        self.power_percent = None
        self.started_at_s = None
        self.last_time_s = None
        self._motor_index = 0
        self.reason = None

    def _fault(self, reason):
        self.state = self.FAULT
        self.reason = reason

    @staticmethod
    def _time(value):
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            raise ValueError("now_s must be a finite monotonic timestamp")
        result = float(value)
        if not math.isfinite(result) or result < 0.0:
            raise ValueError("now_s must be a finite non-negative monotonic timestamp")
        return result
