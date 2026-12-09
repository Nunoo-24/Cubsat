"""Fail-closed, single-wheel timed RPM run controller for commissioning."""

import math
import time


# The physical test objective has a 3000 RPM ceiling. Timed commissioning
# trials use a deliberately lower, fixed target cap for margin.
MAX_TEST_RPM = 3000.0
ALLOWED_DURATIONS_S = (0.5, 1.0, 2.0)
X_VELOCITY_RAMP_RPM = (600.0, 1200.0, 1800.0, 2400.0, 3000.0)
COUNTDOWN_S = 3
STOP_CONFIRM_TIMEOUT_S = 15.0
WHEEL_NAMES = {1: "X", 2: "Y", 3: "Z"}


class TimedMotorRun:
    """Schedule one timed RPM target, then require measured stop confirmation.

    All I/O is supplied by the Ground Station, so its serial session remains
    the sole USB owner. ``preflight_wheel`` validates the selected wheel when
    supplied; ``feedback_safe`` rejects stale or over-limit active-wheel data;
    and ``settled`` requires distinct fresh samples across its dwell.
    """

    IDLE = "idle"
    COUNTDOWN = "countdown"
    RUNNING = "running"
    STOPPING = "stopping"
    FAULT = "fault"

    def __init__(self, *, command, preflight, feedback_safe, settled,
                 preflight_wheel=None,
                 schedule, on_state, monotonic=time.monotonic):
        self.command = command
        self.preflight = preflight
        self.preflight_wheel = preflight_wheel
        self.feedback_safe = feedback_safe
        self.settled = settled
        self.schedule = schedule
        self.on_state = on_state
        self.monotonic = monotonic
        self.state = self.IDLE
        self.wheel = None
        self.target_rpm = None
        self.duration_s = None
        self.deadline = None
        self.stop_deadline = None
        self.reason = ""
        self.run_started_at = None
        self.stop_sent_at = None
        self._countdown = 0
        self._ramp_targets = ()
        self._ramp_step_s = 0.0
        self._ramp_index = 0

    @property
    def busy(self):
        return self.state in (self.COUNTDOWN, self.RUNNING, self.STOPPING)

    def begin(self, wheel, target_rpm, duration_s):
        if self.state != self.IDLE:
            return self._reject("A previous run has not reached confirmed stop.")
        if type(wheel) is not int or wheel not in (1, 2, 3):
            return self._reject("Wheel index must be 1, 2, or 3.")
        if (type(target_rpm) not in (int, float) or not math.isfinite(target_rpm)
                or target_rpm == 0 or abs(target_rpm) > MAX_TEST_RPM):
            return self._reject(
                f"Timed-check target must be finite, non-zero, and within ±{MAX_TEST_RPM:g} RPM.")
        if type(duration_s) not in (int, float) or duration_s not in ALLOWED_DURATIONS_S:
            return self._reject("Duration must be 0.5, 1.0, or 2.0 seconds.")
        if not self._preflight_ready(wheel):
            return self._reject("Preflight failed: selected wheel must have fresh, settled idle feedback.")

        self.wheel = wheel
        self.target_rpm = float(target_rpm)
        self.duration_s = float(duration_s)
        self._ramp_targets = ()
        self._ramp_index = 0
        self._countdown = COUNTDOWN_S
        self.state = self.COUNTDOWN
        self.reason = ""
        self._publish(f"MOTOR CHECK — Wheel {WHEEL_NAMES[wheel]}, {self.target_rpm:+.0f} RPM, "
                      f"{self.duration_s:.1f} s — countdown {self._countdown}")
        self.schedule(1000, self._countdown_tick)
        return True

    def begin_x_ramp(self):
        """Start the fixed supervised X-only 600..3000 RPM ramp."""
        if self.state != self.IDLE:
            return self._reject("A previous run has not reached confirmed stop.")
        if not self._preflight_ready(1):
            return self._reject("Preflight failed: Wheel X needs fresh, settled idle feedback.")
        self.wheel = 1
        self._ramp_targets = X_VELOCITY_RAMP_RPM
        self._ramp_step_s = 0.5
        self._ramp_index = 0
        self.target_rpm = self._ramp_targets[0]
        self.duration_s = self._ramp_step_s
        self.deadline = None
        self.stop_deadline = None
        self.run_started_at = None
        self.stop_sent_at = None
        self._countdown = COUNTDOWN_S
        self.state = self.COUNTDOWN
        self.reason = ""
        self._publish(
            "X WHEEL VELOCITY RAMP — 600 → 3,000 RPM — FIVE 0.5 s STEPS — "
            f"countdown {self._countdown}")
        self.schedule(1000, self._countdown_tick)
        return True

    def abort(self, reason="Operator requested stop."):
        if self.state in (self.COUNTDOWN, self.RUNNING):
            if self.state == self.COUNTDOWN:
                self.state = self.IDLE
                self.reason = reason
                self._publish(reason)
                return True
            self._send_stop(reason)
            return True
        return False

    def link_lost(self):
        if self.state == self.COUNTDOWN:
            self.state = self.IDLE
            self._publish("Countdown cancelled because the Ground Station link was lost.")
        elif self.state == self.RUNNING:
            self._send_stop("Ground Station link was lost during the timed run.")
        elif self.state == self.STOPPING:
            self.state = self.FAULT
            self._publish("STOP UNCONFIRMED: Ground Station link was lost while checking coast-down.")

    def rearm_after_confirmed_stop(self):
        """Clear a host-side STOP fault only after the caller verified measured idle."""
        if self.state != self.FAULT:
            return False
        self.state = self.IDLE
        self.wheel = None
        self.target_rpm = None
        self.duration_s = None
        self.deadline = None
        self.stop_deadline = None
        self.run_started_at = None
        self.stop_sent_at = None
        self.reason = ""
        self._ramp_targets = ()
        self._ramp_index = 0
        self._publish("STOP confirmed from fresh measured feedback; motor controls re-armed.")
        return True

    def command_rejected(self, kind, reason, detail):
        """Halt a timed run immediately when the Cube rejects a motor command."""
        explanation = f"Cube rejected {kind}: {reason} — {detail}"
        if kind == "SET_WHEEL_RPM" and self.state in (self.RUNNING, self.STOPPING):
            if self.state == self.RUNNING:
                self._send_stop(explanation)
            else:
                # With bounded concurrent target refreshes, the rejection may
                # arrive after the host has already queued STOP. Keep checking
                # measured coast-down; only a rejected STOP makes settling
                # unconfirmed.
                self.reason = explanation
                self._publish(
                    f"{explanation}; STOP is already sent, continuing measured stop confirmation.")
        elif kind == "STOP_WHEELS" and self.state == self.STOPPING:
            self.state = self.FAULT
            self._publish(f"STOP UNCONFIRMED: {explanation}; no further movement is allowed.")

    def stop_if_duration_elapsed(self):
        """Let heartbeat callers enforce the deadline before refreshing target."""
        if (self.state == self.RUNNING and self.deadline is not None and
                self.monotonic() >= self.deadline):
            self._duration_elapsed()
            return True
        return False

    def _reject(self, message):
        self.reason = message
        self._publish(message)
        return False

    def _countdown_tick(self):
        if self.state != self.COUNTDOWN:
            return
        if not self._preflight_ready(self.wheel):
            self.state = self.IDLE
            self._publish("Countdown cancelled: fresh, settled idle feedback is no longer available.")
            return
        self._countdown -= 1
        if self._countdown:
            title = (f"X WHEEL VELOCITY RAMP — step {self._ramp_index + 1}/5"
                     if self._ramp_targets else "MOTOR CHECK")
            self._publish(f"{title} — Wheel {WHEEL_NAMES[self.wheel]}, {self.target_rpm:+.0f} RPM, "
                          f"{self.duration_s:.1f} s — countdown {self._countdown}")
            self.schedule(1000, self._countdown_tick)
            return
        if self.command("SET_WHEEL_RPM", {
                "wheel_index": self.wheel, "target_rpm": self.target_rpm}) is None:
            self.state = self.IDLE
            self._publish("Run cancelled: Ground Station did not send the RPM command.")
            return
        self.run_started_at = self.monotonic()
        self.deadline = self.run_started_at + self.duration_s
        self.state = self.RUNNING
        step_text = (f" — step {self._ramp_index + 1}/5"
                     if self._ramp_targets else "")
        self._publish(f"RUNNING Wheel {WHEEL_NAMES[self.wheel]} at {self.target_rpm:+.0f} RPM "
                      f"for {self.duration_s:.1f} s{step_text}")
        self.schedule(round(self.duration_s * 1000), self._duration_elapsed)
        self.schedule(20, self._watch_running)

    def _watch_running(self):
        if self.state != self.RUNNING:
            return
        verdict = self.feedback_safe()
        if verdict != "safe":
            self._send_stop(f"Run aborted: measured feedback is {verdict}.")
            return
        self.schedule(20, self._watch_running)

    def _duration_elapsed(self):
        if self.state != self.RUNNING:
            return
        verdict = self.feedback_safe()
        if verdict != "safe":
            self._send_stop(f"Run aborted: measured feedback is {verdict}.")
        else:
            reason = (f"X velocity ramp step {self._ramp_index + 1}/5 duration elapsed."
                      if self._ramp_targets else "Requested run duration elapsed.")
            self._send_stop(reason)

    def _send_stop(self, reason):
        sent = self.command("STOP_WHEELS", {})
        self.reason = reason
        if sent is None:
            self.state = self.FAULT
            self._publish(f"STOP UNCONFIRMED: {reason} STOP command was not sent; "
                          "Cube lease/watchdog is the remaining stop path.")
            return
        self.stop_sent_at = self.monotonic()
        self.stop_deadline = self.stop_sent_at + STOP_CONFIRM_TIMEOUT_S
        self.state = self.STOPPING
        self._publish(f"STOP sent ({reason}); waiting for fresh measured coast-down.")
        self.schedule(100, self._watch_stopped)

    def _watch_stopped(self):
        if self.state != self.STOPPING:
            return
        verdict = self.feedback_safe()
        if verdict != "safe":
            if verdict == "stale":
                self._publish("STOPPING: telemetry is stale; no next run is allowed.")
            else:
                self._publish(f"STOPPING: measured feedback is {verdict}; no next run is allowed.")
        if self.settled():
            elapsed = self.monotonic() - self.stop_sent_at
            if self._ramp_targets and self._ramp_index + 1 < len(self._ramp_targets):
                next_index = self._ramp_index + 1
                if not self._preflight_ready(self.wheel):
                    self.state = self.FAULT
                    self._publish(
                        f"STOP CONFIRMED after step {self._ramp_index + 1}/5 "
                        f"({elapsed:.2f} s), but the next X preflight failed; "
                        "ramp inhibited.")
                    return
                self._ramp_index = next_index
                self.target_rpm = self._ramp_targets[next_index]
                self.duration_s = self._ramp_step_s
                self.deadline = None
                self.stop_deadline = None
                self.stop_sent_at = None
                self._countdown = COUNTDOWN_S
                self.state = self.COUNTDOWN
                self._publish(
                    f"STOP CONFIRMED after step {next_index}/5 "
                    f"({elapsed:.2f} s). X WHEEL VELOCITY RAMP — step "
                    f"{next_index + 1}/5 — Wheel X, {self.target_rpm:+.0f} RPM, "
                    f"0.5 s — countdown {self._countdown}")
                self.schedule(1000, self._countdown_tick)
            else:
                self.state = self.IDLE
                message = f"STOP CONFIRMED from measured RPM after {elapsed:.2f} s."
                if self._ramp_targets:
                    message += " X velocity ramp complete."
                else:
                    message += " Operator may review before another run."
                self._publish(message)
            return
        if self.monotonic() >= self.stop_deadline:
            self.state = self.FAULT
            self._publish("STOP UNCONFIRMED after 15 s; further movement is inhibited.")
            return
        self.schedule(100, self._watch_stopped)

    def _publish(self, message):
        self.on_state(self.state, message)

    def _preflight_ready(self, wheel):
        if self.preflight_wheel is not None:
            return bool(self.preflight_wheel(wheel))
        return bool(self.preflight())


def measured_samples_settled(histories, now_s, *, wheel_indices=(0, 1, 2), speed_tolerance_rpm=5.0,
                             sample_window_s=1.0, since_s=None, minimum_dwell_s=0.5,
                             minimum_samples=3):
    """Require distinct low-speed samples, optionally all after a stop event."""
    if not isinstance(histories, (tuple, list)) or len(histories) != 3:
        return False
    if (not isinstance(wheel_indices, (tuple, list)) or not wheel_indices or
            any(type(index) is not int or index < 0 or index >= len(histories)
                for index in wheel_indices)):
        return False
    if (not math.isfinite(now_s) or speed_tolerance_rpm <= 0 or sample_window_s <= 0 or
            since_s is not None and (not math.isfinite(since_s) or since_s > now_s)):
        return False
    for index in wheel_indices:
        history = histories[index]
        samples = [(float(stamp), float(rpm)) for stamp, rpm in history
                   if now_s - sample_window_s <= stamp <= now_s and
                   (since_s is None or stamp > since_s)]
        if any(not math.isfinite(stamp) or not math.isfinite(rpm) or
               abs(rpm) > speed_tolerance_rpm for stamp, rpm in samples):
            return False
        # A USB read may contain several distinct Cube samples with the same
        # host receive time. Collapse only consecutive equal receive times to
        # the latest sample; preserve every-sample speed validation above.
        distinct_receive_times = []
        for sample in samples:
            if distinct_receive_times and sample[0] < distinct_receive_times[-1][0]:
                return False
            if distinct_receive_times and sample[0] == distinct_receive_times[-1][0]:
                distinct_receive_times[-1] = sample
            else:
                distinct_receive_times.append(sample)
        if (len(distinct_receive_times) < minimum_samples or
                distinct_receive_times[-1][0] - distinct_receive_times[0][0] < minimum_dwell_s):
            return False
    return True


def battery_sample_safe(battery, received_at_s, now_s, *, max_age_s=5.0):
    """Require fresh, available pack-voltage telemetry above critical cutoff."""
    if not isinstance(battery, dict) or received_at_s is None:
        return False
    if (not math.isfinite(now_s) or not math.isfinite(received_at_s) or
            now_s < received_at_s or now_s - received_at_s > max_age_s):
        return False
    voltage = battery.get("voltage_V")
    threshold = battery.get("critical_shutdown_threshold_V")
    return (battery.get("available") is True and
            battery.get("critical_shutdown") is False and
            isinstance(voltage, (int, float)) and math.isfinite(voltage) and
            isinstance(threshold, (int, float)) and math.isfinite(threshold) and
            voltage > threshold)
