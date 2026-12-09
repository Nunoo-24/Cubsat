"""Direct per-wheel RPM controls and independent measured-speed plots."""

import tkinter as tk
from tkinter import ttk
import math
import time

from ...features.motors.rpm_plot_model import (
    MAX_RPM,
    MAX_FRESH_AGE_S,
    WINDOW_S,
)
from ...features.motors.timed_run import (
    TimedMotorRun,
    battery_sample_safe,
    measured_samples_settled,
)
from .. import theme as T


RPM_COMMAND_REFRESH_INTERVAL_S = 0.05  # controller command watchdog is 100 ms
STOP_FIFO_RETRY_DELAYS_MS = (150, 300, 600)
# Keep refreshing while earlier SET acknowledgements are in flight. Bound the
# number of outstanding target frames, and stop early if the ACK backlog fills
# and remains stalled; Cube's direct-RPM host lease is 300 ms.
MAX_PENDING_WHEEL_RPM_COMMANDS = 4
RPM_ACK_BACKLOG_STOP_S = 0.15
# Match the all-axis commissioning profile's idle Q-current allowance. A
# stationary read-only Cube capture repeatedly showed Z around -1.0 A while
# mode/fault/torque were 0 and speed stayed near zero. This is a provisional
# measured baseline allowance, not an operating current limit.
STOPPED_Q_CURRENT_TOLERANCE_A = 1.2


def wheel_command_available(capabilities, wheel_index):
    """Whether the connected device explicitly exposes this direct-RPM axis."""
    wheels = getattr(capabilities, "wheel_indices", ())
    return type(wheel_index) is int and wheel_index in wheels


def stopped_q_current_safe(current_a):
    return (type(current_a) in (int, float) and math.isfinite(current_a) and
            abs(current_a) <= STOPPED_Q_CURRENT_TOLERANCE_A)


def feedback_mode_mismatch_detail(row, allowed_modes):
    """Return bounded live feedback context for a mode-based safety abort."""
    def value_or_missing(value, precision=None):
        if value is None:
            return "missing"
        if precision is None:
            return str(value)
        return f"{value:.{precision}f}"

    modes = ",".join(str(mode) for mode in allowed_modes)
    return (
        f"contradictory controller mode={value_or_missing(row.mode)} "
        f"(allowed={modes}; RPM={value_or_missing(row.rpm, 3)}; "
        f"fault={value_or_missing(row.fault)}; availability={row.availability}; "
        f"speed_age_s={value_or_missing(row.age_s, 3)}; "
        f"diagnostics_age_s={value_or_missing(row.diagnostics_age_s, 3)})"
    )


class WheelRpmControlPanel(tk.Frame):
    def __init__(self, parent, station):
        super().__init__(parent, bg=T.PANEL)
        self.station = station
        self.inputs = []
        self.canvases = []
        self.status = []
        self.set_buttons = []
        self.timed_buttons = []
        self._last_send_at = [0.0, 0.0, 0.0]
        self._timed_target_rpm = None
        self._timed_refresh_hold = False
        self._pending_stop_seq = None
        self._pending_timeout_seq = None
        self._preflight_error = ""
        # A new Ground Station process never assumes that a previous
        # STOP_UNCONFIRMED state is safe. The operator must request a fresh
        # STOP and the Cube must provide measured idle evidence before this
        # session enables any non-zero target.
        self._manual_rearm_required = True
        self._manual_rearm_pending = False
        self._manual_stop_ack = False
        self._manual_stop_seq = None
        self._manual_stop_sent_at = None
        self._manual_stop_deadline = None
        self._manual_stop_retry_armed = False
        self._manual_stop_retry_attempts = 0
        self._manual_wheel = None
        self._manual_target_rpm = None
        self._manual_start_acknowledged = False
        self._manual_last_send_at = [0.0, 0.0, 0.0]
        self._manual_status_message = "Manual control locked — verify all wheels stopped to re-arm."
        self.feedback_timeout_var = tk.StringVar(value="500")
        self.feedback_timeout_status = tk.StringVar(value="Waiting for Cube readback")
        for i, axis in enumerate(("X", "Y", "Z")):
            card = tk.Frame(self, bg=T.PANEL_2, highlightthickness=1,
                            highlightbackground=T.BORDER, padx=8, pady=5)
            card.grid(row=i, column=0, sticky="ew", pady=(0, 7))
            card.columnconfigure(0, weight=1)
            tk.Label(card, text=f"WHEEL {axis}", bg=T.PANEL_2, fg=T.TEXT,
                     font=T.mono(10, "bold")).grid(row=0, column=0, sticky="w")
            tk.Label(card, text="Target RPM  /  Measured RPM", bg=T.PANEL_2,
                     fg=T.MUTED, font=T.mono(8)).grid(
                         row=0, column=1, sticky="e", padx=(8, 0))
            canvas = tk.Canvas(card, height=96, bg=T.PANEL_2, highlightthickness=0)
            canvas.grid(row=1, column=0, columnspan=4, sticky="ew", pady=(2, 3))
            self.canvases.append(canvas)
            var = tk.StringVar(value="300")
            entry = ttk.Entry(card, textvariable=var, width=9)
            entry.grid(row=2, column=0, sticky="w")
            button = ttk.Button(card, text="APPLY / HOLD",
                                command=lambda n=i + 1, v=var: self._set(n, v))
            button.grid(row=2, column=1, sticky="w", padx=(6, 8))
            self.set_buttons.append(button)
            stop_selected = ttk.Button(card, text="STOP MOTOR",
                                       command=lambda n=i + 1: self._stop_selected(n))
            stop_selected.grid(row=2, column=2, sticky="w", padx=(0, 8))
            if not hasattr(self, "stop_selected_buttons"):
                self.stop_selected_buttons = []
            self.stop_selected_buttons.append(stop_selected)
            state = tk.Label(card, text="Target: —   Measured: —", bg=T.PANEL_2,
                             fg=T.MUTED, font=T.mono(8), anchor="w")
            state.grid(row=2, column=3, sticky="ew", pady=(0, 0))
            self.inputs.append(var)
            self.status.append(state)
            timed_row = tk.Frame(card, bg=T.PANEL_2)
            timed_row.grid(row=3, column=0, columnspan=4, sticky="w", pady=(4, 0))
            tk.Label(timed_row, text="Timed check:", bg=T.PANEL_2, fg=T.MUTED,
                     font=T.mono(8)).pack(side="left", padx=(0, 5))
            buttons = []
            for duration_s in (0.5, 1.0, 2.0):
                button = ttk.Button(
                    timed_row, text=f"RUN {duration_s:g}s",
                    command=lambda n=i + 1, v=var, d=duration_s: self._run_timed(n, v, d))
                button.pack(side="left", padx=(0, 4))
                buttons.append(button)
            self.timed_buttons.append(buttons)
        self.columnconfigure(0, weight=1)
        timeout_row = tk.Frame(self, bg=T.PANEL_2, highlightthickness=1,
                               highlightbackground=T.BORDER, padx=8, pady=5)
        timeout_row.grid(row=3, column=0, sticky="ew", pady=(0, 7))
        tk.Label(timeout_row, text="RPM CHECK FEEDBACK STALE WINDOW", bg=T.PANEL_2,
                 fg=T.TEXT, font=T.mono(9, "bold")).pack(side="left")
        tk.Label(timeout_row, text="Cube stops/inhibits after", bg=T.PANEL_2,
                 fg=T.MUTED, font=T.mono(8)).pack(side="left", padx=(10, 5))
        self.feedback_timeout_spin = ttk.Spinbox(timeout_row, from_=100, to=1500,
                                                 increment=50, width=7,
                                                 textvariable=self.feedback_timeout_var)
        self.feedback_timeout_spin.pack(side="left")
        tk.Label(timeout_row, text="ms without fresh feedback", bg=T.PANEL_2,
                 fg=T.MUTED, font=T.mono(8)).pack(side="left", padx=(3, 7))
        self.feedback_timeout_apply = ttk.Button(timeout_row, text="APPLY TO CUBE",
                                                 command=self._set_feedback_timeout)
        self.feedback_timeout_apply.pack(side="left")
        tk.Label(timeout_row, textvariable=self.feedback_timeout_status, bg=T.PANEL_2,
                 fg=T.MUTED, font=T.mono(8)).pack(side="left", padx=(10, 0))
        tk.Label(self,
                 text="A longer window delays the Cube's stale-feedback stop. The controller watchdog remains independent.",
                 bg=T.PANEL, fg=T.MUTED, font=T.mono(8), anchor="w").grid(
                     row=4, column=0, sticky="ew", pady=(0, 3))
        self.stop_button = ttk.Button(self, text="STOP ALL WHEELS", command=self._stop)
        self.stop_button.grid(row=5, column=0, sticky="e", pady=(1, 0))
        self.rearm_button = ttk.Button(self, text="VERIFY STOP / RE-ARM",
                                       command=self._request_manual_rearm)
        self.rearm_button.grid(row=5, column=0, sticky="e", padx=(0, 155), pady=(1, 0))
        self.ramp_button = ttk.Button(
            self, text="RUN X RAMP 600 → 3,000 RPM", command=self._run_x_ramp)
        self.ramp_button.grid(row=5, column=0, sticky="w", pady=(1, 0))
        self.run_state = tk.Label(self, text=self._manual_status_message,
                                  bg=T.PANEL, fg=T.MUTED, font=T.mono(8), anchor="w", justify="left")
        self.run_state.grid(row=6, column=0, sticky="ew", pady=(3, 0))
        tk.Label(self,
                 text="Manual RPM holds until changed or stopped. The Cube permits one active wheel; STOP MOTOR sends its all-wheel STOP request.",
                 bg=T.PANEL, fg=T.MUTED, font=T.mono(8), anchor="w").grid(
                     row=7, column=0, sticky="ew", pady=(2, 0))
        self.timed_run = TimedMotorRun(
            command=self._timed_command,
            preflight=self._preflight_ready,
            preflight_wheel=self._preflight_wheel_ready,
            feedback_safe=self._feedback_safe,
            settled=self._stopped_and_settled,
            schedule=self.after,
            on_state=self._timed_state,
        )
        self.refresh_capabilities()

    def capable(self):
        caps = self.station.caps
        pair = caps.limits.get("wheel_rpm")
        return (self.station.connected and not self.station.read_only and
                not self.station._is_legacy_diagnostics() and caps.device == "CUBE" and
                {"SET_WHEEL_RPM", "STOP_WHEELS"}.issubset(caps.commands) and
                pair is not None and -3000.0 <= pair[0] < 0.0 < pair[1] <= 3000.0)

    def refresh_capabilities(self):
        connected = self.capable()
        battery_safe = (not self.station.battery_motion_locked and
                        self._battery_safe_fresh(time.monotonic()))
        ready = (connected and battery_safe and
                 not self._manual_rearm_required and not self._manual_rearm_pending and
                 self.timed_run.state == TimedMotorRun.IDLE)
        active = ready and self._manual_wheel is None
        for index, button in enumerate(self.set_buttons, start=1):
            axis_active = (ready and wheel_command_available(self.station.caps, index) and
                           (self._manual_wheel is None or self._manual_wheel == index))
            button.configure(state="normal" if axis_active else "disabled")
        for index, button in enumerate(self.stop_selected_buttons, start=1):
            button.configure(state="normal" if connected else "disabled")
        for index, buttons in enumerate(self.timed_buttons, start=1):
            for button in buttons:
                button.configure(state="normal" if active and
                                 wheel_command_available(self.station.caps, index) else "disabled")
        self.ramp_button.configure(state="normal" if active and
                                   wheel_command_available(self.station.caps, 1) else "disabled")
        self.stop_button.configure(state="normal" if connected else "disabled")
        self.rearm_button.configure(state="normal" if connected and not self._manual_rearm_pending
                                    else "disabled")
        timeout_supported = (self.station.connected and not self.station.read_only and
                             {"GET_MOTOR_FEEDBACK_TIMEOUT", "SET_MOTOR_FEEDBACK_TIMEOUT"} <=
                             self.station.caps.commands)
        timeout_idle = (self.timed_run.state == TimedMotorRun.IDLE and
                        self._manual_wheel is None and not self._manual_rearm_pending and
                        not self.station.battery_motion_locked and self._pending_timeout_seq is None)
        timeout_state = "normal" if timeout_supported and timeout_idle else "disabled"
        self.feedback_timeout_spin.configure(state=timeout_state)
        self.feedback_timeout_apply.configure(state=timeout_state)

    def command_rejected(self, kind, reason, detail):
        """Show Cube-side motor rejection detail and stop a live timed sequence."""
        if kind not in ("SET_WHEEL_RPM", "STOP_WHEELS"):
            return
        if kind == "SET_WHEEL_RPM" and self._manual_wheel is not None:
            if self._manual_start_acknowledged:
                self._request_manual_stop(
                    f"Cube rejected a manual RPM target ({reason}: {detail}).")
            else:
                self._manual_wheel = None
                self._manual_target_rpm = None
                self._manual_status_message = f"Cube rejected manual RPM: {reason} — {detail}."
                self._set_manual_status(self._manual_status_message, T.BAD)
                self.refresh_capabilities()
            return
        if kind == "STOP_WHEELS" and self._manual_stop_retry_armed:
            if (reason == "NOT_ALLOWED_NOW" and detail == "CAN_TX_FIFO_FULL" and
                    self._manual_stop_retry_attempts < len(STOP_FIFO_RETRY_DELAYS_MS)):
                self._manual_stop_retry_attempts += 1
                delay_ms = STOP_FIFO_RETRY_DELAYS_MS[self._manual_stop_retry_attempts - 1]
                self._manual_rearm_required = True
                self._manual_rearm_pending = True
                self._manual_stop_ack = False
                self._manual_stop_seq = None
                self._manual_target_rpm = None
                self._set_manual_status(
                    f"STOP request met a full CAN transmit queue; retry "
                    f"{self._manual_stop_retry_attempts}/{len(STOP_FIFO_RETRY_DELAYS_MS)} "
                    f"in {delay_ms} ms. Movement remains locked.", T.WARN)
                self.refresh_capabilities()
                self.after(delay_ms, self._retry_manual_stop)
                return
            self._manual_rearm_pending = False
            self._manual_rearm_required = True
            self._manual_stop_retry_armed = False
            self._manual_stop_seq = None
            self._manual_target_rpm = None
            self._set_manual_status(
                f"STOP UNCONFIRMED — Cube rejected STOP after "
                f"{self._manual_stop_retry_attempts} queue retries: {reason} — {detail}. "
                "Movement remains locked.", T.BAD)
            self.refresh_capabilities()
            return
        self.timed_run.command_rejected(kind, reason, detail)
        self.run_state.configure(text=f"Cube rejected {kind}: {reason} — {detail}")

    def request_feedback_timeout(self):
        if (self.station.connected and
                "GET_MOTOR_FEEDBACK_TIMEOUT" in self.station.caps.commands):
            self.station.command("GET_MOTOR_FEEDBACK_TIMEOUT", {}, quiet=True)
        else:
            self.feedback_timeout_status.set("Unavailable: firmware does not advertise timeout control")

    def _set_feedback_timeout(self):
        if self.timed_run.state != TimedMotorRun.IDLE:
            self.station._log("WARN", "Change this Cube setting only while all motor outputs are idle")
            return
        try:
            timeout_ms = int(self.feedback_timeout_var.get())
        except (ValueError, tk.TclError):
            self.station._log("WARN", "Feedback stale window must be a whole number of milliseconds")
            return
        pair = self.station.caps.limits.get("motor_feedback_timeout_ms")
        if pair is None or not pair[0] <= timeout_ms <= pair[1]:
            self.station._log("WARN", "Timeout is outside the range advertised by the Cube")
            return
        seq = self.station.command("SET_MOTOR_FEEDBACK_TIMEOUT", {"timeout_ms": timeout_ms})
        if seq is not None:
            self._pending_timeout_seq = seq
            self.feedback_timeout_status.set(f"Applying {timeout_ms} ms…")
            self.refresh_capabilities()

    def on_feedback_timeout_status(self, data):
        pair = self.station.caps.limits.get("motor_feedback_timeout_ms")
        if pair is None or pair != (data["minimum_ms"], data["maximum_ms"]):
            self.station._log("WARN", "Ignored Cube timeout status that disagrees with advertised capabilities")
            return
        timeout_s = data["timeout_ms"] / 1000.0
        self.station.motor_feedback_timeout_s = timeout_s
        self.station.motor_telemetry.max_fresh_age_s = timeout_s
        self.station.motor_rpm_plot_model.max_fresh_age_s = timeout_s
        self.feedback_timeout_var.set(str(data["timeout_ms"]))
        self.feedback_timeout_status.set(
            f"Cube + GS active: {data['timeout_ms']} ms (current boot only)")
        self.station._log("INFO", self.feedback_timeout_status.get())
        self.refresh_capabilities()

    def _set(self, wheel, variable):
        if not self.capable() or self.station.battery_motion_locked:
            self._set_manual_status("BLOCKED — writable Cube or safe battery telemetry unavailable.", T.BAD)
            return
        if self._manual_rearm_required or self._manual_rearm_pending:
            self._set_manual_status(
                "BLOCKED — press VERIFY STOP / RE-ARM and wait for measured idle confirmation.", T.WARN)
            return
        if self.timed_run.state != TimedMotorRun.IDLE:
            self._set_manual_status(
                f"BLOCKED — timed check state is {self.timed_run.state.upper()}; verify stop first.", T.WARN)
            return
        try:
            rpm = float(variable.get())
        except (ValueError, tk.TclError):
            self.station._log("WARN", f"Wheel {wheel}: RPM must be a number")
            return
        low, high = self.station.caps.limits["wheel_rpm"]
        if not low <= rpm <= high:
            self.station._log("WARN", f"Wheel {wheel}: target must be within [{low:g}, {high:g}] RPM")
            return
        if self._manual_wheel is not None and self._manual_wheel != wheel:
            self._set_manual_status(
                f"BLOCKED — Wheel {self._manual_wheel} is active; stop it before selecting Wheel {wheel}.",
                T.WARN)
            return
        if self._manual_wheel is None:
            if not self._manual_idle_preflight():
                self._set_manual_status(f"BLOCKED — {self._preflight_error}", T.BAD)
                return
        elif self._manual_feedback_safe() != "safe":
            reason = self._manual_feedback_safe()
            self._request_manual_stop(f"Manual target change blocked: {reason}.")
            return
        starting_new_target = self._manual_wheel is None
        seq = self.station.command("SET_WHEEL_RPM", {
            "wheel_index": wheel, "target_rpm": rpm,
        }, quiet=True, manual_motor_control=True)
        if seq is None:
            self._set_manual_status("BLOCKED — Ground Station did not send the RPM request.", T.BAD)
            return
        self.station.motor_rpm_pending[seq] = (wheel, rpm)
        if starting_new_target:
            self._manual_start_acknowledged = False
        self._manual_wheel = wheel
        self._manual_target_rpm = rpm
        self._manual_last_send_at[wheel - 1] = time.monotonic()
        self._manual_status_message = f"STARTING — Wheel {wheel}, target {rpm:+.0f} RPM; awaiting Cube acknowledgement."
        self._set_manual_status(self._manual_status_message, T.TEXT)
        self.refresh_capabilities()

    def _manual_idle_preflight(self):
        for wheel in (1, 2, 3):
            if not wheel_command_available(self.station.caps, wheel):
                continue
            if not self._preflight_wheel_ready(wheel):
                return False
        return True

    def _manual_feedback_safe(self):
        now = time.monotonic()
        if not self._battery_safe_fresh(now):
            return "battery telemetry stale or unsafe"
        rows = self.station.motor_telemetry.rows(now)
        wheel = self._manual_wheel
        if wheel not in (1, 2, 3) or not wheel_command_available(self.station.caps, wheel):
            return "the active wheel is not enabled by Cube capability"
        index = wheel - 1
        if index >= len(rows):
            return f"Wheel {wheel} feedback is missing"
        row = rows[index]
        if (row.availability != "LIVE" or row.diagnostics_age_s is None or
                row.diagnostics_age_s > self.station.motor_telemetry.max_fresh_age_s):
            return f"Wheel {wheel} feedback is stale"
        if row.fault != 0:
            return f"Wheel {wheel} controller fault {row.fault}"
        if row.rpm is None or abs(row.rpm) > MAX_RPM:
            return f"Wheel {wheel} RPM is missing or above ±{MAX_RPM:g}"
        if row.mode not in (0, 10):
            return f"Wheel {wheel} mode {row.mode} is unexpected"
        # All enabled wheels must be freshly idle before a target starts. Once
        # it is active, Cube firmware arbitrates a single selected wheel and
        # validates that wheel on every refresh. An unrelated axis going stale
        # must not drop a still-fresh selected wheel; switching axes still
        # requires the explicit all-axis STOP/re-arm sequence above.
        return "safe"

    def _request_manual_rearm(self):
        if not self.capable():
            self._set_manual_status("RE-ARM BLOCKED — writable Cube connection unavailable.", T.BAD)
            return
        if not self._battery_safe_fresh(time.monotonic()):
            self._set_manual_status("RE-ARM BLOCKED — fresh safe battery telemetry is required.", T.BAD)
            return
        if self.timed_run.busy:
            self.timed_run.abort("Operator requested STOP before manual re-arm.")
            return
        self._manual_stop_retry_attempts = 0
        self._request_manual_stop("Operator requested measured STOP / re-arm verification.")

    def _stop_selected(self, wheel):
        if self._manual_wheel is not None and self._manual_wheel != wheel:
            self._set_manual_status(
                f"Wheel {wheel} is not active; stopping all Cube outputs as a precaution.", T.WARN)
        self._request_manual_stop(f"Operator pressed STOP MOTOR for Wheel {wheel}.")

    def _request_manual_stop(self, reason="Operator requested STOP ALL.",
                             preserve_retry_count=False):
        if self._manual_rearm_pending:
            return
        if not self.capable():
            self._set_manual_status("STOP unavailable — Cube TCP command link is not ready.", T.BAD)
            return
        if not preserve_retry_count:
            self._manual_stop_retry_attempts = 0
        self._manual_stop_retry_armed = True
        seq = self.station.command("STOP_WHEELS", {}, quiet=True)
        if seq is None:
            self._manual_rearm_required = True
            self._manual_stop_retry_armed = False
            self._manual_wheel = None
            self._manual_target_rpm = None
            self._set_manual_status(
                f"STOP UNCONFIRMED — {reason} STOP request was not sent; Cube lease/watchdog remains.", T.BAD)
            self.refresh_capabilities()
            return
        self._manual_rearm_required = True
        self._manual_rearm_pending = True
        self._manual_stop_ack = False
        self._manual_stop_seq = seq
        self._manual_stop_sent_at = time.monotonic()
        self._manual_stop_deadline = self._manual_stop_sent_at + 15.0
        self._manual_target_rpm = None
        self.station.pending_kind[seq] = "STOP_WHEELS"
        self._manual_status_message = f"STOPPING — {reason} Waiting for fresh all-axis stop feedback."
        self._set_manual_status(self._manual_status_message, T.TEXT)
        self.refresh_capabilities()

    def _retry_manual_stop(self):
        if not self._manual_stop_retry_armed or not self._manual_rearm_pending:
            return
        if not self.capable():
            self._manual_rearm_pending = False
            self._manual_rearm_required = True
            self._manual_stop_retry_armed = False
            self._set_manual_status(
                "STOP UNCONFIRMED — link lost before the safe STOP retry; movement remains locked.", T.BAD)
            self.refresh_capabilities()
            return
        self._manual_rearm_pending = False
        self._request_manual_stop("Retrying the rejected safe STOP request.",
                                  preserve_retry_count=True)

    def _manual_rearm_feedback(self, now):
        if not self._manual_stop_ack:
            return "waiting for Cube STOP acknowledgement"
        if not self._battery_safe_fresh(now):
            return "battery telemetry is stale or unsafe"
        rows = self.station.motor_telemetry.rows(now)
        for wheel in (1, 2, 3):
            if not wheel_command_available(self.station.caps, wheel):
                continue
            index = wheel - 1
            if index >= len(rows):
                return f"Wheel {wheel} feedback is missing"
            row = rows[index]
            speed_rx = self.station.motor_rpm_plot_model.last_measured_rx[index]
            diag_rx = self.station.motor_telemetry.diagnostic_sample_received[index]
            if speed_rx is None or speed_rx <= self._manual_stop_sent_at:
                return f"Wheel {wheel} has no fresh post-STOP speed sample"
            if diag_rx is None or diag_rx <= self._manual_stop_sent_at:
                return f"Wheel {wheel} has no fresh post-STOP diagnostics"
            if row.availability != "LIVE" or row.diagnostics_age_s is None or \
                    row.diagnostics_age_s > self.station.motor_telemetry.max_fresh_age_s:
                return f"Wheel {wheel} telemetry is stale"
            if row.mode != 0 or row.fault != 0:
                return f"Wheel {wheel} mode/fault is {row.mode}/{row.fault}, expected 0/0"
            if row.rpm is None or abs(row.rpm) > 5.0:
                return f"Wheel {wheel} measured speed {row.rpm!r} RPM is outside ±5 RPM"
            if not stopped_q_current_safe(row.current_a):
                return (f"Wheel {wheel} Q-current {row.current_a!r} A is outside the measured-idle "
                        f"allowance ±{STOPPED_Q_CURRENT_TOLERANCE_A:g} A")
        histories = self.station.motor_rpm_plot_model.measured_history
        if not measured_samples_settled(
                histories, now, wheel_indices=tuple(i for i, wheel in enumerate((1, 2, 3))
                                                     if wheel_command_available(self.station.caps, wheel)),
                since_s=self._manual_stop_sent_at):
            return "waiting for distinct fresh near-zero RPM samples across the stop dwell"
        return "safe"

    def _check_manual_rearm(self, now):
        if not self._manual_rearm_pending:
            return
        verdict = self._manual_rearm_feedback(now)
        if verdict == "safe":
            self._manual_rearm_pending = False
            self._manual_rearm_required = False
            self._manual_stop_seq = None
            self._manual_wheel = None
            self._manual_target_rpm = None
            self._manual_last_send_at = [0.0, 0.0, 0.0]
            self._manual_start_acknowledged = False
            if self.timed_run.state == TimedMotorRun.FAULT:
                self.timed_run.rearm_after_confirmed_stop()
            self._manual_stop_retry_armed = False
            self._manual_stop_retry_attempts = 0
            self._manual_status_message = "READY — all enabled wheels have fresh confirmed stopped feedback."
            self._set_manual_status(self._manual_status_message, T.TEXT)
            self.refresh_capabilities()
        elif self._manual_stop_deadline is not None and now >= self._manual_stop_deadline:
            self._manual_rearm_pending = False
            self._manual_rearm_required = True
            self._set_manual_status(f"RE-ARM BLOCKED — {verdict}.", T.BAD)
            self.refresh_capabilities()

    def _set_manual_status(self, message, color=None):
        self._manual_status_message = message
        try:
            if hasattr(self, "run_state"):
                self.run_state.configure(text=message, fg=color or T.TEXT)
        except tk.TclError:
            pass
        if hasattr(self.station, "_log"):
            self.station._log("WARN" if color == T.BAD else "INFO", message)

    def _stop(self):
        if self.timed_run.busy:
            self.timed_run.abort("Operator pressed STOP ALL WHEELS.")
            return
        self._request_manual_stop("Operator pressed STOP ALL WHEELS.")

    def _timed_command(self, msg_id, data):
        if not self.capable() or self.station.battery_motion_locked:
            return None
        if (msg_id == "SET_WHEEL_RPM" and
                not wheel_command_available(self.station.caps, data.get("wheel_index"))):
            self.station._log("WARN", "RPM command refused: this wheel is not enabled by device capability")
            return None
        seq = self.station.command(
            msg_id, data, quiet=True,
            timed_motor_run=(msg_id == "SET_WHEEL_RPM"))
        if seq is not None and msg_id == "SET_WHEEL_RPM":
            self.station.motor_rpm_pending[seq] = (data["wheel_index"], data["target_rpm"])
            self._last_send_at[data["wheel_index"] - 1] = time.monotonic()
        elif seq is not None and msg_id == "STOP_WHEELS":
            self._pending_stop_seq = seq
        return seq

    def _run_timed(self, wheel, variable, duration_s):
        if not self.capable() or self.station.battery_motion_locked:
            self.station._log("WARN", "Timed motor check is unavailable in this Ground Station session")
            return
        if not wheel_command_available(self.station.caps, wheel):
            self.station._log("WARN", f"Wheel {wheel}: RPM control is not enabled by device capability")
            return
        try:
            target = float(variable.get())
        except (ValueError, tk.TclError):
            self.station._log("WARN", f"Wheel {wheel}: RPM must be a number")
            return
        low, high = self.station.caps.limits["wheel_rpm"]
        if target == 0 or not low <= target <= high:
            self.station._log("WARN", f"Wheel {wheel}: timed target must be non-zero and within [{low:g}, {high:g}] RPM")
            return
        if self._timed_target_rpm is not None and target != self._timed_target_rpm:
            self.station._log("WARN", f"Keep the same timed-check target ({self._timed_target_rpm:+.0f} RPM) for this comparison series")
            return
        if not self.timed_run.begin(wheel, target, duration_s):
            self.station._log("WARN", self.timed_run.reason)
        else:
            self._timed_target_rpm = target
            self._timed_refresh_hold = True

    def _run_x_ramp(self):
        if not self.capable() or self.station.battery_motion_locked:
            self.station._log("WARN", "X RPM ramp is unavailable in this Ground Station session")
            return
        self._timed_target_rpm = None
        self._timed_refresh_hold = True
        self._preflight_error = ""
        if not self.timed_run.begin_x_ramp():
            message = self._preflight_error or self.timed_run.reason
            self.run_state.configure(text=message, fg=T.WARN)
            self.station._log("WARN", message)

    def _timed_state(self, state, message):
        color = T.BAD if "UNCONFIRMED" in message or "FAULT" in message else T.TEXT
        self.run_state.configure(text=message, fg=color)
        self.station._log("WARN" if color == T.BAD else "INFO", message)
        self.refresh_capabilities()

    def _preflight_ready(self):
        return self._preflight_wheel_ready(1)

    def _preflight_wheel_ready(self, wheel):
        now = time.monotonic()
        model = self.station.motor_telemetry
        rows = model.rows(now)
        history = self.station.motor_rpm_plot_model.measured_history
        if not self._battery_safe_fresh(now):
            battery = getattr(self.station, "battery_latest", None)
            received = getattr(self.station, "battery_rx", None)
            age = None if received is None else now - received
            self._preflight_error = (
                f"Preflight blocked: battery sample unsafe or stale (age={age!r}, data={battery!r}).")
            return False
        index = wheel - 1
        if index < 0 or index >= len(rows):
            self._preflight_error = f"Preflight blocked: wheel index {wheel} is invalid."
            return False
        row = rows[index]
        if row.availability != "LIVE":
            self._preflight_error = f"Preflight blocked: Wheel {wheel} feedback is {row.availability}."
            return False
        if row.diagnostics_age_s is None or row.diagnostics_age_s > model.max_fresh_age_s:
            self._preflight_error = (
                f"Preflight blocked: Wheel {wheel} diagnostics are stale (age={row.diagnostics_age_s!r}s).")
            return False
        if row.mode != 0 or row.fault != 0:
            self._preflight_error = (
                f"Preflight blocked: Wheel {wheel} mode={row.mode!r}, fault={row.fault!r}; expected 0/0.")
            return False
        if not stopped_q_current_safe(row.current_a):
            self._preflight_error = (
                f"Preflight blocked: Wheel {wheel} measured Q current is "
                f"{row.current_a!r} A; need finite current within "
                f"±{STOPPED_Q_CURRENT_TOLERANCE_A:g} A.")
            return False
        if row.rpm is None or abs(row.rpm) > 5.0:
            self._preflight_error = (
                f"Preflight blocked: Wheel {wheel} idle speed is {row.rpm!r} RPM; expected within ±5 RPM.")
            return False
        if not self._stable_speed_history(history, now, index):
            samples = [(float(stamp), float(rpm)) for stamp, rpm in history[index]
                       if now - 1.0 <= stamp <= now]
            dwell = samples[-1][0] - samples[0][0] if len(samples) >= 2 else 0.0
            peak = max((abs(rpm) for _, rpm in samples), default=None)
            self._preflight_error = (
                f"Preflight blocked: Wheel {wheel} speed history not settled "
                f"(samples={len(samples)}, dwell={dwell:.3f}s, peak={peak!r} RPM; "
                "need ≥3 samples, ≥0.5s dwell, all within ±5 RPM).")
            return False
        self._preflight_error = ""
        return True

    def _feedback_safe(self):
        now = time.monotonic()
        if not self._battery_safe_fresh(now):
            return "battery telemetry stale or below the critical threshold"
        rows = self.station.motor_telemetry.rows(now)
        active_index = self.timed_run.wheel - 1 if self.timed_run.wheel else 0
        if active_index >= len(rows):
            return "stale"
        row = rows[active_index]
        if (row.availability != "LIVE" or row.diagnostics_age_s is None or
                row.diagnostics_age_s > self.station.motor_telemetry.max_fresh_age_s):
            return "stale"
        if row.fault != 0:
            return "controller fault"
        if row.rpm is not None and abs(row.rpm) > MAX_RPM:
            return "overspeed"
        # A controller can report its active velocity mode briefly while a
        # STOP command is taking effect. Keep observing fresh RPM/fault data
        # through that coast-down; final settled confirmation below still
        # requires mode 0, fresh near-zero speed, and safe current.
        allowed_modes = ((0, 10) if self.timed_run.state in
                         (TimedMotorRun.RUNNING, TimedMotorRun.STOPPING) else (0,))
        if row.mode not in allowed_modes:
            return feedback_mode_mismatch_detail(row, allowed_modes)
        return "safe"

    def _stopped_and_settled(self):
        now = time.monotonic()
        stop_sent_at = self.timed_run.stop_sent_at
        if stop_sent_at is None:
            return False
        rows = self.station.motor_telemetry.rows(now)
        index = self.timed_run.wheel - 1 if self.timed_run.wheel else 0
        if index >= len(rows):
            return False
        speed_received = self.station.motor_rpm_plot_model.last_measured_rx[index]
        diagnostic_received = self.station.motor_telemetry.diagnostic_sample_received[index]
        if (speed_received is None or speed_received <= stop_sent_at or
                diagnostic_received is None or diagnostic_received <= stop_sent_at):
            return False
        row = rows[index]
        if (row.availability != "LIVE" or row.diagnostics_age_s is None or
                row.diagnostics_age_s > self.station.motor_telemetry.max_fresh_age_s or
                row.mode != 0 or row.fault != 0 or
                not stopped_q_current_safe(row.current_a) or
                row.rpm is None or abs(row.rpm) > 5.0):
            return False
        return measured_samples_settled(
            self.station.motor_rpm_plot_model.measured_history, now,
            wheel_indices=(index,), since_s=stop_sent_at)

    def _battery_safe_fresh(self, now):
        battery = getattr(self.station, "battery_latest", None)
        received = getattr(self.station, "battery_rx", None)
        return battery_sample_safe(battery, received, now)

    @staticmethod
    def _stable_speed_history(histories, now, index=0):
        return measured_samples_settled(histories, now, wheel_indices=(index,))

    def on_ack(self, ref_seq, kind, accepted):
        # A timed run may have several same-target refreshes in flight. Any
        # rejected refresh aborts the run; do not track only the newest seq.
        if kind == "SET_WHEEL_RPM" and not accepted and self.timed_run.state == TimedMotorRun.RUNNING:
            self.timed_run.abort("Cube rejected an X-wheel RPM setpoint.")
        if kind == "STOP_WHEELS" and self._pending_stop_seq == ref_seq:
            self._pending_stop_seq = None
            if accepted:
                self._last_send_at = [time.monotonic()] * 3
            elif self.timed_run.state == TimedMotorRun.STOPPING:
                self._timed_refresh_hold = True
                self.timed_run.state = TimedMotorRun.FAULT
                self._timed_state(
                    TimedMotorRun.FAULT,
                    "STOP UNCONFIRMED: Cube rejected STOP; movement remains inhibited.")
        if kind == "STOP_WHEELS" and self._manual_stop_seq == ref_seq:
            self._manual_stop_seq = None
            self._pending_stop_seq = None
            if accepted:
                self._manual_stop_ack = True
                self._manual_status_message = "STOP accepted — verifying fresh measured stop across all axes."
                self._set_manual_status(self._manual_status_message, T.TEXT)
            else:
                self._manual_rearm_pending = False
                self._manual_rearm_required = True
                self._manual_target_rpm = None
                self._set_manual_status(
                    "STOP UNCONFIRMED — Cube rejected STOP; movement remains inhibited.", T.BAD)
            self.refresh_capabilities()
        if kind == "SET_WHEEL_RPM" and self._manual_wheel is not None:
            if accepted:
                self._manual_start_acknowledged = True
                self._manual_status_message = (
                    f"SETPOINT ACCEPTED — Wheel {self._manual_wheel}, target "
                    f"{self._manual_target_rpm:+.0f} RPM. Measured RPM is shown separately.")
                self._set_manual_status(self._manual_status_message, T.TEXT)
            elif self._manual_start_acknowledged:
                self._request_manual_stop("Cube rejected a manual target refresh.")
            else:
                self._manual_wheel = None
                self._manual_target_rpm = None
                self._manual_status_message = "BLOCKED — Cube rejected the RPM target; see event log."
                self._set_manual_status(self._manual_status_message, T.BAD)
            self.refresh_capabilities()
        if kind == "SET_MOTOR_FEEDBACK_TIMEOUT" and self._pending_timeout_seq == ref_seq:
            self._pending_timeout_seq = None
            if not accepted:
                self.feedback_timeout_status.set("Cube rejected change; previous value remains active")
            self.refresh_capabilities()

    def clear_session(self):
        if self.timed_run.busy:
            self._timed_refresh_hold = True
            self.timed_run.link_lost()
        if self._manual_wheel is not None or self._manual_rearm_pending:
            self._manual_rearm_required = True
            self._manual_rearm_pending = False
            self._manual_stop_retry_armed = False
            self._manual_stop_retry_attempts = 0
            self._manual_target_rpm = None
            self._manual_status_message = (
                "LINK LOST — Cube watchdog stops expired targets; verify measured stop before re-arming.")
        self._pending_stop_seq = None
        self._pending_timeout_seq = None
        self._last_send_at = [0.0, 0.0, 0.0]
        self._timed_target_rpm = None

    def render(self, now_s):
        self.refresh_capabilities()
        self._check_manual_rearm(now_s)
        model = self.station.motor_rpm_plot_model
        self._refresh_targets(model)
        for i, (canvas, status) in enumerate(zip(self.canvases, self.status)):
            self._draw(canvas, i, now_s, model)
            target = model.target[i]
            fresh = model.measured_is_fresh(i + 1, now_s)
            hist = model.measured_history[i]
            measured = hist[-1][1] if hist else None
            target_text = f"Target: {target:+.0f} RPM" if target is not None else "Target: —"
            if measured is None:
                measured_text = "Measured: unavailable (no sample)"
            else:
                age = max(0.0, now_s - model.last_measured_rx[i])
                freshness = "LIVE" if fresh else f"STALE {age:.1f}s"
                measured_text = f"Measured: {measured:+.1f} RPM ({freshness})"
            status.configure(text=f"{target_text}   {measured_text}",
                             fg=T.TEXT if target is not None or measured is not None else T.MUTED)

    def _refresh_targets(self, model):
        now = time.monotonic()
        self._check_manual_rearm(now)
        if self._manual_rearm_pending:
            return
        if self._manual_wheel is not None:
            self._refresh_manual_target(now)
            return
        state = self.timed_run.state
        if state in (TimedMotorRun.COUNTDOWN, TimedMotorRun.STOPPING, TimedMotorRun.FAULT):
            return
        if state == TimedMotorRun.RUNNING:
            if self.timed_run.stop_if_duration_elapsed():
                return
        elif self._timed_refresh_hold:
            # A missed/rejected STOP ACK must not cause the Ground Station to
            # re-energize a target after the measured coast-down check ends.
            return
        if state != TimedMotorRun.RUNNING:
            return
        if (not self.capable() or self.station.battery_motion_locked or
                self._pending_stop_seq is not None):
            return
        pending_rpm_commands = sum(
            kind == "SET_WHEEL_RPM" for kind in self.station.pending_kind.values())
        if pending_rpm_commands >= MAX_PENDING_WHEEL_RPM_COMMANDS:
            # Do not let a full ACK backlog consume the Cube's host-command
            # lease. If it stays full for half the 300 ms lease, request STOP.
            for index, target in enumerate(model.target):
                if (target is not None and target != 0.0 and
                        now - self._last_send_at[index] >= RPM_ACK_BACKLOG_STOP_S):
                    self.timed_run.abort(
                        "RPM refresh acknowledgements stalled; sending STOP before the Cube lease expires.")
                    return
            return
        for index, target in enumerate(model.target):
            if (target is None or target == 0.0 or
                    now - self._last_send_at[index] < RPM_COMMAND_REFRESH_INTERVAL_S):
                continue
            seq = self.station.command("SET_WHEEL_RPM", {
                "wheel_index": index + 1, "target_rpm": target
            }, quiet=True, timed_motor_run=True)
            if seq is not None:
                # This is only a lease refresh. Its ACK is intentionally not
                # entered in the target plot history.
                self._last_send_at[index] = now

    def _refresh_manual_target(self, now):
        wheel = self._manual_wheel
        target = self._manual_target_rpm
        if wheel is None or target is None:
            return
        if (self._manual_rearm_required or not self.capable() or
                self.station.battery_motion_locked):
            self._request_manual_stop("Manual control became unavailable or battery telemetry is unsafe.")
            return
        verdict = self._manual_feedback_safe()
        if verdict != "safe":
            self._request_manual_stop(f"Manual target stopped because feedback is {verdict}.")
            return
        pending = sum(kind == "SET_WHEEL_RPM"
                      for kind in self.station.pending_kind.values())
        if pending >= MAX_PENDING_WHEEL_RPM_COMMANDS:
            if now - self._manual_last_send_at[wheel - 1] >= RPM_ACK_BACKLOG_STOP_S:
                self._request_manual_stop(
                    "Manual RPM acknowledgements stalled; STOP sent before Cube lease expiry.")
            return
        if now - self._manual_last_send_at[wheel - 1] < RPM_COMMAND_REFRESH_INTERVAL_S:
            return
        seq = self.station.command("SET_WHEEL_RPM", {
            "wheel_index": wheel, "target_rpm": target,
        }, quiet=True, manual_motor_control=True)
        if seq is None:
            self._request_manual_stop("Ground Station could not refresh the manual target.")
            return
        self._manual_last_send_at[wheel - 1] = now

    def _draw(self, canvas, index, now_s, model):
        canvas.delete("all")
        width = max(canvas.winfo_width(), 420)
        height = max(canvas.winfo_height(), 96)
        left, right, top, bottom = 40, width - 8, 8, height - 23
        color_target, color_measured = T.SERIES[0], T.SERIES[1]
        target_points = model.target_history[index]
        measured_points = model.measured_history[index]
        axis_limit = MAX_RPM
        canvas.create_line(left, top, left, bottom, fill=T.MUTED)
        canvas.create_line(left, bottom, right, bottom, fill=T.MUTED)
        for value in (-MAX_RPM, 0, MAX_RPM):
            y = bottom - (value + axis_limit) * (bottom - top) / (2 * axis_limit)
            canvas.create_line(left, y, right, y, fill="#34404c" if value else T.MUTED)
            canvas.create_text(left - 4, y, text=str(value), fill=T.MUTED,
                               font=T.mono(7), anchor="e")
        for t in (0, WINDOW_S / 2, WINDOW_S):
            x = left + t * (right - left) / WINDOW_S
            canvas.create_line(x, top, x, bottom, fill="#27313b")
            canvas.create_text(x, bottom + 12, text=f"-{WINDOW_S-t:g}s", fill=T.MUTED,
                               font=T.mono(7))
        canvas.create_text(left + 5, top + 3, text="target", fill=color_target,
                           font=T.mono(7), anchor="nw")
        canvas.create_text(left + 55, top + 3, text="measured", fill=color_measured,
                           font=T.mono(7), anchor="nw")
        self._target_series(canvas, target_points, model.target[index], now_s,
                            left, right, top, bottom, axis_limit, color_target)
        self._measured_series(canvas, measured_points, now_s, left, right,
                              top, bottom, axis_limit, color_measured,
                              model.max_fresh_age_s)

    @staticmethod
    def _xy(timestamp, rpm, now_s, left, right, top, bottom, axis_limit):
        age = now_s - timestamp
        x = right - age * (right - left) / WINDOW_S
        clipped = max(-axis_limit, min(axis_limit, rpm))
        y = bottom - (clipped + axis_limit) * (bottom - top) / (2 * axis_limit)
        return x, y

    @classmethod
    def _target_series(cls, canvas, points, current_target, now_s,
                       left, right, top, bottom, axis_limit, color):
        visible = [(timestamp, rpm) for timestamp, rpm in points
                   if now_s - WINDOW_S <= timestamp <= now_s]
        if not visible:
            if current_target is not None:
                _x, y = cls._xy(now_s, current_target, now_s, left, right,
                                top, bottom, axis_limit)
                canvas.create_line(left, y, right, y, fill=color, width=2)
            return
        previous_x, previous_y = cls._xy(*visible[0], now_s, left, right,
                                         top, bottom, axis_limit)
        for timestamp, rpm in visible[1:]:
            x, y = cls._xy(timestamp, rpm, now_s, left, right,
                           top, bottom, axis_limit)
            # Setpoints change as steps; a diagonal would imply an unrecorded ramp.
            canvas.create_line(previous_x, previous_y, x, previous_y,
                               fill=color, width=2)
            canvas.create_line(x, previous_y, x, y, fill=color, width=2)
            previous_x, previous_y = x, y
        canvas.create_line(previous_x, previous_y, right, previous_y,
                           fill=color, width=2)

    @classmethod
    def _measured_series(cls, canvas, points, now_s, left, right,
                         top, bottom, axis_limit, color, max_gap_s=MAX_FRESH_AGE_S):
        previous = None
        for timestamp, rpm in points:
            age = now_s - timestamp
            if age < 0 or age > WINDOW_S:
                previous = None
                continue
            x, y = cls._xy(timestamp, rpm, now_s, left, right,
                           top, bottom, axis_limit)
            if previous is not None and timestamp - previous[0] <= max_gap_s:
                canvas.create_line(*previous[1], x, y, fill=color, width=2)
            canvas.create_oval(x - 2, y - 2, x + 2, y + 2,
                               fill=color, outline=color)
            if abs(rpm) > MAX_RPM:
                # Keep the physical threshold visible while marking telemetry
                # outside the plot range instead of silently hiding overspeed.
                canvas.create_text(x, y, text="▲" if rpm > 0 else "▼", fill=T.BAD,
                                   font=T.mono(9, "bold"))
            previous = (timestamp, (x, y))
