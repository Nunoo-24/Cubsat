"""Three-motor check controls and device-reported progress view."""
import tkinter as tk
from tkinter import ttk
from ...protocol import capabilities as K
from ...features.motor_check.three_motor_check import device_supports_motor_check, max_power_for_next_run
from ...features.motor_check.controller import MotorCheckController
from .. import theme as T
from .panel_support import label as _label

class MotorTestPanel(tk.Frame):
    """Hardware-only bounded test UI; disabled unless firmware advertises its safety contract."""

    def __init__(self, parent, app):
        super().__init__(parent, bg=T.PANEL)
        self.app = app
        self.running = False
        self.status_state = "IDLE"
        self.last_completed_power_percent = None
        self.controller = MotorCheckController(
            lambda msg_id, data: self.app.command(msg_id, data, quiet=True))
        self.power_var = tk.StringVar(value="10")
        row = tk.Frame(self, bg=T.PANEL)
        row.pack(fill="x")
        _label(row, "START SPEED (% OF RPM CEILING)").pack(side="left")
        self.power = ttk.Spinbox(row, from_=1, to=50, increment=1, textvariable=self.power_var,
                                 width=5, state="disabled")
        self.power.pack(side="left", padx=(8, 14))
        self.start_button = ttk.Button(row, text="RUN MOTORS 1 → 2 → 3",
                                       style="Accent.TButton", command=self.start, state="disabled")
        self.start_button.pack(side="left")
        self.abort_button = ttk.Button(row, text="ABORT", command=self.abort, state="disabled")
        self.abort_button.pack(side="left", padx=(8, 0))
        self.status = tk.Label(self, text="", bg=T.PANEL, fg=T.WARN, font=T.ui(8),
                               anchor="w", justify="left", wraplength=1100)
        self.status.pack(fill="x", pady=(7, 0))
        self.diagnostics = tk.Label(self, text="Moteus diagnostics: waiting for telemetry",
                                    bg=T.PANEL, fg=T.MUTED, font=T.mono(8),
                                    anchor="w", justify="left", wraplength=1100)
        self.diagnostics.pack(fill="x", pady=(5, 0))
        self._set_unavailable()

    def update_diagnostics(self, data):
        if data is None:
            self.diagnostics.configure(text="Moteus diagnostics: no current telemetry", fg=T.MUTED)
            return
        labels = (
            ("Iq", "measured_q_current_a", "A"),
            ("Torque", "output_torque_nm", "N·m"),
            ("Bus", "input_voltage_v", "V"),
            ("Board", "board_temperature_c", "°C"),
            ("Motor", "motor_temperature_c", "°C"),
        )
        wheels = []
        for index in range(3):
            axis = ("X", "Y", "Z")[index]
            parts = [f"Wheel {axis} (index {index + 1}) mode={data['mode'][index]} fault={data['fault'][index]}"]
            for label, key, unit in labels:
                value = data[key][index]
                rendered = "n/a" if value is None else f"{value:.3f} {unit}"
                parts.append(f"{label}={rendered}")
            wheels.append("  ".join(parts))
        has_fault = any(data["fault"])
        text = "Controller readbacks  |  " + "  ||  ".join(wheels)
        stats = data.get("poll_stats")
        if stats is not None:
            queries = stats["wheel_queries_sent"]
            replies = stats["wheel_replies_accepted"]
            timeouts = stats["wheel_reply_timeouts"]
            bus_errors = stats["bus_receive_errors"]
            overflows = stats["bus_rx_overflows"]
            text += ("\nPoll totals X/Y/Z: "
                     f"query {queries[0]}/{queries[1]}/{queries[2]}, "
                     f"reply {replies[0]}/{replies[1]}/{replies[2]}, "
                     f"timeout {timeouts[0]}/{timeouts[1]}/{timeouts[2]} | "
                     f"bus RX errors {bus_errors[0]}/{bus_errors[1]}/{bus_errors[2]}, "
                     f"FIFO overflows {overflows[0]}/{overflows[1]}/{overflows[2]}")
        self.diagnostics.configure(text=text,
                                   fg=T.BAD if has_fault else T.TEXT)

    def start(self):
        try:
            power = int(self.power_var.get().strip())
        except (tk.TclError, ValueError):
            self._show("INVALID SPEED", "Enter a whole-number RPM-ceiling percentage from 1 through 50.", T.BAD)
            return
        low, high = K.limit(self.app.caps, "motor_check_power_percent", (1.0, 100.0))
        step_limit = max_power_for_next_run(self.last_completed_power_percent, high)
        if not low <= power <= min(high, step_limit):
            self._show("INVALID SPEED", f"Speed percentage must be within the device range {low:g}%–{high:g}% and no more than "
                       f"{step_limit:g}% for this step.", T.BAD)
            return
        if not self.controller.start(power):
            self._show("REQUEST FAILED", "Motor-check command was not sent.", T.BAD)
            return
        self.running = True
        self.status_state = "STARTING"
        self._show("STARTING", f"Request sent at {power:g}% of the RPM ceiling; waiting for device progress telemetry.", T.WARN)
        self.refresh()

    def abort(self):
        if not self.controller.abort():
            self._show("ABORT REQUEST FAILED", "No abort command was sent.", T.BAD)
            return
        self._show("ABORTING", "Abort sent; waiting for device confirmation that outputs are zero.", T.WARN)

    def update_status(self, state, motor_number, power_percent, detail):
        self.controller.device_status(state, power_percent, detail)
        self.status_state = state
        self.running = self.controller.state in ("STARTING", "RUNNING", "STOPPING", "ABORTING")
        self.last_completed_power_percent = self.controller.last_completed_power_percent
        labels = {"RUNNING": f"Motor {motor_number} running at {power_percent:g}% of the RPM ceiling (device report).",
                  "COMPLETE": "Three one-second motor slots completed (device report).",
                  "ABORTED": "Motor check aborted (device report).",
                  "FAULT": "Device reported a motor-check fault.",
                  "IDLE": "Motor check idle (device report)."}
        self._show(state, detail or labels.get(state, "Device reported motor-check state."),
                   T.GOOD if state == "COMPLETE" else T.BAD if state == "FAULT" else T.WARN)
        self.refresh()

    def command_rejected(self, kind, reason):
        self.controller.command_rejected(kind)
        self.running = self.controller.state in ("RUNNING", "STOPPING", "ABORTING")
        self._show("REQUEST REJECTED", f"{kind}: {reason}; check Cube status before another action.", T.BAD)
        self.refresh()

    def set_connection(self, connected):
        self.controller.set_connection(connected)
        if not connected:
            self.last_completed_power_percent = None
            self.running = False
            self.status_state = "DISCONNECTED"

    def _motor_check_capable(self):
        caps = self.app.caps
        diagnostic = self.app.transport_var.get() == "USB Cable / cubo diagnostics"
        return device_supports_motor_check(caps, self.app.connected, diagnostic)

    def _set_unavailable(self):
        caps = self.app.caps
        diagnostic = self.app.transport_var.get() == "USB Cable / cubo diagnostics"
        has_contract = self._motor_check_capable()
        if diagnostic and self.app.connected:
            message = ("Disabled: this connected USB firmware is the read-only sensor/camera recorder; "
                       "it has no motor output or CAN command path.")
        elif not has_contract:
            message = ("Disabled: connected device has not advertised the verified motor-check commands "
                       "and safe power limit. The simulator does not execute physical motor tests.")
        else:
            message = "Ready only while the device reports a safe motor-check limit and abort command."
        self._show("AVAILABLE" if has_contract and not diagnostic else "NOT AVAILABLE", message,
                   T.GOOD if has_contract and not diagnostic else T.WARN)
        return has_contract and not diagnostic

    def _show(self, title, detail, color):
        self.status.configure(text=f"{title}: {detail}", fg=color)

    def refresh(self):
        available = self._motor_check_capable()
        if not available:
            self._set_unavailable()
        else:
            _low, device_max = K.limit(self.app.caps, "motor_check_power_percent", (1.0, 100.0))
            allowed = max_power_for_next_run(self.last_completed_power_percent, device_max)
            self.power.configure(to=allowed)
            try:
                if float(self.power_var.get()) > allowed:
                    self.power_var.set(f"{allowed:g}")
            except (tk.TclError, ValueError):
                self.power_var.set(f"{allowed:g}")
        self.power.configure(state="normal" if available and not self.running else "disabled")
        unlocked = not self.app.battery_motion_locked
        self.start_button.configure(state="normal" if available and unlocked and self.controller.can_start else "disabled")
        self.abort_button.configure(state="normal" if available and self.controller.can_abort else "disabled")
