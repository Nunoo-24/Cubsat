"""One-shot motor pulse request and device-confirmed result display."""
import tkinter as tk
from tkinter import ttk

from ...protocol import capabilities as K
from .. import theme as T


class SingleMotorPulsePanel(tk.Frame):
    ACTIVE = frozenset({"STARTING", "RUNNING", "STOPPING", "ABORTING"})

    def __init__(self, parent, app):
        super().__init__(parent, bg=T.PANEL, padx=10, pady=8)
        self.app = app
        self.state = "IDLE"
        self.slot = 0
        self.detail = "No pulse requested."
        self.title = tk.Label(self, text="ONE-SHOT MOTOR PULSE", bg=T.PANEL,
                              fg=T.TEXT, font=T.ui(9, "bold"), anchor="w")
        self.title.pack(fill="x")
        row = ttk.Frame(self)
        row.pack(fill="x", pady=(6, 0))
        self.start_button = ttk.Button(row, text="PULSE CONFIGURED MOTOR (1 s)",
                                       style="Accent.TButton", command=self.start)
        self.start_button.pack(side="left")
        self.abort_button = ttk.Button(row, text="ABORT", command=self.abort, state="disabled")
        self.abort_button.pack(side="left", padx=(8, 0))
        self.status = tk.Label(self, text="", bg=T.PANEL, fg=T.WARN, font=T.ui(8),
                               anchor="w", justify="left", wraplength=1100)
        self.status.pack(fill="x", pady=(5, 0))
        self.feedback = tk.Label(self, text="Measured feedback: —", bg=T.PANEL,
                                 fg=T.MUTED, font=T.mono(8), anchor="w")
        self.feedback.pack(fill="x", pady=(3, 0))
        self.refresh()

    def capable(self):
        return (self.app.connected and not self.app.read_only and
                not self.app._is_legacy_diagnostics() and self.app.caps.device == "CUBE" and
                set(("MOTOR_PULSE_START", "MOTOR_PULSE_ABORT")).issubset(self.app.caps.commands))

    def start(self):
        if not self.capable() or self.app.battery_motion_locked or self.state in self.ACTIVE:
            self.detail = "Unavailable: Cube has not advertised the one-shot motor commands."
            self.state = "FAULT"
        elif self.app.command("MOTOR_PULSE_START", {}, quiet=True) is not None:
            self.state, self.detail = "STARTING", "Request accepted for delivery; waiting for Cube status."
        else:
            self.state, self.detail = "FAULT", "Start was blocked or could not be sent."
        self.refresh()

    def abort(self):
        if self.state not in self.ACTIVE or not self.capable():
            return
        if self.app.command("MOTOR_PULSE_ABORT", {}, quiet=True) is not None:
            self.state, self.detail = "ABORTING", "Abort sent; awaiting fresh stop confirmation."
        else:
            self.detail = "Abort was blocked or could not be sent; inspect Cube status."
        self.refresh()

    def device_status(self, data):
        self.state = data["state"]
        if data["motor_number"]:
            self.slot = data["motor_number"]
        self.detail = data["detail"]
        self.refresh()

    def rejected(self, command, reason, detail):
        self.state = "FAULT" if command == "MOTOR_PULSE_START" else "RUNNING"
        self.detail = f"{command} rejected: {reason} — {detail}"
        self.refresh()

    def set_connection(self, connected):
        if not connected:
            self.state, self.slot = "DISCONNECTED", 0
            self.detail = "Link lost; Cube watchdog and local stop must act independently."
        self.refresh()

    def update_feedback(self, rows):
        if self.slot not in (1, 2, 3):
            self.feedback.configure(text="Measured feedback: waiting for Cube slot status.", fg=T.MUTED)
            return
        row = rows[self.slot - 1]
        rpm = "—" if row.rpm is None else f"{row.rpm:+.1f} RPM"
        current = "—" if row.current_a is None else f"{row.current_a:+.2f} A"
        self.feedback.configure(text=f"Configured slot {self.slot}  |  {rpm}  |  Iq {current}  |  {row.availability}",
                                fg=T.GOOD if row.availability == "LIVE" else T.MUTED)

    def refresh(self):
        capable = self.capable()
        if not capable:
            self.status.configure(text="Unavailable: connected Cube has not advertised a reviewed one-shot profile.",
                                   fg=T.MUTED)
        else:
            color = T.GOOD if self.state == "COMPLETE" else T.BAD if self.state == "FAULT" else T.WARN
            self.status.configure(text=f"{self.state}: {self.detail}", fg=color)
        self.start_button.configure(state="normal" if capable and not self.app.battery_motion_locked and self.state not in self.ACTIVE and
                                    self.state not in ("COMPLETE", "ABORTED", "FAULT") else "disabled")
        self.abort_button.configure(state="normal" if capable and self.state in self.ACTIVE else "disabled")
