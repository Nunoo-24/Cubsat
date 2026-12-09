"""Mission command controls and reported mode/status view."""
import tkinter as tk
from tkinter import ttk
from ...protocol import capabilities as K
from .. import theme as T
from ..widgets import Chip
from .panel_support import AXES, PATTERN_LABELS, label as _label

class MissionPanel(tk.Frame):
    """Status readout and command buttons: motion (turn, spin, return, hold), search and point-at."""

    def __init__(self, parent, app):
        super().__init__(parent, bg=T.PANEL)
        self.app = app
        self.buttons = {}                       # msg_id -> ttk.Button, enabled from the device capabilities
        top = tk.Frame(self, bg=T.PANEL)
        top.pack(fill="x")
        self.mode = Chip(top, "MODE  -", "NO DATA")
        self.mode.pack(side="left")
        self.avail = tk.Label(top, text="", bg=T.PANEL, fg=T.MUTED, font=T.ui(8, "bold"))
        self.avail.pack(side="right")
        grid = tk.Frame(self, bg=T.PANEL)
        grid.pack(fill="x", pady=(8, 0))
        grid.columnconfigure(1, weight=1)
        self.rows = {}
        for i, (key, name) in enumerate((("detail", "STATE"), ("point", "POINT"), ("error", "ERROR"), ("torque", "TORQUE"))):
            _label(grid, name).grid(row=i, column=0, sticky="w", padx=(0, 10), pady=1)
            self.rows[key] = tk.Label(grid, text="-", bg=T.PANEL, fg=T.TEXT, font=T.mono(9), anchor="w")
            self.rows[key].grid(row=i, column=1, sticky="ew")

        self._section("MOTION  (right-hand rule about the cube's own axes)")
        row = tk.Frame(self, bg=T.PANEL)
        row.pack(fill="x")
        for value, label in AXES:
            tk.Radiobutton(row, text=label, variable=app.motion_axis, value=value, bg=T.PANEL, fg=T.TEXT,
                           selectcolor=T.PANEL_2, activebackground=T.PANEL, activeforeground=T.TEXT,
                           highlightthickness=0, font=T.ui(9)).pack(side="left", padx=(0, 8))
        row = tk.Frame(self, bg=T.PANEL)
        row.pack(fill="x", pady=(6, 0))
        _label(row, "DELTA \u00B0").pack(side="left")
        ttk.Entry(row, textvariable=app.turn_delta, width=6).pack(side="left", padx=(6, 12))
        _label(row, "RATE \u00B0/s").pack(side="left")
        ttk.Entry(row, textvariable=app.turn_rate, width=6).pack(side="left", padx=(6, 12))
        self._button(row, "TURN_BY", "TURN BY", app.turn_by_from_ui, "Accent.TButton")
        row = tk.Frame(self, bg=T.PANEL)
        row.pack(fill="x", pady=(6, 0))
        _label(row, "SPIN \u00B0/s").pack(side="left")
        ttk.Entry(row, textvariable=app.spin_rate, width=6).pack(side="left", padx=(6, 12))
        self._button(row, "SPIN", "SPIN", app.spin_from_ui)
        row = tk.Frame(self, bg=T.PANEL)
        row.pack(fill="x", pady=(6, 0))
        self._button(row, "RETURN_TO_ZERO", "RETURN TO ZERO", app.return_to_zero)
        self._button(row, "HOLD", "HOLD", app.hold, pad=(8, 0))
        self.limits = tk.Label(self, text="", bg=T.PANEL, fg=T.FAINT, font=T.ui(8), anchor="w", justify="left")
        self.limits.pack(fill="x", pady=(6, 0))

        self._section("SEARCH FOR THE POINT  (yaw circle: vertical axis, pitch circle: horizontal axis)")
        row = tk.Frame(self, bg=T.PANEL)
        row.pack(fill="x")
        for value, label, _hint in PATTERN_LABELS:
            tk.Radiobutton(row, text=label, variable=app.search_pattern, value=value, bg=T.PANEL,
                           fg=T.TEXT, selectcolor=T.PANEL_2, activebackground=T.PANEL, activeforeground=T.TEXT,
                           highlightthickness=0, font=T.ui(9)).pack(side="left", padx=(0, 8))
        row = tk.Frame(self, bg=T.PANEL)
        row.pack(fill="x", pady=(4, 0))
        _label(row, "RATE \u00B0/s").pack(side="left")
        ttk.Entry(row, textvariable=app.search_rate, width=6).pack(side="left", padx=(6, 14))
        _label(row, "ELEVATION \u00B0").pack(side="left")
        ttk.Entry(row, textvariable=app.search_elev, width=6).pack(side="left", padx=(6, 0))
        row = tk.Frame(self, bg=T.PANEL)
        row.pack(fill="x", pady=(6, 0))
        self._button(row, "SEARCH_START", "START SEARCH", app.search_start_from_ui, "Accent.TButton")
        self._button(row, "SEARCH_STOP", "STOP SEARCH", app.search_stop, pad=(8, 0))

        self._section("POINT THE CUBE  (azimuth 0 = +X, +90 = +Y)")
        row = tk.Frame(self, bg=T.PANEL)
        row.pack(fill="x")
        _label(row, "AZIMUTH \u00B0").pack(side="left")
        ttk.Entry(row, textvariable=app.point_az, width=7).pack(side="left", padx=(6, 14))
        _label(row, "ELEVATION \u00B0").pack(side="left")
        ttk.Entry(row, textvariable=app.point_el, width=7).pack(side="left", padx=(6, 0))
        row = tk.Frame(self, bg=T.PANEL)
        row.pack(fill="x", pady=(6, 0))
        self._button(row, "POINT_AT", "POINT CUBE AT", app.point_at_from_ui)
        self.note = tk.Label(self, text="", bg=T.PANEL, fg=T.FAINT, font=T.ui(8), wraplength=310, justify="left", anchor="w")
        self.note.pack(fill="x", pady=(10, 0))

    def _button(self, row, msg_id, text, command, style="TButton", pad=(0, 0)):
        button = ttk.Button(row, text=text, style=style, command=command)
        button.pack(side="left", padx=pad)
        self.buttons[msg_id] = button

    def _section(self, title):
        tk.Frame(self, bg=T.BORDER, height=1).pack(fill="x", pady=(8, 4))
        _label(self, title, wraplength=320, justify="left").pack(anchor="w", pady=(0, 2))

    def refresh(self):
        app = self.app
        caps = app.caps
        diagnostic_console = app.transport_var.get() == "USB Cable / cubo diagnostics"
        for msg_id, button in self.buttons.items():          # only what the device reports it can do
            safety_action = msg_id in {"HOLD", "SEARCH_STOP"}
            locked_motion = app.battery_motion_locked and not safety_action
            button.configure(state="normal" if app.connected and K.supports(caps, msg_id) and
                             not locked_motion else "disabled")
        turn = K.limit(caps, "turn_rate_deg_s", (1.0, 90.0))
        spin = K.limit(caps, "spin_rate_deg_s", (-90.0, 90.0))
        self.limits.configure(text=f"{caps.device}:  turn rate {turn[0]:g} to {turn[1]:g} \u00B0/s   "
                                   f"spin rate {spin[0]:g} to {spin[1]:g} \u00B0/s")
        if diagnostic_console and app.connected:
            self.mode.set("USB DIAGNOSTICS ONLY", "NO DATA")
            self.limits.configure(text="No TMTC capabilities received; actuator commands remain disabled.")
            self.note.configure(text=("The cube is physically connected, but this firmware sends ESP-IDF log text "
                                      "on USB, not CONTROL_STATUS, ATTITUDE_DATA, ATTITUDE_3D_DATA, CAMERA_DATA "
                                      "or CAPABILITIES. See CUBE DIAGNOSTICS for the outputs it does provide."))
            for label in self.rows.values():
                label.configure(text="not in USB logs", fg=T.MUTED)
            self.avail.configure(text=f"{app.cubo_line_count:,} diagnostic lines received")
            return
        control = app.control if app.connected else None
        if not app.connected:
            self.mode.set("NOT CONNECTED", "DISCONNECTED")
            note = "Connect to a cube or a simulator started with --profile webcam3d to control it."
        elif app.control_supported is False:
            self.mode.set("NO CONTROL INTERFACE", "DISCONNECTED")
            note = "This device rejected control commands (ACK accepted=false). A simulator needs --profile webcam3d."
        elif control is None:
            self.mode.set("WAITING FOR STATUS", "NO DATA")
            note = "Waiting for the first CONTROL_STATUS packet."
        else:
            self.mode.set(f"MODE  {control['mode']}", MODE_STATE.get(control["mode"], "NO DATA"))
            note = ("ACK accepted=true means the command was applied by the device, not that the "
                    "manoeuvre has finished. Watch STATE and ERROR.")
        extras = [K.zero_note(caps)]
        if app.battery_motion_locked:
            extras.append("CRITICAL LOW BATTERY: motion commands locked; STOP/HOLD actions remain available.")
        if app.last_rejection is not None:
            extras.append("Last rejection: {0} - {1} ({2})".format(*app.last_rejection))
        self.note.configure(text="  ".join(t for t in [note] + extras if t))
        if control is None:
            for label in self.rows.values():
                label.configure(text="-")
            self.avail.configure(text="")
            return
        point = "VISIBLE in the camera" if control["point_visible"] else "not visible"
        self.rows["detail"].configure(text=control["detail"] + (f"  [{control['search_pattern']}]"
                                      if control["search_pattern"] != "NONE" else ""))
        self.rows["point"].configure(text=point, fg=T.GOOD if control["point_visible"] else T.TEXT)
        self.rows["error"].configure(text=f"{control['error_rad'] * 57.29578:6.2f}\u00B0")
        t = control["requested_motor_torque_nm"]
        self.rows["torque"].configure(text="  ".join(f"{x:+.4f}" for x in t) + " N\u00B7m" +
                                      ("   WHEEL LIMIT" if control["wheel_limited"] else ""),
                                      fg=T.WARN if control["wheel_limited"] else T.TEXT)
        self.avail.configure(text=app.availability_text("control"))
