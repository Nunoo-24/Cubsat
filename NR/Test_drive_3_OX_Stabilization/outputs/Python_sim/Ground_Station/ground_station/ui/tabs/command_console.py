"""Tab display composition. Feature behavior is provided by reusable components."""
import tkinter as tk
from tkinter import ttk
from .. import theme as T
import json
from Shared.python import tmtc_commands as V


def build(station, notebook):
    """Compose the COMMAND CONSOLE tab using the shared window/session interface."""
    self = station
    self.command_tab = ttk.Frame(notebook, padding=14)
    notebook.add(self.command_tab, text='COMMAND CONSOLE')
    d = self.command_tab
    head = ttk.Frame(d)
    head.pack(fill="x")
    ttk.Label(head, text="COMMAND LIBRARY", font=T.ui(11, "bold")).pack(side="left")
    ttk.Label(head, text="ICD 0.2 + additive ICD 0.3  |  select an entry for details",
              style="Small.TLabel").pack(side="right")
    catalog = ttk.Frame(d)
    catalog.pack(fill="x", pady=(10, 6))
    columns = ("message", "direction", "kind", "purpose")
    self.command_tree = ttk.Treeview(catalog, columns=columns, show="headings", height=8)
    for col, title, width in (("message", "MESSAGE ID", 190), ("direction", "DIRECTION", 150),
                              ("kind", "TYPE / STATUS", 200), ("purpose", "DESCRIPTION", 640)):
        self.command_tree.heading(col, text=title)
        self.command_tree.column(col, width=width, anchor="w")
    cat_scroll = ttk.Scrollbar(catalog, command=self.command_tree.yview)
    self.command_tree.configure(yscrollcommand=cat_scroll.set)
    cat_scroll.pack(side="right", fill="y")
    self.command_tree.pack(fill="x", side="left", expand=True)
    self.command_catalog = {
        "GET_STATUS": ("GS -> endpoint", "Telecommand | SENDABLE",
                       "Request application status. Payload must be exactly {}.", "{}", True),
        "ACK": ("Endpoint -> GS", "Response | READ ONLY",
                "Acknowledges a command using ref_seq and accepted. Not proof of actuation.", None, False),
        "SYSTEM_STATUS": ("Endpoint -> GS", "Telemetry | READ ONLY",
                          "Reports operating mode (initially STANDBY) and uptime_ms.", None, False),
        "ATTITUDE_DATA": ("Endpoint -> GS", "Telemetry | READ ONLY",
                          "Legacy attitude projection: yaw_rad and yaw_rate_rad_s.", None, False),
        "ATTITUDE_3D_DATA": ("Endpoint -> GS", "Telemetry | READ ONLY",
                             "ICD 0.3 full attitude: quaternion_wxyz, body_rate_rad_s and three wheel speeds.",
                             None, False),
    }
    for spec in V.COMMANDS.values():       # ICD 0.5 vocabulary: the single source for control commands
        self.command_catalog[spec.msg_id] = ("GS -> endpoint", "Telecommand | SENDABLE (ICD 0.5)", spec.summary,
                                             json.dumps(spec.example, separators=(",", ":")), True)
    self.command_catalog["CONTROL_STATUS"] = (
        "Endpoint -> GS", "Telemetry | READ ONLY (ICD 0.5)",
        "Controller mode, search state, active gains, pointing error and requested torque. "
        "Enabled per session by SET_CONTROL_TELEMETRY.", None, False)
    self.command_catalog["CAMERA_DATA"] = (
        "Endpoint -> GS", "Telemetry | READ ONLY (ICD 0.5)",
        "Camera detector result: frame size, field of view and the point pixel (or null). "
        "Not an image stream (1024-byte frame limit).", None, False)
    self.command_catalog["CAPABILITIES"] = (
        "Endpoint -> GS", "Response | READ ONLY (ICD 0.5)",
        "Answer to GET_CAPABILITIES: device kind, supported commands, rate limits, sensors, zero reference "
        "and link-loss action.", None, False)
    self.command_catalog["COMMAND_REJECTED"] = (
        "Endpoint -> GS", "Response | READ ONLY (ICD 0.5)",
        "Sent right after an ACK with accepted=false: ref_seq, reason (UNKNOWN_COMMAND, BAD_PAYLOAD, OUT_OF_RANGE, "
        "UNSUPPORTED, NOT_ALLOWED_NOW) and detail.", None, False)
    for mid, (direction, kind, purpose, _payload, _sendable) in self.command_catalog.items():
        self.command_tree.insert("", "end", iid=mid, values=(mid, direction, kind, purpose))
    self.command_tree.bind("<<TreeviewSelect>>", self._catalog_selected)

    detail = tk.Frame(d, bg=T.PANEL, highlightthickness=1, highlightbackground=T.BORDER)
    detail.pack(fill="x", pady=(0, 8))
    self.catalog_detail = tk.StringVar(value="Select a message to inspect its direction, payload and usage.")
    tk.Label(detail, textvariable=self.catalog_detail, bg=T.PANEL, fg=T.TEXT, font=T.ui(9),
             wraplength=1100, justify="left").pack(side="left", fill="x", expand=True, padx=12, pady=10)
    self.catalog_use_btn = ttk.Button(detail, text="LOAD INTO COMPOSER",
                                      command=self._load_catalog_command, state="disabled")
    self.catalog_use_btn.pack(side="right", padx=10)
    ttk.Label(d, text="FUTURE SUBSYSTEM INTERFACES (not TMTC commands yet): IMU | Magnetometer | "
                      "Motor/CAN actuator output | Calibration | Target Tracking | Attitude Control",
              style="Small.TLabel", wraplength=1300).pack(anchor="w", pady=(0, 6))

    form_outer, form = self.card(d, "MANUAL TMTC MESSAGE",
                                 "envelope generated automatically: version / seq / msg_id / t_ms / data")
    form_outer.pack(fill="x", pady=(0, 10))
    row = tk.Frame(form, bg=T.PANEL)
    row.pack(fill="x")
    tk.Label(row, text="MESSAGE ID", bg=T.PANEL, fg=T.MUTED, font=T.ui(8, "bold")).pack(side="left")
    self.msgid = tk.StringVar(value="GET_STATUS")
    ttk.Entry(row, textvariable=self.msgid, width=24).pack(side="left", padx=8)
    tk.Label(row, text="DATA (JSON OBJECT)", bg=T.PANEL, fg=T.MUTED, font=T.ui(8, "bold")).pack(
        side="left", padx=(18, 8))
    self.payload = tk.StringVar(value="{}")
    ttk.Entry(row, textvariable=self.payload).pack(side="left", fill="x", expand=True)
    ttk.Button(row, text="SEND", style="Accent.TButton", command=self.send_manual).pack(
        side="left", padx=(10, 0))

    bar = ttk.Frame(d)
    bar.pack(fill="x", pady=(0, 4))
    ttk.Label(bar, text="COMMAND TERMINAL", font=T.ui(10, "bold")).pack(side="left")
    ttk.Button(bar, text="Clear console", command=lambda: self.console.delete("1.0", "end")).pack(side="right")
    ttk.Button(bar, text="GET_STATUS  {}", style="Accent.TButton", command=self.get_status).pack(
        side="right", padx=8)
    self.console, _ = self._text_area(d, height=10)
    for tag, color in (("TX", T.INFO), ("RX", T.GOOD), ("INFO", T.MUTED)):
        self.console.tag_configure(tag, foreground=color)
    self.console.insert("end", "CUBE ADCS COMMAND CONSOLE\n", "INFO")
    self.console.insert("end", "Connect to the cube or simulator, then send GET_STATUS.\n", "INFO")
    self.console.insert("end", "Unknown command IDs receive ACK accepted=false on the Level 0 endpoint.\n\n", "INFO")
