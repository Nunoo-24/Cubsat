"""PID gain sliders and local/Cube preset controls."""
import tkinter as tk
from tkinter import ttk
from ...protocol import capabilities as K
from ...features.pid import gain_control as C
from .. import theme as T
from ..widgets import Chip
from .panel_support import label as _label

class TuningPanel(tk.Frame):
    """Six vertical sliders (Kp, Ki, Kd and three limits) with presets."""

    def __init__(self, parent, app, popout_button=False):
        super().__init__(parent, bg=T.PANEL)
        self.app = app
        self.preset_buttons = {}
        self.preset_row = tk.Frame(self, bg=T.PANEL)
        self.preset_row.pack(fill="x")
        self.rebuild_presets()
        tk.Label(self, textvariable=app.preset_text, bg=T.PANEL, fg=T.MUTED, font=T.ui(9), justify="left",
                 anchor="w", wraplength=520).pack(fill="x", pady=(8, 0))

        device = ttk.LabelFrame(self, text="CUBE-STORED PID PRESETS (up to five)")
        device.pack(fill="x", pady=(8, 0))
        device.columnconfigure(0, weight=1, uniform="device-preset-actions")
        device.columnconfigure(1, weight=1, uniform="device-preset-actions")
        self.device_preset_picker = ttk.Combobox(device, textvariable=app.device_pid_selection,
                                                 values=(), state="readonly", width=20)
        self.device_preset_picker.grid(row=0, column=0, padx=(6, 3), pady=6, sticky="ew")
        self.device_refresh_button = ttk.Button(device, text="REFRESH",
                                                command=app.get_device_pid_presets)
        self.device_refresh_button.grid(row=0, column=1, padx=(3, 6), pady=6, sticky="ew")
        self.device_activate_button = ttk.Button(device, text="ACTIVATE SELECTED",
                                                 command=app.activate_device_pid_preset)
        self.device_activate_button.grid(row=1, column=0, padx=(6, 3), pady=(0, 6), sticky="ew")
        self.device_delete_button = ttk.Button(device, text="DELETE",
                                               command=app.delete_device_pid_preset)
        self.device_delete_button.grid(row=1, column=1, padx=(3, 6), pady=(0, 6), sticky="ew")
        self.device_save_button = ttk.Button(device, text="EDIT / SAVE RPM GAINS",
                                             command=app.save_device_pid_preset_from_ui)
        self.device_save_button.grid(row=2, column=0, columnspan=2, padx=6, pady=(0, 6), sticky="ew")
        ttk.Label(device, textvariable=app.device_pid_status, style="Small.TLabel").grid(
            row=3, column=0, columnspan=2, padx=6, pady=(0, 6), sticky="w")

        row = tk.Frame(self, bg=T.PANEL)
        row.pack(fill="both", expand=True, pady=(10, 0))
        for s in C.SLIDERS:
            col = tk.Frame(row, bg=T.PANEL)
            col.pack(side="left", fill="y", expand=True, padx=4)
            _label(col, s.label, fg=T.TEXT, size=9).pack()
            tk.Scale(col, orient="vertical", from_=s.maximum, to=s.minimum, resolution=s.resolution,
                     variable=app.gain_vars[s.key], showvalue=False, length=220, width=20, sliderlength=30,
                     bg=T.PANEL, fg=T.TEXT, troughcolor=T.PANEL_2, activebackground=T.ACCENT,
                     highlightthickness=0, bd=0, relief="flat",
                     command=lambda _v: app.on_gain_changed()).pack(pady=(6, 4))
            tk.Label(col, textvariable=app.gain_text[s.key], bg=T.PANEL, fg=T.ACCENT, font=T.mono(11, "bold")).pack()
            _label(col, s.unit, size=7).pack()

        self.estimate = tk.Label(self, text="", bg=T.PANEL, fg=T.TEXT, font=T.mono(9), anchor="w")
        self.estimate.pack(fill="x", pady=(10, 0))
        self.quality = tk.Label(self, text="", bg=T.PANEL, font=T.ui(9, "bold"), anchor="w")
        self.quality.pack(fill="x")
        self.active = tk.Label(self, text="", bg=T.PANEL, fg=T.MUTED, font=T.mono(8), anchor="w", justify="left",
                               wraplength=520)
        self.active.pack(fill="x", pady=(4, 0))
        bar = tk.Frame(self, bg=T.PANEL)
        bar.pack(fill="x", pady=(8, 0))
        self.apply_button = ttk.Button(bar, text="APPLY TO DEVICE", style="Accent.TButton", command=app.apply_gains)
        self.apply_button.pack(side="left")
        self.live_button = ttk.Checkbutton(bar, text="Live (send while dragging)", variable=app.gain_live)
        self.live_button.pack(side="left", padx=14)
        self.sync = Chip(bar, "-", "NO DATA")
        self.sync.pack(side="right")
        if popout_button:
            ttk.Button(bar, text="POP OUT", command=app.popout_tuning).pack(side="right", padx=(0, 8))

    def rebuild_presets(self):
        """Built-in presets (measured on the simulator only), the user's presets, and SAVE AS PRESET."""
        for child in self.preset_row.winfo_children():
            child.destroy()
        self.preset_buttons = {}
        _label(self.preset_row, "PRESETS").grid(row=0, column=0, sticky="w", pady=(0, 3))
        for index, p in enumerate(C.PRESETS + tuple(self.app.user_presets)):      # wrap after 3 buttons
            self.preset_buttons[p.name] = ttk.Button(self.preset_row, text=p.name, style="Preset.TButton",
                                                     command=lambda n=p.name: self.app.apply_preset(n))
            self.preset_buttons[p.name].grid(row=1 + index // 3, column=index % 3, sticky="ew", padx=(0, 4), pady=(0, 4))
        ttk.Button(self.preset_row, text="SAVE AS PRESET", style="Preset.TButton",
                   command=self.app.save_preset_from_ui).grid(row=0, column=2, sticky="e", pady=(0, 3))

    def rebuild_device_presets(self):
        names = tuple(p["name"] for p in self.app.device_pid_presets)
        self.device_preset_picker.configure(values=names)
        supported = self.app.connected and K.supports(self.app.caps, "GET_PID_PRESETS")
        selected = self.app.device_pid_selection.get()
        has_selection = selected in names
        stabilization_active = (self.app.stabilization_device_status is not None and
            self.app.stabilization_device_status["state"] in ("QUEUED", "RUNNING", "STABILIZED"))
        self.device_refresh_button.configure(state="normal" if supported else "disabled")
        self.device_activate_button.configure(state="normal" if has_selection and not stabilization_active and not self.app.battery_motion_locked and
                                              K.supports(self.app.caps, "ACTIVATE_PID_PRESET") else "disabled")
        self.device_delete_button.configure(state="normal" if has_selection and not stabilization_active and K.supports(self.app.caps, "DELETE_PID_PRESET") else "disabled")
        self.device_save_button.configure(state="normal" if supported and not stabilization_active and not self.app.battery_motion_locked and
                                          K.supports(self.app.caps, "SAVE_PID_PRESET") else "disabled")

    def refresh(self):
        app = self.app
        diagnostic_console = app.transport_var.get() == "USB Cable / cubo diagnostics"
        stabilization_active = (app.stabilization_device_status is not None and
            app.stabilization_device_status["state"] in ("QUEUED", "RUNNING", "STABILIZED"))
        can_tune = (app.connected and not app.battery_motion_locked and not stabilization_active and
                    K.supports(app.caps, "SET_CONTROL_GAINS"))
        self.apply_button.configure(state="normal" if can_tune else "disabled")
        self.live_button.configure(state="normal" if can_tune else "disabled")
        self.rebuild_device_presets()
        v = app.slider_values()
        wn, zeta = C.estimate_response(v["kp_nm_rad"], v["kd_nm_s_rad"])
        text, state = C.damping_label(zeta)
        self.estimate.configure(text=f"Linear estimate (I = {C.NOMINAL_INERTIA_KG_M2:.3f} kg\u00B7m\u00B2):  "
                                     f"\u03C9n \u2248 {wn:.2f} rad/s   \u03B6 \u2248 {zeta:.2f}")
        self.quality.configure(text=text, fg=T.STATE_COLORS[state][1])
        control = app.control if app.connected else None
        if control is None:
            if diagnostic_console and app.connected:
                self.active.configure(text=("Active on cube: unavailable. USB carries ESP-IDF diagnostics only; "
                                            "the slider values and response estimate below are local, not cube gains."))
                self.sync.set("NO TMTC DATA", "NO DATA")
            else:
                self.active.configure(text="Active on device: - (connect to a cube or simulator with a control interface)")
                self.sync.set("NOT CONNECTED", "NO DATA")
            return
        g = control["gains"]
        self.active.configure(text="Active on device:  Kp {kp_nm_rad:.3f}  Ki {ki_nm_per_rad_s:.3f}  Kd {kd_nm_s_rad:.3f}  "
                                   "torque {max_torque_nm:.3f}  slew {max_reference_rate_deg_s:.0f}\u00B0/s  "
                                   "wheel {max_wheel_rad_s:.0f}".format(**g))
        gm = C.gains_message(v)
        synced = all(abs(gm[k] - g[k]) < 1e-3 * max(1.0, abs(g[k])) + 1e-6 for k in gm)
        self.sync.set("IN SYNC" if synced else "NOT APPLIED", "LIVE" if synced else "STALE")
