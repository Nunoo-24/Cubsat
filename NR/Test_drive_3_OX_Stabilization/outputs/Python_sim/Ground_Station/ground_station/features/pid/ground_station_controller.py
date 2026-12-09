"""Ground Station PID gain and preset application workflow."""
from __future__ import annotations
import tkinter as tk
from tkinter import messagebox, simpledialog
from ...protocol import capabilities as K
from . import gain_control as C
from .presets import MAX_PRESETS


class PidControllerMixin:

    def slider_values(self):
        out = {}
        for spec in C.SLIDERS:
            try:
                out[spec.key] = float(self.gain_vars[spec.key].get())
            except (tk.TclError, ValueError):
                out[spec.key] = spec.minimum
        return out

    def apply_gains(self):
        if self.connected and self.stabilization_device_status is not None and \
                self.stabilization_device_status["state"] in ("QUEUED", "RUNNING", "STABILIZED"):
            self.device_pid_status.set("Cube control updates are locked while stabilization is active")
            return None
        if self._live_job is not None:
            self.after_cancel(self._live_job)
            self._live_job = None
        return self.set_control_gains(**C.gains_message(self.slider_values()))

    def reload_user_presets(self):
        """(Re)load the user's saved presets and refresh every tuning panel's button row."""
        self.user_presets, warnings = C.load_user_presets(self.presets_path)
        for warning in warnings:
            self._log("WARN", warning)
        for panel in self.panels:
            if hasattr(panel, "rebuild_presets"):
                panel.rebuild_presets()

    def save_preset_from_ui(self):
        name = simpledialog.askstring("Save preset", "Name for the current slider values "
                                      f"(1 to {C.MAX_NAME_LENGTH} characters):", parent=self)
        if name is None:
            return
        try:
            C.save_user_preset(self.presets_path, name.strip(), C.gains_message(self.slider_values()))
        except (ValueError, OSError) as error:
            self._log("ERROR", f"Preset not saved: {error}")
            messagebox.showerror("Preset not saved", str(error))
            return
        self._log("INFO", f"Saved preset {name.strip()!r} to {self.presets_path}")
        self.reload_user_presets()

    def get_device_pid_presets(self, quiet=True):
        if not self.connected or not K.supports(self.caps, "GET_PID_PRESETS"):
            self.device_pid_status.set("Cube preset storage is not advertised by this device")
            return None
        return self.command("GET_PID_PRESETS", {}, quiet=quiet)

    def save_device_pid_preset_from_ui(self):
        if not K.supports(self.caps, "SAVE_PID_PRESET"):
            self.device_pid_status.set("Cube preset saving is not advertised by this device")
            return
        if self.stabilization_device_status is not None and self.stabilization_device_status["state"] in ("QUEUED", "RUNNING", "STABILIZED"):
            self.device_pid_status.set("Stop Cube stabilization before editing RPM PID presets")
            return
        selected = self.device_pid_selection.get()
        current = next((p["configuration"] for p in self.device_pid_presets
                        if p["name"] == selected), {})
        name = simpledialog.askstring("Save Cube RPM PID preset",
            "Name for this Cube-stored RPM PID preset (use the selected name to replace it):",
            initialvalue=selected or "BALANCED", parent=self)
        if name is None:
            return
        name = name.strip()
        fields = (
            ("kp_rpm_per_rad", "Kp (RPM/rad)"),
            ("ki_rpm_per_rad_s", "Ki (RPM/(rad*s))"),
            ("kd_rpm_s_per_rad", "Kd (RPM*s/rad)"),
        )
        gains = {}
        for key, label in fields:
            value = simpledialog.askfloat("Cube RPM PID gains", label,
                initialvalue=float(current.get(key, {"kp_rpm_per_rad": .08,
                    "ki_rpm_per_rad_s": 0.0, "kd_rpm_s_per_rad": .06}[key])),
                minvalue=0.0, maxvalue=6000.0, parent=self)
            if value is None:
                return
            gains[key] = value
        data = {"name": name, **gains}
        if not any(p["name"] == name for p in self.device_pid_presets) and len(self.device_pid_presets) >= MAX_PRESETS:
            messagebox.showerror("Cube preset catalog full", "The Cube stores at most five PID presets. Delete one first.")
            return
        self.command("SAVE_PID_PRESET", data)

    def activate_device_pid_preset(self):
        name = self.device_pid_selection.get()
        if not name:
            return
        if self.stabilization_device_status is not None and self.stabilization_device_status["state"] in ("QUEUED", "RUNNING", "STABILIZED"):
            self.device_pid_status.set("Stop Cube stabilization before changing its active RPM PID")
            return
        self.command("ACTIVATE_PID_PRESET", {"name": name})

    def delete_device_pid_preset(self):
        name = self.device_pid_selection.get()
        if not name:
            return
        if self.stabilization_device_status is not None and self.stabilization_device_status["state"] in ("QUEUED", "RUNNING", "STABILIZED"):
            self.device_pid_status.set("Stop Cube stabilization before deleting RPM PID presets")
            return
        self.command("DELETE_PID_PRESET", {"name": name})

    def apply_preset(self, name):
        preset = next(p for p in C.PRESETS + tuple(self.user_presets) if p.name == name)
        self._suppress_live = True
        for key, value in preset.gains.items():
            self.gain_vars[key].set(value)
        self.update_idletasks()                   # flush the slider callbacks while suppressed
        self._suppress_live = False
        self.preset_text.set(f"{name}: {preset.blurb}")
        if self.connected and K.supports(self.caps, "SET_CONTROL_GAINS"):
            self.apply_gains()
        else:
            self.preset_text.set(f"{name}: {preset.blurb}  (not sent - connect to a device with a control interface)")

    def on_gain_changed(self):
        if self._suppress_live:
            return
        if self.connected and self.stabilization_device_status is not None and \
                self.stabilization_device_status["state"] in ("QUEUED", "RUNNING", "STABILIZED"):
            return
        values = C.gains_message(self.slider_values())
        match = next((p for p in C.PRESETS if all(abs(p.gains[k] - values[k]) < 1e-6 for k in values)), None)
        self.preset_text.set(f"{match.name}: {match.blurb}" if match else
                             "Custom slider values. Press APPLY, or enable Live to send while dragging.")
        if self.gain_live.get() and self.connected and K.supports(self.caps, "SET_CONTROL_GAINS"):
            if self._live_job is not None:
                self.after_cancel(self._live_job)
            self._live_job = self.after(150, self.apply_gains)
