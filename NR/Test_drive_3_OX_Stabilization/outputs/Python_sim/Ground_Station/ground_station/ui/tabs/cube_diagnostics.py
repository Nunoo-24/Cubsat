"""Tab display composition. Feature behavior is provided by reusable components."""
import tkinter as tk
from tkinter import ttk
from .. import theme as T
from ..features.battery_monitor import BatteryMonitorView
from ..features.motor_readings import MotorReadingsView
from ..features.motor_pulse import SingleMotorPulsePanel


def build(station, notebook):
    """Compose the CUBE DIAGNOSTICS tab using the shared window/session interface."""
    self = station
    self.diagnostics_tab = ttk.Frame(notebook, padding=14)
    notebook.add(self.diagnostics_tab, text='CUBE DIAGNOSTICS')
    d = self.diagnostics_tab
    ttk.Label(d, text="CUBE SENSOR HEALTH  |  USB / WIFI DIAGNOSTICS",
              font=T.ui(11, "bold")).pack(anchor="w")
    ttk.Label(
        d,
        text=("Read-only device health view. Shows legacy ESP-IDF/CSV diagnostics, TMTC sensor "
              "initialization/sample/bus-error status, and camera/JPEG status."),
        style="Small.TLabel", wraplength=1200, justify="left").pack(anchor="w", pady=(4, 12))
    self.battery_monitor_view = BatteryMonitorView(d)
    self.battery_monitor_view.pack(fill="x", pady=(0, 10))
    self.motor_pulse_panel = SingleMotorPulsePanel(d, self)
    self.motor_pulse_panel.pack(fill="x", pady=(0, 10))
    self.motor_diagnostics_view = MotorReadingsView(d, detailed=True)
    self.motor_diagnostics_view.pack(fill="x", pady=(0, 10))
    wrap = ttk.Frame(d)
    wrap.pack(fill="both", expand=True)
    cols = ("name", "value", "updated")
    self.diagnostic_tree = ttk.Treeview(wrap, columns=cols, show="headings")
    for col, title, width in (("name", "CUBE OUTPUT", 260), ("value", "LATEST VALUE", 720),
                              ("updated", "RECEIVED", 160)):
        self.diagnostic_tree.heading(col, text=title)
        self.diagnostic_tree.column(col, width=width, anchor="w")
    self.diagnostic_tree.tag_configure("WARN", foreground=T.WARN)
    self.diagnostic_tree.tag_configure("ERROR", foreground=T.BAD)
    scrollbar = ttk.Scrollbar(wrap, command=self.diagnostic_tree.yview)
    self.diagnostic_tree.configure(yscrollcommand=scrollbar.set)
    self.diagnostic_tree.pack(side="left", fill="both", expand=True)
    scrollbar.pack(side="right", fill="y")
    tools = ttk.Frame(d)
    tools.pack(fill="x", pady=(8, 0))
    ttk.Button(tools, text="Export motor + IMU run trace",
               command=self._export_motor_motion_trace).pack(side="right", padx=(8, 0))
    ttk.Button(tools, text="Export last 10 s raw IMU/MAG trace",
               command=self._export_sensor_trace).pack(side="right")
    ttk.Label(tools, text="Bounded session log: RPM, diagnostics, IMU, battery, commands and ACKs.",
              style="Small.TLabel").pack(side="left")
    self._seed_diagnostic_rows()
