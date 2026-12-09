"""Estimator sensor-source selection controls."""
import tkinter as tk
from tkinter import ttk

from .. import theme as T


def build(parent, station):
    bar = tk.Frame(parent, bg=T.BG)
    bar.pack(fill="x", side="bottom", padx=3, pady=(2, 0))
    tk.Label(bar, text="ESTIMATOR ABLATIONS", bg=T.BG, fg=T.MUTED,
             font=T.ui(7, "bold")).pack(side="left", padx=(0, 5))
    station.estimator_source_controls = {}
    for key, label in (("gyro_enabled", "Gyro"), ("magnetometer_enabled", "Mag"),
                       ("camera_enabled", "Camera")):
        control = ttk.Checkbutton(
            bar, text=label, variable=station.estimator_source_vars[key],
            command=station._estimator_sources_changed)
        control.pack(side="left", padx=(0, 4))
        station.estimator_source_controls[key] = control
    station.estimator_sources_status_label = tk.Label(
        parent, textvariable=station.estimator_sources_status_var,
        bg=T.BG, fg=T.FAINT, font=T.ui(7), anchor="w", justify="left", wraplength=490)
    station.estimator_sources_status_label.pack(fill="x", side="bottom", padx=4)
    station._refresh_estimator_sources_controls()
