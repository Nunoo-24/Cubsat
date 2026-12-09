"""Virtual cube calibration workflow controls for the attitude view."""
import tkinter as tk
from tkinter import ttk

from .. import theme as T


def build(parent, station):
    bar = tk.Frame(parent, bg=T.BG)
    bar.pack(fill="x", side="bottom", pady=(4, 0))
    station.calibration_status_label = tk.Label(
        bar, textvariable=station._calibration_status_var,
        bg=T.BG, fg=T.MUTED, font=T.ui(8))
    station.calibration_status_label.pack(side="left", padx=(4, 8))
    station.cube_calibration_status_label = tk.Label(
        bar, textvariable=station._cube_calibration_status_var,
        bg=T.BG, fg=T.MUTED, font=T.ui(7))
    station.cube_calibration_status_label.pack(side="left", padx=(0, 4))
    station.calibration_button = ttk.Button(
        bar, text="CALIBRATE", style="Accent.TButton",
        command=station._begin_face_calibration)
    station.calibration_button.pack(side="right", padx=(4, 0))
    station.calibration_save_button = ttk.Button(
        bar, text="SAVE", command=station._save_face_calibration, state="disabled")
    station.calibration_save_button.pack(side="right", padx=(4, 0))
    station._sync_calibration_ui()
