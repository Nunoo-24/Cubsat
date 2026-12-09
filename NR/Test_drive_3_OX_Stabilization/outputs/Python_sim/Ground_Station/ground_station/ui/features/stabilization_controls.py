"""Stabilization face, target-axis, and preview controls."""
import tkinter as tk
from tkinter import ttk

from .. import theme as T


def build(parent, station):
    bar = tk.Frame(parent, bg=T.BG)
    bar.pack(fill="x", side="bottom", pady=(2, 0))
    station.stabilize_pick_button = ttk.Button(
        bar, text="PICK FACE", command=station._begin_stabilization_face_pick)
    station.stabilize_pick_button.pack(side="left", padx=(3, 5))
    station.stabilize_face_label = tk.Label(
        bar, textvariable=station.stabilization_face_var, width=3,
        bg=T.BG, fg=T.TEXT, font=T.ui(8, "bold"))
    station.stabilize_face_label.pack(side="left", padx=(0, 5))
    station.stabilize_axis_picker = ttk.Combobox(
        bar, textvariable=station.stabilization_axis_var,
        values=("+OX", "-OX", "+OY", "-OY", "+OZ", "-OZ"),
        state="readonly", width=5)
    station.stabilize_axis_picker.pack(side="left", padx=(0, 5))
    station.stabilize_button = ttk.Button(
        bar, text="STABILIZE", state="disabled",
        command=station._start_stabilization_target)
    station.stabilize_button.pack(side="right", padx=(4, 3))
    tk.Label(parent, textvariable=station.stabilization_preview_var,
             bg=T.BG, fg=T.FAINT, font=T.mono(7), anchor="w").pack(
                 fill="x", side="bottom", padx=4)
