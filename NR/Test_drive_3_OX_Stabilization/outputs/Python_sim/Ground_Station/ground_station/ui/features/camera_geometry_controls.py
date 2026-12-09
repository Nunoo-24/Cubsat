"""Camera mounting-face and field-of-view controls."""
import tkinter as tk
from tkinter import ttk

from .. import theme as T


def build(parent, station):
    tools = tk.Frame(parent, bg=T.BG)
    tools.grid(row=1, column=0, sticky="ew", pady=(4, 0))
    tk.Label(tools, text="CAMERA FACE", bg=T.BG, fg=T.MUTED,
             font=T.ui(8, "bold")).pack(side="left", padx=(3, 6))
    face_picker = ttk.Combobox(
        tools, textvariable=station.camera_face_var,
        values=("+X", "-X", "+Y", "-Y", "+Z", "-Z"),
        state="readonly", width=5)
    face_picker.pack(side="left")
    face_picker.bind("<<ComboboxSelected>>", station._camera_face_changed)
    tk.Label(tools, text="HFOV°", bg=T.BG, fg=T.MUTED,
             font=T.ui(8, "bold")).pack(side="left", padx=(10, 4))
    station.camera_fov_entry = ttk.Spinbox(
        tools, from_=10.0, to=170.0, increment=0.1,
        textvariable=station.camera_fov_var, width=6)
    station.camera_fov_entry.pack(side="left")
    station.camera_fov_entry.bind("<Return>", station._camera_fov_changed)
    station.camera_fov_entry.bind("<FocusOut>", station._camera_fov_changed)
    tk.Label(tools, text="VFOV", bg=T.BG, fg=T.MUTED,
             font=T.ui(8, "bold")).pack(side="left", padx=(6, 3))
    tk.Label(tools, textvariable=station.camera_vfov_var, bg=T.BG, fg=T.TEXT,
             font=T.mono(8)).pack(side="left")
    tk.Label(tools, text="camera-frame angles; mounting roll uncalibrated",
             bg=T.BG, fg=T.FAINT, font=T.ui(7)).pack(side="left", padx=(7, 0))
    station.image_view.set_camera_face(station.camera_face_var.get())
    station.image_view.set_horizontal_fov(float(station.camera_fov_var.get()))
