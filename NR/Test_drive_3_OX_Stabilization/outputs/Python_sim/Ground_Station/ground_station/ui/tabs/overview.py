"""Overview tab layout; feature widgets live under ``ui.features``."""
import tkinter as tk
from tkinter import ttk

from .. import theme as T
from ..features.attitude_view import CubeView
from ..features.camera_stream import LiveImageView
from ..features.motor_readings import MotorReadingsView
from ..features import (
    attitude_readouts, calibration_controls, camera_geometry_controls,
    estimator_source_controls, sensor_charts, stabilization_controls,
)
from ...telemetry.constants import AUTO_POLL_S


def build(station, notebook):
    """Place reusable telemetry and attitude features in the OVERVIEW tab."""
    station.dashboard = ttk.Frame(notebook, padding=(0, 14, 0, 0))
    notebook.add(station.dashboard, text="OVERVIEW")
    canvas = tk.Canvas(station.dashboard, bg=T.BG, highlightthickness=0,
                       borderwidth=0)
    scrollbar = ttk.Scrollbar(station.dashboard, orient="vertical", command=canvas.yview)
    canvas.configure(yscrollcommand=scrollbar.set)
    scrollbar.pack(side="right", fill="y")
    canvas.pack(side="left", fill="both", expand=True)
    root = ttk.Frame(canvas)
    content_window = canvas.create_window((0, 0), window=root, anchor="nw")
    root.bind("<Configure>", lambda _event: canvas.configure(scrollregion=canvas.bbox("all")))
    canvas.bind("<Configure>", lambda event: canvas.itemconfigure(content_window,
                                                                    width=event.width))
    station.overview_scroll_canvas = canvas
    root.columnconfigure(0, weight=1)
    root.columnconfigure(1, minsize=440)
    root.rowconfigure(1, weight=1)

    strip = tk.Frame(root, bg=T.BG)
    strip.grid(row=0, column=0, columnspan=2, sticky="ew")
    station.kpi = {}
    for key, label in (("mode", "OPERATING MODE"), ("uptime", "UPTIME"),
                       ("link", "COMM LINK"), ("full", "FULL ATTITUDE (3D)"),
                       ("yaw", "YAW ESTIMATE"), ("frames", "FRAMES RX")):
        frame, value, sub = station._kpi(strip, label)
        frame.pack(side="left", fill="x", expand=True, padx=(0, 8) if key != "frames" else 0)
        station.kpi[key] = (value, sub)

    visuals = tk.Frame(root, bg=T.BG)
    visuals.grid(row=1, column=0, sticky="nsew", pady=(10, 0), padx=(0, 10))
    visuals.columnconfigure(0, weight=1, uniform="visuals")
    visuals.columnconfigure(1, weight=1, uniform="visuals")
    attitude_panel = tk.Frame(visuals, bg=T.BG)
    attitude_panel.grid(row=0, column=0, sticky="nsew", padx=(0, 5))
    station.cube = CubeView(attitude_panel)
    station.cube.pack(fill="both", expand=True)
    station.cube.face_selected_callback = station._select_calibration_face
    calibration_controls.build(attitude_panel, station)
    stabilization_controls.build(attitude_panel, station)
    estimator_source_controls.build(attitude_panel, station)

    camera_panel = tk.Frame(visuals, bg=T.BG)
    camera_panel.grid(row=0, column=1, sticky="nsew", padx=(5, 0))
    camera_panel.columnconfigure(0, weight=1)
    camera_panel.rowconfigure(0, weight=1)
    station.image_view = LiveImageView(camera_panel)
    station.image_view.grid(row=0, column=0, sticky="nsew")
    camera_geometry_controls.build(camera_panel, station)

    right = tk.Frame(root, bg=T.BG)
    right.grid(row=1, column=1, rowspan=2, sticky="nsew", pady=(10, 0))
    right.columnconfigure(0, weight=1)
    right.columnconfigure(1, weight=1)
    attitude_readouts.build(right, station)

    motor_card, motor_body = station.card(right, "MOTOR READINGS", "measured wheel output RPM / Q current")
    motor_card.grid(row=1, column=0, columnspan=2, sticky="ew", pady=(10, 0))
    station.motor_overview_view = MotorReadingsView(motor_body)
    station.motor_overview_view.pack(fill="x")

    link, body = station.card(right, "COMMAND & LINK")
    link.grid(row=3, column=0, columnspan=2, sticky="nsew", pady=(10, 0))
    row = tk.Frame(body, bg=T.PANEL)
    row.pack(fill="x")
    ttk.Button(row, text="SEND GET_STATUS", style="Accent.TButton",
               command=station.get_status).pack(side="left")
    station.autopoll = tk.BooleanVar(value=False)
    ttk.Checkbutton(row, text=f"Auto-poll every {AUTO_POLL_S:.0f} s",
                    variable=station.autopoll).pack(side="left", padx=14)
    station.ack_label = tk.Label(body, text="Last ACK: -", bg=T.PANEL, fg=T.TEXT,
                                 font=T.mono(9), anchor="w")
    station.ack_label.pack(fill="x", pady=(10, 0))
    station.quality_label = tk.Label(body, text="", bg=T.PANEL, fg=T.MUTED,
                                     font=T.mono(9), anchor="w")
    station.quality_label.pack(fill="x", pady=(2, 0))
    tk.Label(body,
             text="ACK accepted=true confirms command acceptance only - not actuation or maneuver completion.",
             bg=T.PANEL, fg=T.FAINT, font=T.ui(8), wraplength=400, justify="left",
             anchor="w").pack(fill="x", pady=(8, 0))
    sensor_charts.build(root, station)
