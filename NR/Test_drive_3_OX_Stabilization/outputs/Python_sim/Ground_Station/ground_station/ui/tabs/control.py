"""Control tab composition with persistent PID and motor-control panels."""
import tkinter as tk
from tkinter import ttk

from .. import theme as T
from ..features.pid_controls import TuningPanel
from ..features.mission_controls import MissionPanel
from ..features.motor_check import MotorTestPanel
from ..features.camera_stream import CameraView
from ..features.wheel_rpm_control import WheelRpmControlPanel


def build(station, notebook):
    """Compose the Control tab and keep all sections reachable on short screens."""
    station.control_tab = ttk.Frame(notebook, padding=(0, 14, 0, 0))
    notebook.add(station.control_tab, text="CONTROL")

    canvas = tk.Canvas(station.control_tab, bg=T.BG, highlightthickness=0,
                       borderwidth=0)
    scrollbar = ttk.Scrollbar(station.control_tab, orient="vertical",
                              command=canvas.yview)
    canvas.configure(yscrollcommand=scrollbar.set)
    scrollbar.pack(side="right", fill="y")
    canvas.pack(side="left", fill="both", expand=True)

    content = ttk.Frame(canvas)
    content_window = canvas.create_window((0, 0), window=content, anchor="nw")
    content.bind("<Configure>",
                 lambda _event: canvas.configure(scrollregion=canvas.bbox("all")))
    canvas.bind("<Configure>",
                lambda event: canvas.itemconfigure(content_window,
                                                    width=event.width))
    station.control_scroll_canvas = canvas
    station.control_content = content

    # Keep PID tuning visible at the upper left and give the three RPM plots a
    # wide, vertical stack at the upper right. Short displays can scroll the
    # lower mission/camera/motor-check sections without losing PID or RPM.
    content.columnconfigure(0, minsize=490, weight=3, uniform="control-columns")
    content.columnconfigure(1, minsize=330, weight=2, uniform="control-columns")
    content.columnconfigure(2, minsize=330, weight=2, uniform="control-columns")
    content.rowconfigure(0, weight=1)

    tuning, tuning_body = station.card(
        content, "PID TUNING", "vertical sliders  |  simulator presets are not hardware tuning")
    tuning.grid(row=0, column=0, sticky="nsew", padx=(0, 10))
    station.tuning_panel = TuningPanel(tuning_body, station, popout_button=True)
    station.tuning_panel.pack(fill="both", expand=True)
    station.panels.append(station.tuning_panel)

    rpm_control, rpm_body = station.card(
        content, "THREE-AXIS RPM CONTROL",
        "target and independent measured feedback  |  limit ±3000 RPM")
    rpm_control.grid(row=0, column=1, columnspan=2, sticky="nsew")
    station.motor_rpm_panel = WheelRpmControlPanel(rpm_body, station)
    station.motor_rpm_panel.pack(fill="both", expand=True)

    mission, mission_body = station.card(
        content, "MISSION CONTROL", "commands from the ICD 0.5 vocabulary")
    mission.grid(row=1, column=0, sticky="nsew", padx=(0, 10), pady=(10, 0))
    station.mission_panel = MissionPanel(mission_body, station)
    station.mission_panel.pack(fill="both", expand=True)
    station.panels.append(station.mission_panel)

    camera, camera_body = station.card(content, "CAMERA", "what the Cube sees")
    camera.grid(row=1, column=1, columnspan=2, sticky="nsew", pady=(10, 0))
    station.camera_view = CameraView(camera_body)
    station.camera_view.pack(fill="both", expand=True)

    motor_check, motor_check_body = station.card(
        content, "MOTOR CHECK",
        "hardware-only sequence  |  motors 1, 2 and 3 for one second each")
    motor_check.grid(row=2, column=0, columnspan=3, sticky="ew", pady=(10, 0))
    station.motor_test_panel = MotorTestPanel(motor_check_body, station)
    station.motor_test_panel.pack(fill="both", expand=True)
    station.panels.append(station.motor_test_panel)
