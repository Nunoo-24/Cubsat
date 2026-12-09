"""Cube ADCS Ground Station - TCP, TMTC serial, or read-only cubo diagnostics.

Run from the repository root: python -m Ground_Station.ground_station [--host H] [--port P]

The GS drives a cube or the simulator with the ICD 0.5 command vocabulary (tmtc_commands.py).
The command console can send other message IDs for protocol exploration; a device rejects
unknown commands with ACK accepted=false.

Availability rules (ICD 0.2 section 5, ICD 0.3): "no data" until the first valid
packet of the current connection, "stale" once the GS-local receive age reaches
500 ms, "disconnected" when the session closes. Sender t_ms is never compared
with the local clock.
"""
from __future__ import annotations

import argparse
import json
import math
import queue
import threading
import time
import tkinter as tk
from collections import deque
from datetime import datetime
from tkinter import filedialog, messagebox, ttk

from Shared.python import tmtc_commands as V
from Shared.python.tmtc_protocol import (
    MAX_WIRE_INTEGER, create_message, encode_message,
    validate_wire_integer, validate_attitude_3d,
)
from ..protocol import capabilities as K
from ..features.camera.frame_assembler import CameraFrameAssembler
from ..features.sensors.battery_monitor import (BatteryTelemetryFreshnessGate,
                                                BatteryWarningPopupGate,
                                                CriticalBatteryMotionLock,
                                                critical_battery_blocks_command,
                                                low_battery_popup_text)
from ..telemetry.sensor_validation import (nearest_magnetometer_field, validate_imu_data,
                                           validate_mag_data, validate_battery_data, validate_motor_diagnostics,
                                           validate_motor_poll_timing, validate_sensor_status,
                                           validate_link_status, sensor_read_summary)
from ..features.event_log.sensor_trace import write_sensor_trace
from ..features.pid import gain_control as C
from ..features.pid.presets import (MAX_PRESETS, validate_pid_presets,
                                    validate_pid_preset_status)
from ..features.motor_check.three_motor_check import device_supports_motor_check, max_power_for_next_run
from ..features.motors.motion_trace import append_motion_record, new_motion_trace, write_motion_trace
from ..features.motors.telemetry_model import MotorTelemetryModel
from ..features.motors.rpm_plot_model import WheelRpmPlotModel
from ..telemetry.motor_validation import (validate_motor_speeds,
                                          validate_motor_feedback_timeout_status)
from . import theme as T
from ..visualization.attitude_math import euler_zyx
from ..features.calibration.virtual_cube_calibration import (
    AttitudeTracker, CalibrationError, FaceCalibrationSession,
    default_calibration_path, estimate_attitude,
)
from ..features.estimator.source_selection import (
    DEFAULT_SOURCES, SourceStatusReadback,
)
from .features.panel_support import MODE_STATE
from .features.pid_controls import TuningPanel
from ..transports.legacy_usb_console import (
    parse_cubo_log_line, parse_sensor_csv_record, parse_usb_image_frame,
)
from ..transports.usb_serial_tmtc import serial_ports
from .widgets import Chip
from ..telemetry.constants import AUTO_POLL_S, MAX_TELEMETRY_ROWS
from ..application.session_controller import ConnectionManagerMixin, SessionController
from ..features.calibration.workflow import CalibrationWorkflowMixin
from ..features.estimator.source_controller import EstimatorSourceControllerMixin
from ..features.stabilization.ground_station_controller import StabilizationControllerMixin
from ..features.camera.geometry_controller import CameraGeometryControllerMixin
from ..features.pid.ground_station_controller import PidControllerMixin
from ..features.mission.command_controller import MissionCommandControllerMixin

STALE_AFTER_S = 0.5
WINDOW_S = 20.0
TCP_HEARTBEAT_S = 2.0
# Allow sparse Wi-Fi frame bursts to keep the TCP session alive. Sensor
# availability still ages to STALE after STALE_AFTER_S.
TCP_IDLE_TIMEOUT_S = 30.0
MAX_LOG_LINES = 2000
RAD2DEG = 180.0 / math.pi
READ_ONLY_COMMANDS = frozenset({
    "GET_CAPABILITIES", "GET_STATUS", "GET_PID_PRESETS",
    "GET_MOTOR_FEEDBACK_TIMEOUT",
    "GET_STABILIZATION_STATUS", "GET_ESTIMATOR_SOURCES", "GET_MOTEUS_CONFIG",
})
CUBO_UNAVAILABLE_DIAGNOSTICS = {
    "Battery voltage": "Waiting for D0 divider telemetry over USB",
    "Battery ADC pin": "Waiting for D0 ADC telemetry over USB",
    "MCP2518FD SPI": "Waiting for startup probe",
    "IMU accelerometer (instant, m/s²)": "Waiting for IMU CSV records over USB",
    "IMU gyroscope (instant, rad/s)": "Waiting for IMU CSV records over USB",
    "IMU gyro calibration bias (sensor frame, rad/s)": "Unavailable until virtual-cube calibration is accepted",
    "Magnetometer field (instant, T)": "Not emitted by current firmware over USB",
    "Motor bus voltage (drive telemetry)": "Waiting for MCP2518FD/CAN motor telemetry",
    "Camera target": "Waiting for a decoded camera frame",
    "Camera image stream": "Waiting for JPEG frames over USB",
    "Camera pixel level": "Waiting for a decoded JPEG frame",
    "TMTC IMU init": "Waiting for SENSOR_STATUS telemetry",
    "TMTC IMU read": "Waiting for SENSOR_STATUS telemetry",
    "TMTC IMU samples / errors": "Waiting for SENSOR_STATUS telemetry",
    "TMTC magnetometer init": "Waiting for SENSOR_STATUS telemetry",
    "TMTC magnetometer read": "Waiting for SENSOR_STATUS telemetry",
    "TMTC magnetometer samples / errors": "Waiting for SENSOR_STATUS telemetry",
    "TMTC IMU init stage": "Waiting for SENSOR_STATUS telemetry",
    "Sensor observation schedule": "Waiting for SENSOR_STATUS telemetry",
    "IMU read timing": "Waiting for SENSOR_STATUS telemetry",
    "Magnetometer read timing": "Waiting for SENSOR_STATUS telemetry",
    "MPU probe @0x68": "Waiting for SENSOR_STATUS telemetry",
    "MPU probe @0x69": "Waiting for SENSOR_STATUS telemetry",
    "Cube Wi-Fi link": "Waiting for LINK_STATUS telemetry",
    "Cube Wi-Fi RSSI": "Waiting for LINK_STATUS telemetry",
}


def envelope(seq, msg_id, data):
    return encode_message(create_message(seq, msg_id, data))


def validate_ack(data):
    validate_wire_integer(data.get("ref_seq"), "ACK.ref_seq")
    if type(data.get("accepted")) is not bool:
        raise ValueError("ACK.accepted must be Boolean.")


def validate_system_status(data):
    mode = data.get("mode")
    if not isinstance(mode, str) or not mode.strip():
        raise ValueError("SYSTEM_STATUS.mode must be a non-empty string.")
    validate_wire_integer(data.get("uptime_ms"), "SYSTEM_STATUS.uptime_ms")


def validate_attitude_legacy(data):
    if not isinstance(data, dict) or set(data) != {"yaw_rad", "yaw_rate_rad_s"}:
        raise ValueError("Invalid ATTITUDE_DATA keys.")
    for key in data:
        if type(data[key]) not in (int, float) or not math.isfinite(data[key]):
            raise ValueError(f"Invalid {key}.")
    if not -math.pi <= data["yaw_rad"] < math.pi:
        raise ValueError("yaw_rad outside [-pi, pi).")


class GroundStation(CalibrationWorkflowMixin, EstimatorSourceControllerMixin,
                    StabilizationControllerMixin, CameraGeometryControllerMixin,
                    PidControllerMixin, MissionCommandControllerMixin,
                    ConnectionManagerMixin, tk.Tk):
    def __init__(self, host="127.0.0.1", port=5000, transport="tcp",
                 serial_port="", baudrate=115200, auto_connect=False,
                 calibration_path=None, read_only=False):
        super().__init__()
        T.init_fonts(self)
        self.read_only = bool(read_only)
        title = "CUBE ADCS  |  GROUND STATION"
        self.title(f"{title}  |  READ ONLY" if self.read_only else title)
        self.geometry("1440x940")
        self.minsize(1240, 800)
        self.configure(bg=T.BG)
        self.events = queue.Queue()
        self.session_controller = SessionController(self.events)
        self.sock = None
        self.connection_description = ""
        self.initial_transport = transport
        self.auto_connect = auto_connect
        self.cubo_diagnostics = {}
        self.diagnostic_rows = {}
        self.cubo_line_count = 0
        self.initial_serial_port = serial_port
        self.initial_baudrate = baudrate
        self.connected = False
        self.connecting = False
        self._active_link_mode = None
        self._tcp_endpoint = None
        self._tcp_reconnect_enabled = False
        self._tcp_reconnect_after = None
        self._tcp_reconnect_attempt = 0
        self._tcp_connected_once = False
        self._tcp_heartbeat_at = 0.0
        self._usb_reconnect_enabled = False
        self._usb_reconnect_after = None
        self._usb_reconnect_attempt = 0
        self._usb_endpoint = None
        self._usb_connected_once = False
        self.tx_seq = 0
        self.rx_count = 0
        self.tx_count = 0
        self.battery_warning_popup_gate = BatteryWarningPopupGate()
        self.battery_telemetry_freshness = BatteryTelemetryFreshnessGate()
        self.battery_critical_popup_shown = False
        self.battery_warning_window = None
        self.battery_critical_window = None
        self.battery_motion_lock = CriticalBatteryMotionLock()
        self.battery_latest = None
        self.battery_rx = None
        self.counters = {"invalid": 0, "unknown": 0}
        self.pending = {}                      # tx seq -> local send time
        self.last_ack = None
        self.last_poll = 0.0
        self._last_stabilization_status_poll = 0.0
        self.hist = deque(maxlen=1500)         # (t, roll, pitch, yaw, p, q, r, w1, w2, w3) | None
        self.cubo_imu_samples = deque(maxlen=6000)  # (rx_time, gyro_xyz_rad_s, accel_xyz_m_s2, timestamp_us)
        self.cubo_mag_samples = deque(maxlen=3000)  # (rx_time, field_xyz_T, timestamp_us)
        self.cubo_imu_latest = None
        self.cubo_imu_rx = None
        self.cubo_mag_latest = None
        self.cubo_mag_rx = None
        self.cubo_image_rx = None
        self.cubo_image_count = 0
        self.camera_frame_rx = None
        self.camera_frame_count = 0
        self.motor_diagnostics = None
        self.motor_diagnostics_rx = None
        self.motor_poll_timing = None
        self.motor_motion_trace = new_motion_trace()
        self.motor_telemetry = MotorTelemetryModel()
        self.motor_rpm_plot_model = WheelRpmPlotModel()
        self.motor_rpm_pending = {}  # tx seq -> (wheel index, RPM); recorded only on accepted ACK
        self.motor_session_id = 0
        self.camera_frame_assembler = CameraFrameAssembler()
        self.camera_face_var = tk.StringVar(value="+X")
        self.camera_fov_var = tk.StringVar(value="61.9")
        self.camera_vfov_var = tk.StringVar(value="48.4")
        self.face_calibration = FaceCalibrationSession()
        self.calibration_path = default_calibration_path() if calibration_path is None else calibration_path
        self._stabilization_face_pick = False
        self.stabilization_face_var = tk.StringVar(value="")
        # The first requested hardware acceptance maneuver is +O_X. Keep that
        # as the visible/default target so the operator does not accidentally
        # preview the simulator's former +O_Z example.
        self.stabilization_axis_var = tk.StringVar(value="+OX")
        self.stabilization_preview_var = tk.StringVar(value="Calibrate the virtual cube first")
        self.stabilization_device_status = None
        self.estimator_source_vars = {
            "gyro_enabled": tk.BooleanVar(value=DEFAULT_SOURCES["gyro_enabled"]),
            "magnetometer_enabled": tk.BooleanVar(value=DEFAULT_SOURCES["magnetometer_enabled"]),
            "camera_enabled": tk.BooleanVar(value=DEFAULT_SOURCES["camera_enabled"]),
        }
        self.estimator_sources_status = None
        self.estimator_sources_pending = False
        self.estimator_sources_readback = SourceStatusReadback()
        self.estimator_sources_status_var = tk.StringVar(
            value="Estimator ablations require Cube source-control support")
        self.usb_attitude_tracker = None
        self.usb_attitude_q = None
        self.usb_attitude_rx = None
        self._calibration_status_var = tk.StringVar(value="Calibration not started")
        self._calibration_status_state = "IDLE"
        self._calibration_persisted = False
        self._cube_calibration_status_var = tk.StringVar(value="Cube estimator calibration not transferred")
        self._cube_calibration_transfer_sent = False
        self._cube_calibration_transfer_seq = None
        self.rx3d_times = deque(maxlen=60)
        self._init_control_state()
        self._clear_current()
        self._tick_n = 0
        self._style()
        self._build(host, port)
        self._refresh_battery_motor_lock()
        self._restore_saved_calibration()
        self.after(50, self._tick)
        self.after(50, self._drain_events)
        if self.auto_connect:
            self.after(250, self.connect)
        self.protocol("WM_DELETE_WINDOW", self._close)
        self.bind_all("<Escape>", self._escape_stop)          # emergency stop from anywhere in the window

    # ------------------------------------------------------------------ state
    def _init_control_state(self):
        self.control = self.control_rx = None      # latest CONTROL_STATUS (ICD 0.5)
        self.camera = self.camera_rx = None        # latest CAMERA_DATA
        self.control_supported = None              # None unknown, True/False from the ACK of SET_CONTROL_TELEMETRY
        self._control_telemetry_requested = False
        self.pending_kind = {}                     # tx seq -> msg_id, to interpret ACKs
        defaults = C.preset(C.DEFAULT_PRESET).gains
        self.gain_vars = {s.key: tk.DoubleVar(value=defaults[s.key]) for s in C.SLIDERS}
        self.gain_text = {s.key: tk.StringVar() for s in C.SLIDERS}
        self.gain_live = tk.BooleanVar(value=False)
        self.preset_text = tk.StringVar(value=f"{C.DEFAULT_PRESET}: {C.preset(C.DEFAULT_PRESET).blurb}")
        self.presets_path = C.default_presets_path()
        self.user_presets = []
        self.device_pid_presets = []
        self.device_pid_active = None
        self.device_pid_status = tk.StringVar(value="Cube presets unavailable until the device advertises support")
        self.device_pid_selection = tk.StringVar(value="")
        self.motion_axis = tk.StringVar(value="YAW")
        self.turn_delta = tk.StringVar(value="45")
        self.turn_rate = tk.StringVar(value="20")
        self.spin_rate = tk.StringVar(value="15")
        self.search_pattern = tk.StringVar(value="COMBINED")
        self.search_rate = tk.StringVar(value="20")
        self.search_elev = tk.StringVar(value="0")
        self.point_az = tk.StringVar(value="120")
        self.point_el = tk.StringVar(value="0")
        self._live_job = None
        self._suppress_live = False
        self.panels = []
        self.popout = None
        for spec in C.SLIDERS:
            self._update_gain_text(spec.key)
            self.gain_vars[spec.key].trace_add("write", lambda *_a, k=spec.key: self._update_gain_text(k))

    def _update_gain_text(self, key):
        spec = next(s for s in C.SLIDERS if s.key == key)
        try:
            self.gain_text[key].set(f"{float(self.gain_vars[key].get()):.{spec.decimals}f}")
        except (tk.TclError, ValueError):
            pass

    def _clear_current(self, *, preserve_telemetry=False):
        """Reset connection state, optionally retaining same-Cube retry history.

        Automatic Wi-Fi retries target the same endpoint. Retaining last samples
        and diagnostics lets the UI show stale readings instead of reverting to
        "Waiting" during a brief transport gap.
        """
        if not preserve_telemetry:
            self.battery_warning_popup_gate = BatteryWarningPopupGate()
            self.battery_telemetry_freshness.reset()
            self.battery_critical_popup_shown = False
            self.battery_latest = self.battery_rx = None
            self._close_battery_alert_windows()
            self.att3d = self.att3d_rx = None
            self.att1d = self.att1d_rx = None
            self.status = self.status_rx = None
            self.control = self.control_rx = None
            self.camera = self.camera_rx = None
            self.motor_diagnostics = self.motor_diagnostics_rx = None
            self.motor_poll_timing = None
            if hasattr(self, "motor_diagnostics_view"):
                self.motor_diagnostics_view.update_poll_timing(None)
            self.motor_telemetry.clear()
            if hasattr(self, "motor_pulse_panel"):
                self.motor_pulse_panel.set_connection(False)
            if hasattr(self, "motor_test_panel"):
                self.motor_test_panel.update_diagnostics(None)
            self.cubo_diagnostics.clear()
            self.cubo_diagnostics.update(CUBO_UNAVAILABLE_DIAGNOSTICS)
            self.cubo_imu_samples.clear()
            self.cubo_mag_samples.clear()
            self.cubo_imu_latest = None
            self.cubo_imu_rx = None
            self.cubo_mag_latest = None
            self.cubo_mag_rx = None
            self.usb_attitude_tracker = None
            self.usb_attitude_q = None
            self.usb_attitude_rx = None
            if self.face_calibration.phase != "done":
                self.face_calibration.reset()
                self._calibration_status_var.set("Calibration not started")
                self._calibration_status_state = "IDLE"
            if hasattr(self, "cube"):
                self._sync_calibration_ui()
            self.cubo_image_rx = None
            self.cubo_image_count = 0
            self.camera_frame_rx = None
            self.camera_frame_count = 0
            if hasattr(self, "image_view"):
                self.image_view.clear()
            self.diagnostic_rows.clear()
            self.cubo_line_count = 0
            if hasattr(self, "diagnostic_tree"):
                self.diagnostic_tree.delete(*self.diagnostic_tree.get_children())
                self._seed_diagnostic_rows()
            self._cube_calibration_transfer_sent = False
            self._cube_calibration_transfer_seq = None
            self._cube_calibration_status_var.set("Cube estimator calibration not transferred")
            self.device_pid_presets = []
            self.device_pid_active = None
            if hasattr(self, "device_pid_status"):
                self.device_pid_status.set("Waiting for Cube PID preset capability")
                self.device_pid_selection.set("")
                for panel in self.panels:
                    if isinstance(panel, TuningPanel):
                        panel.rebuild_device_presets()

        # A transport reconnect invalidates the previous safe-battery proof,
        # even when stale telemetry is retained for display. Keep actuator
        # controls locked until a fresh, valid, safe Cube sample arrives.
        self.battery_motion_lock = CriticalBatteryMotionLock()
        self._refresh_battery_motor_lock()

        self.last_ack = None
        self.rx3d_times.clear()
        self.pending.clear()
        self.pending_kind.clear()
        self.motor_rpm_plot_model.clear()
        self.motor_rpm_pending.clear()
        if hasattr(self, "motor_rpm_panel"):
            self.motor_rpm_panel.clear_session()
        self.control_supported = None
        self._control_telemetry_requested = False
        # Never combine chunks from two TCP connections into one JPEG.
        self.camera_frame_assembler.clear()
        self.caps = K.UNKNOWN
        self.stabilization_device_status = None
        self.estimator_sources_status = None
        self.estimator_sources_pending = False
        self.estimator_sources_readback.reset()
        for key, value in DEFAULT_SOURCES.items():
            self.estimator_source_vars[key].set(value)
        self.estimator_sources_status_var.set("Estimator ablations require Cube source-control support")
        if hasattr(self, "estimator_source_controls"):
            self._refresh_estimator_sources_controls()
        self.last_rejection = None
        self.recent_kind = {}
        self.hist.append(None)

































    def availability(self, rx_s):
        if not self.connected:
            return "DISCONNECTED"
        if rx_s is None:
            return "NO DATA"
        return "STALE" if time.monotonic() - rx_s >= STALE_AFTER_S else "LIVE"

    # ------------------------------------------------------------------ style
    def _style(self):
        s = ttk.Style(self)
        s.theme_use("clam")
        s.configure(".", background=T.BG, foreground=T.TEXT, fieldbackground=T.PANEL_2,
                    bordercolor=T.BORDER, troughcolor=T.PANEL_2, font=T.ui(10),
                    focuscolor=T.BG)
        s.configure("TFrame", background=T.BG)
        s.configure("TLabel", background=T.BG, foreground=T.TEXT)
        s.configure("Small.TLabel", font=T.ui(9), foreground=T.MUTED)
        s.configure("TButton", background="#1b2d42", foreground=T.TEXT, padding=(14, 8),
                    borderwidth=0, focusthickness=0, font=T.ui(9, "bold"))
        s.map("TButton", background=[("disabled", "#121c29"), ("active", "#27405c")],
              foreground=[("disabled", T.FAINT)])
        s.configure("Accent.TButton", background=T.ACCENT_DK, foreground="#ffffff")
        s.configure("Preset.TButton", padding=(8, 6), font=T.ui(8, "bold"))
        s.configure("Stop.TButton", background="#b3261e", foreground="#ffffff", padding=(22, 8), font=T.ui(11, "bold"))
        s.map("Stop.TButton", background=[("active", "#d93025")])
        s.map("Accent.TButton", background=[("disabled", "#10303a"), ("active", "#1596aa")],
              foreground=[("disabled", T.FAINT)])
        s.configure("TEntry", fieldbackground=T.PANEL_2, foreground=T.TEXT, insertcolor=T.TEXT,
                    bordercolor=T.BORDER, lightcolor=T.BORDER, darkcolor=T.BORDER, padding=6)
        s.configure("TCheckbutton", background=T.PANEL, foreground=T.TEXT, font=T.ui(9))
        s.map("TCheckbutton", background=[("active", T.PANEL)])
        s.configure("TNotebook", background=T.BG, borderwidth=0, tabmargins=(0, 0, 0, 0))
        s.configure("TNotebook.Tab", background="#101a27", foreground=T.MUTED,
                    padding=(22, 10), borderwidth=0, font=T.ui(9, "bold"))
        s.map("TNotebook.Tab", background=[("selected", "#17283b")],
              foreground=[("selected", T.ACCENT)])
        s.configure("Treeview", background=T.PANEL_2, fieldbackground=T.PANEL_2,
                    foreground=T.TEXT, rowheight=26, borderwidth=0, font=T.mono(9))
        s.map("Treeview", background=[("selected", "#1c3a52")])
        s.configure("Treeview.Heading", background="#16263a", foreground=T.MUTED,
                    font=T.ui(8, "bold"), relief="flat", padding=(8, 7))
        s.map("Treeview.Heading", background=[("active", "#1c3048")])
        for orient in ("Vertical", "Horizontal"):
            s.configure(f"{orient}.TScrollbar", background="#1b2d42", troughcolor=T.PANEL_2,
                        bordercolor=T.PANEL_2, arrowcolor=T.MUTED, relief="flat")

    # --------------------------------------------------------------- building
    def card(self, parent, title, subtitle=None):
        outer = tk.Frame(parent, bg=T.PANEL, highlightthickness=1, highlightbackground=T.BORDER)
        head = tk.Frame(outer, bg=T.PANEL)
        head.pack(fill="x", padx=14, pady=(12, 0))
        tk.Frame(head, bg=T.ACCENT, width=3, height=14).pack(side="left", padx=(0, 8))
        label = ({"textvariable": title} if isinstance(title, tk.Variable) else {"text": title})
        tk.Label(head, **label, bg=T.PANEL, fg=T.TEXT, font=T.ui(9, "bold")).pack(side="left")
        if subtitle:
            sublabel = ({"textvariable": subtitle} if isinstance(subtitle, tk.Variable)
                        else {"text": subtitle})
            tk.Label(head, **sublabel, bg=T.PANEL, fg=T.MUTED, font=T.ui(8)).pack(side="right")
        body = tk.Frame(outer, bg=T.PANEL)
        body.pack(fill="both", expand=True, padx=14, pady=(8, 12))
        return outer, body

    def _kpi(self, parent, label):
        f = tk.Frame(parent, bg=T.PANEL, highlightthickness=1, highlightbackground=T.BORDER)
        tk.Frame(f, bg=T.ACCENT_DK, height=2).pack(fill="x")
        tk.Label(f, text=label, bg=T.PANEL, fg=T.MUTED, font=T.ui(8, "bold")).pack(
            anchor="w", padx=14, pady=(9, 0))
        value = tk.Label(f, text="-", bg=T.PANEL, fg=T.TEXT, font=T.mono(17, "bold"))
        value.pack(anchor="w", padx=14)
        sub = tk.Label(f, text=" ", bg=T.PANEL, fg=T.MUTED, font=T.ui(8))
        sub.pack(anchor="w", padx=14, pady=(0, 9))
        return f, value, sub

    def _kv(self, parent, row, col, label):
        label_config = ({"textvariable": label} if isinstance(label, tk.Variable) else {"text": label})
        tk.Label(parent, **label_config, bg=T.PANEL, fg=T.MUTED, font=T.ui(9, "bold")).grid(
            row=row, column=col, sticky="w", padx=(0, 8), pady=2)
        value = tk.Label(parent, text="-", bg=T.PANEL, fg=T.TEXT, font=T.mono(11, "bold"),
                         anchor="e", width=10)
        value.grid(row=row, column=col + 1, sticky="e", pady=2)
        return value

    def _build(self, host, port):
        top = tk.Frame(self, bg=T.BG)
        top.pack(fill="x", padx=22, pady=(16, 6))
        left = tk.Frame(top, bg=T.BG)
        left.pack(side="left")
        tk.Frame(left, bg=T.ACCENT, width=5, height=38).pack(side="left", padx=(0, 12))
        titles = tk.Frame(left, bg=T.BG)
        titles.pack(side="left")
        tk.Label(titles, text="CUBE / ADCS", bg=T.BG, fg="#f1f6fc", font=T.ui(18, "bold")).pack(anchor="w")
        tk.Label(titles, text="GROUND SEGMENT  -  TELEMETRY & COMMAND", bg=T.BG, fg=T.MUTED,
                 font=T.ui(8, "bold")).pack(anchor="w")
        right = tk.Frame(top, bg=T.BG)
        right.pack(side="right")
        self.clock_label = tk.Label(right, text="", bg=T.BG, fg=T.MUTED, font=T.mono(10))
        self.clock_label.pack(side="right", padx=(16, 0))
        self.conn_badge = Chip(right, "\u25CF DISCONNECTED", "DISCONNECTED")
        self.conn_badge.pack(side="right", padx=(10, 0))
        self.stop_btn = ttk.Button(right, text="STOP", style="Stop.TButton", command=self.stop)
        self.stop_btn.pack(side="right", padx=(0, 16))
        self.mode_badge = Chip(right, "MODE  -", "NO DATA")
        self.mode_badge.pack(side="right")
        self.ctl_badge = Chip(right, "CONTROL  -", "NO DATA")
        self.ctl_badge.pack(side="right", padx=(0, 10))

        bar = tk.Frame(self, bg=T.BG)
        bar.pack(fill="x", padx=22, pady=(4, 12))
        ttk.Label(bar, text="LINK MODE", style="Small.TLabel").pack(side="left")
        initial_link = {
            "serial": "USB Cable / Serial TMTC",
            "console": "USB Cable / cubo diagnostics",
            "cubo-http": "Wi-Fi / cubo HTTP diagnostics",
        }.get(self.initial_transport, "Wi-Fi / TCP")
        self.transport_var = tk.StringVar(value=initial_link)
        self.transport_combo = ttk.Combobox(
            bar, textvariable=self.transport_var, state="readonly", width=34,
            values=("Wi-Fi / TCP", "Wi-Fi / cubo HTTP diagnostics",
                    "USB Cable / Serial TMTC", "USB Cable / cubo diagnostics"))
        self.transport_combo.pack(side="left", padx=(8, 14))
        self.transport_combo.bind("<<ComboboxSelected>>", self._transport_changed)
        self.host_label = ttk.Label(bar, text="HOST", style="Small.TLabel")
        self.host_label.pack(side="left")
        self.host_var = tk.StringVar(value=host)
        self.host_entry = ttk.Entry(bar, textvariable=self.host_var, width=18)
        self.host_entry.pack(side="left", padx=(8, 16))
        self.tcp_port_label = ttk.Label(bar, text="PORT", style="Small.TLabel")
        self.tcp_port_label.pack(side="left")
        self.port_var = tk.StringVar(value=str(port))
        self.port_entry = ttk.Entry(bar, textvariable=self.port_var, width=7)
        self.port_entry.pack(side="left", padx=(8, 16))
        self.serial_port_label = ttk.Label(bar, text="SERIAL PORT", style="Small.TLabel")
        self.serial_port_var = tk.StringVar(value=self.initial_serial_port)
        self.serial_port_combo = ttk.Combobox(bar, textvariable=self.serial_port_var, width=16)
        self.serial_port_label.pack(side="left")
        self.serial_port_combo.pack(side="left", padx=(8, 8))
        self.refresh_serial_btn = ttk.Button(bar, text="REFRESH", command=self.refresh_serial_ports)
        self.refresh_serial_btn.pack(side="left", padx=(0, 12))
        self.baud_label = ttk.Label(bar, text="BAUD", style="Small.TLabel")
        self.baud_var = tk.StringVar(value=str(self.initial_baudrate))
        self.baud_entry = ttk.Entry(bar, textvariable=self.baud_var, width=8)
        self.baud_label.pack(side="left")
        self.baud_entry.pack(side="left", padx=(8, 14))
        self.connect_btn = ttk.Button(bar, text="CONNECT", style="Accent.TButton", command=self.connect)
        self.connect_btn.pack(side="left")
        self.disconnect_btn = ttk.Button(bar, text="DISCONNECT", command=self.disconnect, state="disabled")
        self.disconnect_btn.pack(side="left", padx=8)
        ttk.Label(bar, text="ICD v1  |  NDJSON  |  1024 B MAX", style="Small.TLabel").pack(side="right")
        self.refresh_serial_ports(log_result=False)
        self._apply_transport_widgets()

        self.tabs = ttk.Notebook(self)
        self.tabs.pack(fill="both", expand=True, padx=22, pady=(0, 6))
        from .tabs import (command_console, control, cube_diagnostics, event_log,
                           overview, telemetry)
        overview.build(self, self.tabs)
        control.build(self, self.tabs)
        command_console.build(self, self.tabs)
        telemetry.build(self, self.tabs)
        cube_diagnostics.build(self, self.tabs)
        event_log.build(self, self.tabs)
        self.reload_user_presets()

        status = tk.Frame(self, bg="#0c141f")
        status.pack(fill="x", side="bottom")
        if self.initial_transport == "console":
            footer_text = "Read-only USB cubo diagnostics; use CONNECT to open the selected serial port"
        elif self.initial_transport == "serial":
            footer_text = "USB TMTC serial selected; firmware must send NDJSON"
        else:
            footer_text = f"Ready  -  Wi-Fi/TCP at {host}:{port}; USB serial is also available"
        self.footer = tk.StringVar(value=footer_text)
        tk.Label(status, textvariable=self.footer, bg="#0c141f", fg=T.MUTED, font=T.ui(9),
                 anchor="w").pack(side="left", padx=22, pady=6)
        self.counter_label = tk.Label(status, text="", bg="#0c141f", fg=T.MUTED, font=T.mono(9))
        self.counter_label.pack(side="right", padx=22)















    def _text_area(self, parent, height=None):
        wrap = ttk.Frame(parent)
        wrap.pack(fill="both", expand=True)
        kw = {} if height is None else {"height": height}
        text = tk.Text(wrap, bg=T.PANEL_2, fg="#c5d8e8", insertbackground="white", font=T.mono(9),
                       relief="flat", wrap="word", padx=14, pady=12, highlightthickness=1,
                       highlightbackground=T.BORDER, **kw)
        scroll = ttk.Scrollbar(wrap, command=text.yview)
        text.configure(yscrollcommand=scroll.set)
        scroll.pack(side="right", fill="y")
        text.pack(side="left", fill="both", expand=True)
        return text, scroll

    def _catalog_selected(self, _event=None):
        selection = self.command_tree.selection()
        if not selection:
            return
        mid = selection[0]
        direction, kind, purpose, payload, sendable = self.command_catalog[mid]
        extra = (f" Example payload: {payload}" if payload is not None
                 else " No command payload: this message is received from the endpoint.")
        spec = V.COMMANDS.get(mid)
        if spec and spec.fields:
            extra += "  Fields: " + "; ".join(
                f"{f.name}" + (f" [{f.minimum:g}..{f.maximum:g}] {f.unit}" if f.kind == "number" else
                               f" {list(f.choices)}" if f.kind == "enum" else " (true/false)")
                for f in spec.fields)
        self.catalog_detail.set(f"{mid}  |  {direction}  |  {kind}  |  {purpose}{extra}")
        self.catalog_use_btn.configure(state="normal" if sendable else "disabled")

    def _load_catalog_command(self):
        selection = self.command_tree.selection()
        if not selection:
            return
        mid = selection[0]
        _, _, _, payload, sendable = self.command_catalog[mid]
        if not sendable:
            return
        self.msgid.set(mid)
        self.payload.set(payload)
        self._console("INFO", f"Loaded {mid} from Command Library into composer.")





    def _export_sensor_trace(self):
        path = filedialog.asksaveasfilename(
            parent=self, title="Save raw stationary sensor trace",
            defaultextension=".csv", initialfile="cube_stationary_sensor_trace.csv",
            filetypes=(("CSV files", "*.csv"), ("All files", "*")))
        if not path:
            return
        now = time.monotonic()
        try:
            count = write_sensor_trace(path, tuple(self.cubo_imu_samples),
                                       tuple(self.cubo_mag_samples), now=now, window_s=10.0)
        except (OSError, ValueError) as error:
            messagebox.showerror("Sensor trace export failed", str(error), parent=self)
            return
        if count == 0:
            messagebox.showwarning("No recent sensor data",
                                   "No IMU or magnetometer samples were received in the last 10 seconds.",
                                   parent=self)
            return
        self._log("INFO", f"Exported {count} unfiltered IMU/MAG samples to {path}")

    def _export_motor_motion_trace(self):
        path = filedialog.asksaveasfilename(
            parent=self, title="Save motor and IMU diagnostic trace",
            defaultextension=".jsonl", initialfile="cube_motor_motion_trace.jsonl",
            filetypes=(("JSON Lines", "*.jsonl"), ("All files", "*")))
        if not path:
            return
        try:
            count = write_motion_trace(path, tuple(self.motor_motion_trace))
        except (OSError, TypeError, ValueError) as error:
            messagebox.showerror("Motion trace export failed", str(error), parent=self)
            return
        if count == 0:
            messagebox.showwarning("No motion trace data",
                                   "No motor, IMU, battery, or command records are buffered.", parent=self)
            return
        self._log("INFO", f"Exported {count} timestamped motor/IMU records to {path}")

    def _seed_diagnostic_rows(self):
        """Show expected live channels explicitly, including unavailable ones."""
        stamp = "—"
        for name, value in self.cubo_diagnostics.items():
            item = self.diagnostic_tree.insert("", "end", values=(name, value, stamp), tags=("WARN",))
            self.diagnostic_rows[name] = item



    # ---------------------------------------------------------------- logging
    @staticmethod
    def _trim(widget, limit):
        lines = int(widget.index("end-1c").split(".")[0])
        if lines > limit:
            widget.delete("1.0", f"{lines - limit}.0")

    def _log(self, level, msg):
        if not hasattr(self, "log"):
            return
        stamp = datetime.now().strftime("%H:%M:%S.%f")[:-3]
        self.log.insert("end", f"{stamp}  {level:<5}  {msg}\n", level if level in ("WARN", "ERROR", "TX", "DATA") else "INFO")
        self._trim(self.log, MAX_LOG_LINES)
        self.log.see("end")

    def _console(self, direction, line):
        self.console.insert("end", f"[{datetime.now().strftime('%H:%M:%S')}] {direction}  {line}\n",
                            direction if direction in ("TX", "RX") else "INFO")
        self._trim(self.console, MAX_LOG_LINES)
        self.console.see("end")

    def refresh_serial_ports(self, log_result=True):
        ports = serial_ports()
        values = [f"{device}  |  {description}" for device, description in ports]
        self._serial_devices = {value: device for value, (device, _description) in zip(values, ports)}
        self.serial_port_combo.configure(values=values)
        current = self.serial_port_var.get().strip()
        selected = next((value for value, device in self._serial_devices.items()
                         if current == device or current == value), None)
        if selected:
            self.serial_port_var.set(selected)
        elif values:
            self.serial_port_var.set(values[0])
        elif current and current not in self._serial_devices:
            # Keep a manually typed COMx or /dev/tty* path available.
            self.serial_port_var.set(current)
        if log_result:
            if values:
                self._log("INFO", f"Serial ports found: {', '.join(device for device, _ in ports)}")
            else:
                self._log("WARN", "No serial ports found. Check the cable, USB passthrough, and pyserial installation.")









    # ------------------------------------------------------------- connection
















    # ---------------------------------------------------------------- sending
    def _send(self, msg_id, data, quiet=False):
        """Send one frame; returns its sequence number, or None if it was not sent."""
        if critical_battery_blocks_command(msg_id, data, self.battery_motion_lock.locked):
            if self.battery_motion_lock.critical_reported:
                reason = "Cube critical battery inhibit is still active"
                title = "Critical battery lock"
            else:
                reason = "fresh safe battery telemetry has not been received"
                title = "Battery status unconfirmed"
            self._log("ERROR", f"Blocked {msg_id}: {reason}")
            self.footer.set(f"Blocked {msg_id}  -  {reason}")
            if not quiet:
                messagebox.showerror(title,
                                     "Motor and motion commands remain locked until the Cube reports a fresh, valid, safe battery state.",
                                     parent=self)
            return None

        if self.read_only and msg_id not in READ_ONLY_COMMANDS:
            self._log("WARN", f"Blocked {msg_id}: this Ground Station session is read-only")
            self.footer.set(f"Blocked {msg_id}  -  read-only session")
            if not quiet:
                messagebox.showinfo("Read-only session",
                                    f"{msg_id} was not sent. This session allows query commands only.",
                                    parent=self)
            return None
        if self._is_legacy_diagnostics():
            if not quiet:
                messagebox.showinfo("Read-only link", "Legacy cubo diagnostics are read-only; no commands are sent.")
            return None
        if not self.connected or not self.sock:
            if not quiet:
                messagebox.showwarning("Not connected", "Connect to the cube or simulator first.")
            return None
        try:
            if self.tx_seq > MAX_WIRE_INTEGER:
                raise ValueError("Sequence number exhausted.")
            frame = envelope(self.tx_seq, msg_id, data)
            s, seq = self.sock, self.tx_seq
            self.tx_seq += 1
            s.sendall(frame)
            self.tx_count += 1
            sent_at = time.monotonic()
            append_motion_record(self.motor_motion_trace, "tx",
                                 {"msg_id": msg_id, "seq": seq, "data": data}, sent_at)
            self.pending[seq] = sent_at
            self.pending_kind[seq] = msg_id
            self._console("TX", frame.decode().strip())
            self._log("TX", f"seq={seq} {msg_id}")
            if self.battery_motion_locked:
                self.footer.set("CRITICAL LOW BATTERY  -  motor/motion controls remain locked")
            else:
                self.footer.set(f"Sent {msg_id}  -  seq {seq}")
            return seq
        except Exception as e:
            self._log("ERROR", str(e))
            if not quiet:
                messagebox.showerror("Send failed", str(e))
            return None

    @property
    def battery_motion_locked(self):
        return self.battery_motion_lock.locked

    def _refresh_battery_motor_lock(self):
        if hasattr(self, "footer"):
            if self.battery_motion_lock.critical_reported:
                self.footer.set("CUBE CRITICAL BATTERY INHIBIT  -  outputs stopped; waiting for safe-voltage recovery")
            elif self.battery_motion_locked:
                self.footer.set("BATTERY STATUS UNCONFIRMED  -  motor/motion controls locked until fresh safe telemetry")
            else:
                self.footer.set("Battery safe telemetry received  -  motor/motion lock cleared")
        if hasattr(self, "mission_panel"):
            self.mission_panel.refresh()
        if hasattr(self, "tuning_panel"):
            self.tuning_panel.refresh()
        if hasattr(self, "motor_rpm_panel"):
            self.motor_rpm_panel.refresh_capabilities()
        if hasattr(self, "motor_test_panel"):
            self.motor_test_panel.refresh()
        if hasattr(self, "motor_pulse_panel"):
            self.motor_pulse_panel.refresh()
        if hasattr(self, "_refresh_stabilization_controls"):
            self._refresh_stabilization_controls()

    def get_status(self):
        self._send("GET_STATUS", {})

    def send_manual(self):
        msgid = self.msgid.get().strip()
        try:
            data = json.loads(self.payload.get())
            if not isinstance(data, dict):
                raise ValueError("Payload must be a JSON object.")
            if msgid in ("ACK", "SYSTEM_STATUS", "ATTITUDE_DATA", "ATTITUDE_3D_DATA", *V.RESPONSES):
                raise ValueError("Reserved downlink message ID cannot be sent in command direction.")
            if msgid in V.COMMANDS:
                self.command(msgid, data)
            else:
                self._send(msgid, data)
        except Exception as e:
            messagebox.showerror("Invalid command", str(e))

    # ------------------------------------------------- control API (ICD 0.5 vocabulary)
    def command(self, msg_id, data, quiet=False, timed_motor_run=False,
                manual_motor_control=False):
        """Validate against the shared vocabulary, then send. Returns the sequence number or None."""
        if msg_id in V.COMMANDS:
            try:
                V.validate_command(msg_id, data)
                # Discovery is the bootstrap request: capabilities are UNKNOWN
                # until this exact command has been sent and answered.
                bootstrap = msg_id == "GET_CAPABILITIES" and self.caps is K.UNKNOWN
                if not bootstrap and not K.supports(self.caps, msg_id):
                    raise ValueError("Command not advertised by the connected device.")
                self._check_device_limits(msg_id, data, timed_motor_run=timed_motor_run,
                                          manual_motor_control=manual_motor_control)
            except ValueError as error:
                self._log("ERROR", f"{msg_id}: {error}")
                if not quiet:
                    messagebox.showerror("Invalid command", f"{msg_id}: {error}")
                return None
        return self._send(msg_id, data, quiet=quiet)

    def _check_device_limits(self, msg_id, data, *, timed_motor_run=False,
                             manual_motor_control=False):
        """Refuse a rate the connected device reported as outside its limits (ValueError)."""
        if msg_id in ("SET_WHEEL_RPM", "STOP_WHEELS"):
            pair = self.caps.limits.get("wheel_rpm")
            if (self.read_only or self.caps.device != "CUBE" or not self.connected or
                    self._is_legacy_diagnostics() or
                    not {"SET_WHEEL_RPM", "STOP_WHEELS"}.issubset(self.caps.commands) or
                    pair is None or pair[0] < -3000.0 or pair[1] > 3000.0 or pair[0] >= 0.0 or pair[1] <= 0.0):
                raise ValueError("direct RPM control requires a writable Cube advertising a verified wheel_rpm range")
            if msg_id == "SET_WHEEL_RPM" and not pair[0] <= data["target_rpm"] <= pair[1]:
                raise ValueError(f"target_rpm must be within the device-advertised range [{pair[0]:g}, {pair[1]:g}]")
            if (msg_id == "SET_WHEEL_RPM" and data["target_rpm"] != 0 and
                    not (timed_motor_run or manual_motor_control)):
                raise ValueError("non-zero wheel targets must use the Control-tab manual or timed motor controls")
            return
        if msg_id in ("MOTOR_CHECK_START", "MOTOR_CHECK_ABORT"):
            # The button state is only a UI hint. Enforce the complete physical
            # output contract here too, so direct calls/manual command paths
            # cannot actuate an unknown device or the read-only legacy bridge.
            if not device_supports_motor_check(
                    self.caps, self.connected, self._is_legacy_diagnostics()):
                raise ValueError("motor check requires a connected Cube advertising the velocity-mode check "
                                 "and a reviewed RPM ceiling")
        if msg_id in ("MOTOR_PULSE_START", "MOTOR_PULSE_ABORT"):
            if (self.read_only or self.caps.device != "CUBE" or not self.connected or
                    self._is_legacy_diagnostics() or
                    not {"MOTOR_PULSE_START", "MOTOR_PULSE_ABORT"}.issubset(self.caps.commands)):
                raise ValueError("one-shot pulse requires a writable TMTC session to a Cube advertising both pulse commands")
        if msg_id == "MOTOR_CHECK_START":
            pair = self.caps.limits.get("motor_check_power_percent")
            if pair is None or pair[0] < 1.0 or pair[1] > 50.0:
                raise ValueError("device must advertise the legacy motor_check_power_percent RPM ceiling "
                                 "range within [1, 50] before a test")
            completed = self.motor_test_panel.last_completed_power_percent
            step_limit = max_power_for_next_run(completed, pair[1])
            if not pair[0] <= data["power_percent"] <= min(pair[1], step_limit):
                raise ValueError(f"RPM-ceiling percentage must be within [{pair[0]:g}, "
                                 f"{min(pair[1], step_limit):g}] for this step")
            return
        key = {"SPIN": "spin_rate_deg_s", "TURN_BY": "turn_rate_deg_s"}.get(msg_id)
        if key is None or "rate_deg_s" not in data:
            return
        field = next(f for f in V.COMMANDS[msg_id].fields if f.name == "rate_deg_s")
        low, high = K.limit(self.caps, key, (field.minimum, field.maximum))
        if not low <= data["rate_deg_s"] <= high:
            raise ValueError(f"rate_deg_s {data['rate_deg_s']} is outside the device limit [{low:g}, {high:g}] deg/s")

    def enable_control_telemetry(self, enabled=True):
        """Opt in/out of CONTROL_STATUS + CAMERA_DATA for this session."""
        return self.command("SET_CONTROL_TELEMETRY", {"enabled": bool(enabled)}, quiet=True)

    def set_control_gains(self, **gains):
        """Any subset of kp_nm_rad, ki_nm_per_rad_s, kd_nm_s_rad, max_torque_nm,
        max_reference_rate_deg_s, max_wheel_rad_s."""
        return self.command("SET_CONTROL_GAINS", gains)



















    # ---- bindings used by the CONTROL tab




















    def _number(self, var, name):
        try:
            return float(var.get())
        except ValueError:
            messagebox.showerror("Invalid number", f"{name} must be a number.")
            return None











    def availability_text(self, which):
        return self.availability(self.camera_rx if which == "camera" else self.control_rx)

    def popout_tuning(self):
        if self.popout is not None and self.popout.winfo_exists():
            self.popout.lift()
            return
        top = tk.Toplevel(self)
        top.title("PID tuning  |  Cube ADCS")
        top.configure(bg=T.PANEL)
        top.geometry("640x720")
        panel = TuningPanel(top, self)
        panel.pack(fill="both", expand=True, padx=16, pady=16)
        self.popout = top
        self.panels.append(panel)

        def close():
            if panel in self.panels:
                self.panels.remove(panel)
            self.popout = None
            top.destroy()
        top.protocol("WM_DELETE_WINDOW", close)



    # -------------------------------------------------------------- receiving
    def _show_battery_alert(self, kind, title, body, status):
        """Show a modeless battery alert so telemetry and camera keep updating."""
        attr = ("battery_warning_window" if kind == "warning" else
                "battery_critical_window")
        window = getattr(self, attr)
        if window is None or not window.winfo_exists():
            window = tk.Toplevel(self)
            window.title(title)
            window.transient(self)
            window.configure(bg=T.BG)
            window.geometry("520x290" if kind == "critical" else "520x260")
            body_label = ttk.Label(window, text=body, justify="left", wraplength=480)
            body_label.pack(fill="x", padx=18, pady=(18, 8), anchor="w")
            status_label = ttk.Label(window, text=status, style="Small.TLabel",
                                     wraplength=480, justify="left")
            status_label.pack(fill="x", padx=18, pady=(0, 14), anchor="w")
            button_text = "Acknowledge" if kind == "critical" else "Close"
            ttk.Button(window, text=button_text, command=window.destroy).pack(
                anchor="e", padx=18, pady=(0, 16))
            window._battery_body_label = body_label
            window._battery_status_label = status_label
            window.protocol("WM_DELETE_WINDOW", window.destroy)
            setattr(self, attr, window)
        else:
            window.title(title)
            window._battery_body_label.configure(text=body)
            window._battery_status_label.configure(text=status)
            window.deiconify()
            window.lift()

    def _close_battery_alert_windows(self):
        for attr in ("battery_warning_window", "battery_critical_window"):
            window = getattr(self, attr, None)
            if window is not None:
                try:
                    if window.winfo_exists():
                        window.destroy()
                except tk.TclError:
                    pass
                setattr(self, attr, None)

    def _handle_rx(self, msg, rx_s):
        self.rx_count += 1
        mid, data = msg["msg_id"], msg["data"]
        append_motion_record(self.motor_motion_trace, "rx", msg, rx_s)
        telemetry_source = ("USB TMTC" if self.transport_var.get() == "USB Cable / Serial TMTC"
                            else "Wi-Fi/TCP")
        self._console("RX", json.dumps(msg, separators=(",", ":")))
        self.telemetry_tree.insert("", "0", tags=(mid,), values=(
            datetime.now().strftime("%H:%M:%S.%f")[:-3], msg["seq"], mid,
            json.dumps(data, separators=(",", ":"))))
        rows = self.telemetry_tree.get_children()
        if len(rows) > MAX_TELEMETRY_ROWS:
            self.telemetry_tree.delete(*rows[MAX_TELEMETRY_ROWS:])

        if mid == "ACK":
            validate_ack(data)
            accepted = data.get("accepted")
            sent = self.pending.pop(data.get("ref_seq"), None)
            kind = self.pending_kind.pop(data.get("ref_seq"), None)
            rpm_target = self.motor_rpm_pending.pop(data.get("ref_seq"), None)
            if hasattr(self, "motor_rpm_panel"):
                self.motor_rpm_panel.on_ack(data.get("ref_seq"), kind, accepted)
            rtt = None if sent is None else (rx_s - sent) * 1000.0
            self.last_ack = (data.get("ref_seq"), accepted, rtt)
            if kind == "SET_WHEEL_RPM" and accepted and rpm_target:
                self.motor_rpm_plot_model.acknowledge_target(*rpm_target, rx_s)
            if kind == "STOP_WHEELS" and accepted:
                for wheel in (1, 2, 3):
                    self.motor_rpm_plot_model.acknowledge_target(wheel, 0.0, rx_s)
            self._log("INFO" if accepted else "WARN",
                      f"ACK ref_seq={data.get('ref_seq')} ({kind or '?'}) accepted={accepted} "
                      "(acceptance is not actuation)")
            if kind:
                self.recent_kind[data.get("ref_seq")] = kind
                while len(self.recent_kind) > 32:
                    self.recent_kind.pop(next(iter(self.recent_kind)))
            if kind == "SET_CONTROL_TELEMETRY":
                self.control_supported = bool(accepted)
                self._control_telemetry_requested = True
            elif kind == "SET_CONTROL_GAINS" and accepted:
                self.get_capabilities(quiet=True)      # the device's rate limits depend on its gains
            elif kind == "APPLY_SENSOR_CALIBRATION":
                self._cube_calibration_status_var.set(
                    "Cube accepted calibration queue request" if accepted else
                    "Cube rejected calibration request; see command rejection details")
            elif kind == "STABILIZATION_COMMAND" and accepted:
                self.stabilization_preview_var.set("Cube accepted stabilization request; waiting for state report")
            elif kind == "SET_ESTIMATOR_SOURCES":
                if accepted:
                    self.estimator_sources_pending = True
                    self.estimator_sources_readback.begin(time.monotonic())
                    self._request_estimator_sources_readback()
                else:
                    self.estimator_sources_pending = False
                    self.estimator_sources_readback.reset()
                    self.estimator_sources_status_var.set(
                        "Cube rejected estimator source change; prior applied state remains authoritative")
                self._refresh_estimator_sources_controls()
            if kind not in (None, "GET_STATUS", "SET_CONTROL_TELEMETRY") and not accepted:
                self._log("WARN", f"{kind} was rejected by the device (see COMMAND_REJECTED for the reason)")
        elif mid == "CONTROL_STATUS":
            V.validate_control_status(data)
            self.control, self.control_rx = data, rx_s
            if self.control_supported is None:
                self.control_supported = True
            self._control_telemetry_requested = True
        elif mid == "CAMERA_DATA":
            V.validate_camera_data(data)
            self.camera, self.camera_rx = data, rx_s
        elif mid == "CAMERA_FRAME_CHUNK":
            frame = self.camera_frame_assembler.add(data, rx_s)
            if frame is not None:
                self._ingest_camera_frame(frame, rx_s, source=telemetry_source)
        elif mid == "CAPABILITIES":
            try:
                self.caps = K.from_payload(data)
                self._log("INFO", f"Device: {self.caps.device}, {len(self.caps.commands)} commands, "
                                  f"zero = {self.caps.zero_reference}; commands={sorted(self.caps.commands)!r}; "
                                  f"wheel_rpm={self.caps.limits.get('wheel_rpm')!r}")
                if (self.control_supported is None and not self._control_telemetry_requested and
                        K.supports(self.caps, "SET_CONTROL_TELEMETRY")):
                    if self.enable_control_telemetry(True) is not None:
                        self._control_telemetry_requested = True
                if K.supports(self.caps, "GET_PID_PRESETS"):
                    self.device_pid_status.set("Loading Cube-stored PID presets…")
                    self.get_device_pid_presets(quiet=True)
                else:
                    self.device_pid_presets = []
                    self.device_pid_active = None
                    self.device_pid_status.set("This device does not advertise Cube-stored PID presets")
                    for panel in self.panels:
                        if isinstance(panel, TuningPanel): panel.rebuild_device_presets()
                if K.supports(self.caps, "APPLY_SENSOR_CALIBRATION"):
                    self._maybe_upload_cube_calibration()
                elif self.face_calibration.result is not None:
                    self._cube_calibration_status_var.set(
                        "Cube firmware does not support sensor calibration transfer")
                if K.supports(self.caps, "GET_STABILIZATION_STATUS"):
                    self.command("GET_STABILIZATION_STATUS", {}, quiet=True)
                if K.supports(self.caps, "GET_ESTIMATOR_SOURCES"):
                    self.command("GET_ESTIMATOR_SOURCES", {}, quiet=True)
                self._refresh_stabilization_controls()
                self._refresh_estimator_sources_controls()
                if hasattr(self, "motor_rpm_panel"):
                    self.motor_rpm_panel.request_feedback_timeout()
            except ValueError as error:                  # keep what we had: the GS stays usable
                self._log("WARN", f"Ignored invalid CAPABILITIES: {error}")
        elif mid == "MOTOR_FEEDBACK_TIMEOUT_STATUS":
            validate_motor_feedback_timeout_status(data)
            if hasattr(self, "motor_rpm_panel"):
                self.motor_rpm_panel.on_feedback_timeout_status(data)
        elif mid == "PID_PRESETS":
            data = validate_pid_presets(data)
            self.device_pid_presets = data["presets"]
            self.device_pid_active = data["active_name"] or None
            names = {p["name"] for p in self.device_pid_presets}
            if self.device_pid_active in names:
                self.device_pid_selection.set(self.device_pid_active)
            elif self.device_pid_selection.get() not in names:
                self.device_pid_selection.set(self.device_pid_presets[0]["name"] if self.device_pid_presets else "")
            corrupt = f"; {data['corrupt_records']} corrupt record(s) preserved" if data["corrupt_records"] else ""
            self.device_pid_status.set(f"Cube stores {len(self.device_pid_presets)}/{MAX_PRESETS} presets{corrupt}")
            for panel in self.panels:
                if isinstance(panel, TuningPanel): panel.rebuild_device_presets()
        elif mid == "PID_PRESET_STATUS":
            data = validate_pid_preset_status(data)
            self.device_pid_status.set(f"{data['operation']} {data['name'] or '(catalog)'}: {data['status']}")
            if data["status"] == "OK" and data["operation"] == "ACTIVATE":
                self.device_pid_active = data["name"]
                config = data["configuration"]
                self.device_pid_status.set(
                    f"Active Cube RPM PID: {data['name']} (generation {config['generation']}; "
                    f"Kp={config['kp_rpm_per_rad']:g}, Ki={config['ki_rpm_per_rad_s']:g}, "
                    f"Kd={config['kd_rpm_s_per_rad']:g})")
                self.get_device_pid_presets(quiet=True)
            elif data["status"] == "OK" and data["operation"] in {"SAVE", "DELETE"}:
                self.get_device_pid_presets(quiet=True)
        elif mid == "SENSOR_CALIBRATION_STATUS":
            V.validate_sensor_calibration_status(data)
            self._cube_calibration_status_var.set(
                "Cube estimator calibration queued; control remains unauthorized")
            self._log("INFO", "Cube queued estimator calibration for its owner task; no actuator authority granted")
        elif mid == "STABILIZATION_STATUS":
            V.validate_stabilization_status(data)
            self.stabilization_device_status = data
            self.stabilization_preview_var.set(
                f"Cube {data['state'].lower()}: {data['detail']}")
            self._refresh_estimator_sources_controls()
            self._refresh_stabilization_controls()
            for panel in self.panels:
                if isinstance(panel, TuningPanel): panel.rebuild_device_presets()
        elif mid == "ESTIMATOR_SOURCES_STATUS":
            V.validate_estimator_sources_status(data)
            self.estimator_sources_status = data
            if data["applied"]:
                self.estimator_sources_pending = False
                self.estimator_sources_readback.reset()
                for key in self.estimator_source_vars:
                    self.estimator_source_vars[key].set(data[key])
            self._refresh_estimator_sources_controls()
        elif mid == "COMMAND_REJECTED":
            V.validate_command_rejected(data)
            kind = self.recent_kind.get(data["ref_seq"], "?")
            self.last_rejection = (kind, data["reason"], data["detail"])
            self._log("WARN", f"{kind} rejected: {data['reason']} - {data['detail']}")
            if kind in ("SET_WHEEL_RPM", "STOP_WHEELS"):
                motor_rpm_panel = getattr(self, "motor_rpm_panel", None)
                if motor_rpm_panel is not None:
                    motor_rpm_panel.command_rejected(kind, data["reason"], data["detail"])
            if kind in ("MOTOR_CHECK_START", "MOTOR_CHECK_ABORT"):
                self.motor_test_panel.command_rejected(
                    kind, f"{data['reason']} — {data['detail']}")
            elif kind in ("MOTOR_PULSE_START", "MOTOR_PULSE_ABORT"):
                self.motor_pulse_panel.rejected(kind, data["reason"], data["detail"])
            elif kind == "APPLY_SENSOR_CALIBRATION":
                self._cube_calibration_status_var.set(
                    f"Cube rejected calibration: {data['reason']} — {data['detail']}")
            elif kind in ("STABILIZATION_COMMAND", "GET_STABILIZATION_STATUS"):
                self.stabilization_preview_var.set(
                    f"Cube rejected stabilization request: {data['reason']} — {data['detail']}")
            elif kind in ("SET_ESTIMATOR_SOURCES", "GET_ESTIMATOR_SOURCES"):
                if kind == "GET_ESTIMATOR_SOURCES" and self.estimator_sources_pending:
                    self.estimator_sources_readback.rejected_or_missing(time.monotonic())
                    self.estimator_sources_status_var.set(
                        f"Source readback rejected; retrying: {data['reason']} — {data['detail']}")
                else:
                    self.estimator_sources_pending = False
                    self.estimator_sources_readback.reset()
                    self.estimator_sources_status_var.set(
                        f"Estimator source command rejected: {data['reason']} — {data['detail']}")
                self._refresh_estimator_sources_controls()
        elif mid == "MOTOR_CHECK_STATUS":
            V.validate_motor_check_status(data)
            self.motor_test_panel.update_status(data["state"], data["motor_number"],
                                                data["power_percent"], data["detail"])
        elif mid == "MOTOR_PULSE_STATUS":
            V.validate_motor_pulse_status(data)
            self.motor_pulse_panel.device_status(data)
        elif mid == "MOTOR_DIAGNOSTICS":
            self.motor_diagnostics = validate_motor_diagnostics(data)
            self.motor_diagnostics_rx = rx_s
            self.motor_telemetry.update_diagnostics(self.motor_diagnostics, rx_s)
            self.motor_test_panel.update_diagnostics(self.motor_diagnostics)
        elif mid == "MOTOR_POLL_TIMING":
            self.motor_poll_timing = validate_motor_poll_timing(data)
            if hasattr(self, "motor_diagnostics_view"):
                self.motor_diagnostics_view.update_poll_timing(self.motor_poll_timing)
        elif mid == "MOTOR_SPEEDS":
            speeds = validate_motor_speeds(data)
            self.motor_telemetry.update_speeds(speeds, rx_s)
            self.motor_rpm_plot_model.update_measured(speeds, rx_s)
        elif mid == "SYSTEM_STATUS":
            validate_system_status(data)
            self.status, self.status_rx = data, rx_s
            self._log("INFO", f"SYSTEM_STATUS mode={data.get('mode')} uptime_ms={data.get('uptime_ms')}")
        elif mid == "ATTITUDE_DATA":
            validate_attitude_legacy(data)
            self.att1d, self.att1d_rx = data, rx_s
        elif mid == "ATTITUDE_3D_DATA":
            validate_attitude_3d(data)
            q, r, w = data["quaternion_wxyz"], data["body_rate_rad_s"], data["wheel_speed_relative_rad_s"]
            euler = euler_zyx(q)
            self.att3d = {"q": tuple(float(v) for v in q), "rates": tuple(r), "wheels": tuple(w), "euler": euler}
            self.att3d_rx = rx_s
            self.rx3d_times.append(rx_s)
            nan = float("nan")
            self.hist.append((rx_s, *(euler if euler else (nan, nan, nan)), *r, *w))
            self._update_attitude_panels()
        elif mid == "IMU_DATA":
            self._ingest_imu_sample(validate_imu_data(data), rx_s, source=telemetry_source)
        elif mid == "MAG_DATA":
            self._ingest_mag_sample(validate_mag_data(data), rx_s, source=telemetry_source)
        elif mid == "SENSOR_STATUS":
            self._apply_sensor_status(validate_sensor_status(data))
        elif mid == "LINK_STATUS":
            self._apply_link_status(validate_link_status(data))
        elif mid == "BATTERY_DATA":
            battery = validate_battery_data(data)
            fresh, freshness_reason = self.battery_telemetry_freshness.accept(
                battery, seq=msg.get("seq"), envelope_t_ms=msg.get("t_ms"),
                received_at=rx_s, now=time.monotonic())
            if not fresh:
                self.counters["invalid"] += 1
                self._log("WARN", f"Ignored BATTERY_DATA: {freshness_reason}")
                return
            self.battery_latest = battery
            self.battery_rx = rx_s
            if self.battery_motion_lock.update(battery):
                self._refresh_battery_motor_lock()
            if hasattr(self, "battery_monitor_view"):
                self.battery_monitor_view.update_sample(battery)
            warning_was_active = self.battery_warning_popup_gate.active
            warning_entered = self.battery_warning_popup_gate.update(battery["low_warning"])
            if warning_entered:
                warning_text = low_battery_popup_text(battery)
                self._log("WARN", warning_text.replace("\n", " | "))
                self._show_battery_alert(
                    "warning", "Warning - Low battery", warning_text,
                    "The Cube has completed its one-second warning qualification. "
                    "The SOS buzzer is a one-shot alert; it can finish while the "
                    "warning remains active.")
            elif warning_was_active and not battery["low_warning"]:
                self._show_battery_alert(
                    "warning", "Battery warning cleared",
                    "The Cube reports that the low-battery warning has cleared "
                    "after its recovery condition.",
                    "This closes the active warning episode. Dismissing this "
                    "window does not change Cube state.")
            if battery["critical_shutdown"] and not self.battery_critical_popup_shown:
                self.battery_critical_popup_shown = True
                critical_pack = (f"{battery['voltage_V']:.2f} V" if battery["available"] else
                                 f"unavailable ({battery['event']})")
                self._show_battery_alert(
                    "critical", "Critical battery - outputs inhibited",
                    "The Cube reports a critical battery inhibit. Motor and motion "
                    "commands are stopped while pack voltage is at or below 21.0 V; "
                    "the Cube remains awake and continues "
                    "telemetry.\n\n"
                    f"Current pack: {critical_pack}; threshold: "
                    f"{battery['critical_shutdown_threshold_V']:.1f} V "
                    "(six-cell average estimate). Individual cell voltages are "
                    "not measured.",
                    "The inhibit clears only after fresh pack readings remain above "
                    "21.0 V for one second and the Cube confirms its stop state. "
                    "The 22.8 V low-battery warning alone does not inhibit motors.")
            elif not battery["critical_shutdown"]:
                if self.battery_critical_popup_shown:
                    self._show_battery_alert(
                        "critical", "Critical battery state cleared",
                        "The Cube reports that pack voltage recovered above 21.0 V "
                        "for one second and the critical battery inhibit cleared.",
                        "The separate low-battery warning may remain active; it "
                        "does not by itself block motor commands.")
                self.battery_critical_popup_shown = False
            voltage = (f"{battery['voltage_V']:.3f} V (raw {battery['raw_voltage_V']:.3f} V)"
                       if battery["available"] else f"Unavailable: {battery['event']}")
            if battery["low_warning"]:
                voltage = "LOW BATTERY WARNING | " + voltage
            pin = f"{battery['adc_pin_mV']:.1f} mV at D0" if battery["adc_pin_mV"] is not None else "No ADC sample"
            debug = battery["warning_debug"]
            buzzer = debug["buzzer"]
            if battery["low_warning"]:
                trigger = "WARNING ASSERTED"
            elif debug["assert_pending"]:
                trigger = f"Below threshold; qualifying {debug['assert_elapsed_ms']} / 1000 ms"
            else:
                trigger = "Not asserting"
            gpio_readback = { -1: "unavailable", 0: "LOW", 1: "HIGH" }[buzzer["gpio_readback"]]
            self._apply_cubo_diagnostics({
                "Battery voltage": voltage,
                "Battery ADC pin": pin,
                "Low battery trigger debug": trigger,
                "Low warning entry count": str(debug["entry_count"]),
                "Buzzer task initialized": (f"YES (error 0x{buzzer['init_error']:x})"
                                              if buzzer["initialized"] else
                                              f"NO (error 0x{buzzer['init_error']:x})"),
                "Buzzer request count": str(buzzer["request_count"]),
                "Buzzer pulse progress": (f"{buzzer['completed_pulses']} completed; "
                                           f"active={buzzer['pulse_active']}"),
                "Buzzer GPIO2 readback": gpio_readback,
                "Buzzer GPIO errors": (f"{buzzer['output_error_count']}; "
                                       f"last=0x{buzzer['last_output_error']:x}"),
            }, {
                "Battery voltage": "INFO" if battery["available"] else "WARN",
                "Low battery trigger debug": "WARN" if battery["low_warning"] or debug["assert_pending"] else "INFO",
                "Buzzer task initialized": "INFO" if buzzer["initialized"] else "ERROR",
                "Buzzer GPIO errors": "ERROR" if buzzer["output_error_count"] else "INFO",
            })
        else:
            self.counters["unknown"] += 1
            self._log("WARN", f"Unknown downlink message ID: {mid}")

    def _update_attitude_panels(self):
        a = self.att3d
        if a is None:
            return
        for label, v in zip(self.q_vals, a["q"]):
            label.configure(text=f"{v:+.5f}")
        self.norm_val.configure(text=f"{math.sqrt(sum(v * v for v in a['q'])):.6f}")
        if a["euler"] is None:
            for label in self.e_vals:
                label.configure(text="n/a")
        else:
            for label, v in zip(self.e_vals, a["euler"]):
                label.configure(text=f"{v * RAD2DEG:+8.2f}\u00B0")
        for label, v in zip(self.rate_vals, a["rates"]):
            label.configure(text=f"{v:+.5f}")
        for label, v in zip(self.wheel_vals, a["wheels"]):
            label.configure(text=f"{v:+.5f}")

    def _drain_events(self):
        try:
            while True:
                event = self.events.get_nowait()
                kind = event[0]
                if kind == "connected":
                    _, s, detail, mode = event
                    self.sock = s
                    self._active_link_mode = mode
                    self.connection_description = detail
                    same_cube_retry = (
                        mode == "Wi-Fi / TCP" and self._tcp_connected_once or
                        mode in ("USB Cable / Serial TMTC", "USB Cable / cubo diagnostics")
                        and self._usb_connected_once)
                    self._clear_current(preserve_telemetry=same_cube_retry)
                    self.image_view.set_source("Wi-Fi/TCP" if mode == "Wi-Fi / TCP" else "USB")
                    self._set_connection(True)
                    if mode == "Wi-Fi / TCP":
                        self._tcp_connected_once = True
                        self._tcp_reconnect_attempt = 0
                        self._tcp_heartbeat_at = time.monotonic()
                        self._cancel_tcp_reconnect()
                    elif mode in ("USB Cable / Serial TMTC", "USB Cable / cubo diagnostics"):
                        self._usb_connected_once = True
                        self._usb_reconnect_attempt = 0
                        self._cancel_usb_reconnect()
                    self._log("INFO", f"Connected: {detail}")
                    if same_cube_retry:
                        self._log("INFO", "Retaining last telemetry as stale history across Wi-Fi retry")
                    threading.Thread(target=self._reader_loop, args=(s, mode), daemon=True).start()
                    if self._is_legacy_diagnostics():
                        self._log("INFO", "Read-only legacy cubo diagnostics connected; no commands will be transmitted.")
                        self.footer.set("Connected to legacy cubo diagnostics. See CUBE DIAGNOSTICS.")
                        if mode == "Wi-Fi / cubo HTTP diagnostics":
                            self._apply_cubo_diagnostics({
                                "IMU live status": "Unavailable: legacy HTTP /log contains gyro bias only, not raw IMU samples",
                                "Camera image stream": "Unavailable: legacy HTTP /log contains counters only, no JPEG pixels",
                            }, "WARN")
                    else:
                        # Discover the device contract before optional
                        # subscriptions. Sending the subscription first was
                        # rejected while capabilities were UNKNOWN, leaving a
                        # fresh link with TX=0 and no telemetry.
                        if mode == "USB Cable / Serial TMTC":
                            # Opening this Cube's native USB Serial/JTAG port
                            # resets the ESP32-S3. Let its startup finish while
                            # the reader drains boot logs and telemetry; then
                            # send the bootstrap requests. Immediate TX during
                            # boot loses the handshake and tears down the link.
                            self.after(2500, self._bootstrap_tmtc, s)
                        else:
                            self._bootstrap_tmtc(s)
                elif kind == "rx":
                    _, s, msg, rx_s = event
                    if s is not self.sock:
                        continue
                    try:
                        self._handle_rx(msg, rx_s)
                    except Exception as e:
                        self.counters["invalid"] += 1
                        self._log("ERROR", f"Telemetry rejected ({msg.get('msg_id')}): {e}")
                elif kind == "cubo_line":
                    _, s, line, rx_s = event
                    if s is self.sock:
                        self._handle_cubo_console_line(line, rx_s)
                elif kind == "error":
                    self._log("ERROR", event[1])
                    self.footer.set(event[1])
                    if not self.connected:
                        self.connecting = False
                        self.connect_btn.configure(state="normal")
                        self.conn_badge.set("\u25CF DISCONNECTED", "DISCONNECTED")
                        self._apply_transport_widgets()
                        self._schedule_tcp_reconnect()
                        self._schedule_usb_reconnect()
                elif kind == "transport_warning":
                    _, s, warning = event
                    if s is self.sock:
                        self._log("WARN", warning)
                elif kind == "lost":
                    _, s, reason = event
                    if self.sock is s:
                        self._log("WARN", reason)
                        reconnect = self._active_link_mode == "Wi-Fi / TCP"
                        self._teardown()
                        if reconnect:
                            self._schedule_tcp_reconnect()
                        elif self._usb_reconnect_enabled and self._usb_endpoint:
                            self._schedule_usb_reconnect()
        except queue.Empty:
            pass
        self.after(50, self._drain_events)

    def _handle_cubo_console_line(self, line, rx_s):
        self.cubo_line_count += 1
        frame = parse_usb_image_frame(line)
        if frame is not None:
            self.cubo_image_count += 1
            self.cubo_image_rx = rx_s
            self._ingest_camera_frame(frame, rx_s, source="USB")
            self._console("RX", f"IMAGE frame={frame['frame_id']} {frame['width']}x{frame['height']} "
                                f"{len(frame['jpeg'])} JPEG bytes")
            self.counter_label.configure(text=f"USB lines {self.cubo_line_count:,}  |  images {self.cubo_image_count:,}")
            return

        sample = parse_sensor_csv_record(line)
        if sample is not None:
            if sample["status"] == "OK":
                values = sample["values"]
                if sample["kind"] == "IMU":
                    self._ingest_imu_sample({"timestamp_us": sample["timestamp_us"],
                        "gyro_rad_s": values[:3], "specific_force_m_s2": values[3:]},
                        rx_s, source="USB")
                else:
                    self._ingest_mag_sample({"timestamp_us": sample["timestamp_us"],
                                             "field_T": values}, rx_s, source="USB")
            updates, level = parse_cubo_log_line(line)
            self._apply_cubo_diagnostics(updates, level)
            if sample["status"] != "OK":
                self._console("RX", line)
            self.counter_label.configure(text=f"USB diagnostic lines {self.cubo_line_count:,}  |  "
                                               f"images {self.cubo_image_count:,}")
            return

        self._console("RX", line)
        updates, level = parse_cubo_log_line(line)
        self._apply_cubo_diagnostics(updates, level)
        if level in ("WARN", "ERROR"):
            self._log(level, line)
        self.counter_label.configure(text=f"USB diagnostic lines {self.cubo_line_count:,}  |  "
                                           f"images {self.cubo_image_count:,}")

    def _ingest_camera_frame(self, frame, rx_s, *, source):
        """Shared complete-frame path for USB recorder frames and TCP chunks."""
        self.camera_frame_rx = rx_s
        self.camera_frame_count += 1
        shown = self.image_view.set_jpeg(frame["jpeg"], frame["width"], frame["height"],
                                         frame["frame_id"], rx_s, source=source)
        image_state = (f"LIVE over {source}: frame {frame['frame_id']}, "
                       f"{frame['width']} x {frame['height']} JPEG" if shown else
                       f"JPEG received over {source}; {self.image_view.last_frame_error or 'viewer rejected frame'}")
        self._apply_cubo_diagnostics({
            "Camera image stream": image_state,
            "Camera pixel level": self.image_view.frame_metrics,
            "Camera target": self.image_view.target_metrics,
            "Camera frame": f"{frame['width']} x {frame['height']} JPEG; "
                            f"frame {frame['frame_id']} over {source}",
        }, "INFO" if shown else "WARN")

    def _apply_cubo_diagnostics(self, updates, level):
        stamp = datetime.now().strftime("%H:%M:%S.%f")[:-3]
        for name, value in updates.items():
            self.cubo_diagnostics[name] = value
            item = self.diagnostic_rows.get(name)
            values = (name, value, stamp)
            row_level = level.get(name, "INFO") if isinstance(level, dict) else level
            if item and self.diagnostic_tree.exists(item):
                self.diagnostic_tree.item(item, values=values, tags=(row_level,))
            else:
                item = self.diagnostic_tree.insert("", "end", values=values, tags=(row_level,))
                self.diagnostic_rows[name] = item

    def _apply_sensor_status(self, status):
        updates = {}
        for channel, label in (("imu", "IMU"), ("magnetometer", "magnetometer"),
                               ("battery", "battery ADC")):
            value = status[channel]
            updates[f"TMTC {label} init"] = value["init"]
            updates[f"TMTC {label} read"] = sensor_read_summary(value)
            updates[f"TMTC {label} samples / errors"] = (
                f"{value['samples']:,} samples; {value['not_ready']:,} not-ready; "
                f"{value['bus_errors']:,} bus errors; {value['invalid']:,} invalid")
        updates["TMTC IMU init stage"] = status["imu_init_stage"]
        timing = status.get("observation_timing")
        if timing is not None:
            updates["Sensor observation schedule"] = (
                f"period {timing['period_us']} µs; starts {timing['starts']:,}; "
                f"skipped {timing['skipped']:,}; overruns {timing['overruns']:,}; "
                f"max late {timing['max_lateness_us'] / 1000.0:.2f} ms; "
                f"max work {timing['max_duration_us'] / 1000.0:.2f} ms; "
                f"clock fault {timing['clock_fault']}")
            for key, label in (("imu_read", "IMU"), ("magnetometer_read", "Magnetometer")):
                read = timing[key]
                mean = read["total_us"] / read["calls"] if read["calls"] else None
                mean_text = "—" if mean is None else f"{mean:.1f} µs"
                updates[f"{label} read timing"] = (
                    f"{read['calls']:,} calls; mean {mean_text}; "
                    f"max {read['max_us'] / 1000.0:.2f} ms")
        for key, address in (("mpu_probe_68", "0x68"), ("mpu_probe_69", "0x69")):
            probe = status[key]
            identity = "" if probe["who_am_i"] == "not available" else f"; WHO_AM_I={probe['who_am_i']}"
            updates[f"MPU probe @{address}"] = f"{probe['i2c_status']}{identity}"
        probe = status["mcp_spi"]
        mcp_registers_unverified = False
        if probe["status"] == "register reads completed":
            if probe["ram_test_status"] != "pass":
                updates["MCP2518FD SPI"] = (
                    f"SPI mode {probe['mode']}; register transactions returned; RAM scratch test {probe['ram_test_status']} "
                    f"(test 0x{probe['ram_test_readback']:08X}, restore 0x{probe['ram_restore_readback']:08X}); "
                    "verify SPI/MISO/CS")
                mcp_registers_unverified = True
            elif probe["oscillator"] == 0 and probe["controller"] == 0:
                # DEVID=0 is normal for MCP2518FD, but all-zero OSC/CiCON is
                # not the documented power-on register state. The driver's
                # successful transfer result alone does not prove SPI integrity.
                updates["MCP2518FD SPI"] = (
                    f"RAM scratch test passed; OSC/CiCON returned zero. DEVID={probe['devid']}")
                mcp_registers_unverified = True
            elif probe["oscillator"] == 0xFFFFFFFF and probe["controller"] == 0xFFFFFFFF:
                updates["MCP2518FD SPI"] = (
                    "Register reads returned all 0xFF; verify SPI/MISO response. "
                    "DEVID=0 is normal")
                mcp_registers_unverified = True
            else:
                updates["MCP2518FD SPI"] = (f"SPI reads completed; DEVID={probe['devid']}, "
                                             f"OSC=0x{probe['oscillator']:08X}, CiCON=0x{probe['controller']:08X}")
        else:
            updates["MCP2518FD SPI"] = probe["status"]
        healthy = all(status[name]["init"] == "ready" and status[name]["bus_errors"] == 0
                      for name in ("imu", "magnetometer"))
        level = "INFO" if healthy else "WARN"
        if mcp_registers_unverified:
            levels = {name: level for name in updates}
            levels["MCP2518FD SPI"] = "WARN"
            self._apply_cubo_diagnostics(updates, levels)
        else:
            self._apply_cubo_diagnostics(updates, level)

    def _apply_link_status(self, status):
        state = status["state"]
        if status["ipv4"]:
            state = f"{state}; IPv4 {status['ipv4']}"
        if status["disconnect_reason"] is not None:
            reason = status["disconnect_reason"]
            labels = {1: "unspecified", 2: "authentication expired", 3: "left access point",
                      4: "AP inactivity timeout", 15: "4-way handshake timeout",
                      201: "AP not found", 202: "authentication failed", 203: "association failed",
                      204: "handshake timeout", 205: "connection failed"}
            state += f"; last disconnect {reason}: {labels.get(reason, 'Wi-Fi reason')}"
        if status["startup_error"] is not None:
            code = status["startup_error"]
            startup = {1: "NVS init failed", 2: "network interface init failed",
                       3: "event loop init failed", 4: "station interface creation failed",
                       5: "hostname setup failed", 6: "Wi-Fi driver init failed",
                       7: "build credentials invalid", 8: "no saved Wi-Fi profile",
                       9: "saved Wi-Fi profile incomplete", 10: "Wi-Fi storage setup failed",
                       11: "Wi-Fi event handler registration failed",
                       12: "IP event handler registration failed", 13: "station mode setup failed",
                       14: "station profile apply failed", 15: "Wi-Fi start failed"}
            state += f"; startup error {code}: {startup.get(code, 'Wi-Fi startup failed')}"
        elif status["state"] == "unavailable":
            state += ("; startup was attempted but no error code was recorded"
                      if status["startup_attempted"] else "; Wi-Fi startup not attempted")
        rssi = (f"{status['rssi_dbm']} dBm" if status["rssi_dbm"] is not None
                else "Unavailable")
        level = "INFO" if status["state"] == "connected" else "WARN"
        self._apply_cubo_diagnostics({"Cube Wi-Fi link": state, "Cube Wi-Fi RSSI": rssi}, level)

    def _ingest_imu_sample(self, sample, rx_s, *, source):
        gyro, accel = sample["gyro_rad_s"], sample["specific_force_m_s2"]
        timestamp_us = sample["timestamp_us"]
        self.cubo_imu_latest = {"gyro": gyro, "accel": accel, "timestamp_us": timestamp_us}
        self.cubo_imu_rx = rx_s
        self.cubo_imu_samples.append((rx_s, gyro, accel, timestamp_us))
        for label, value in zip(self.rate_vals, gyro):
            label.configure(text=f"{value:+.5f}")
        for label, value in zip(self.wheel_vals, accel):
            label.configure(text=f"{value:+.3f}")
        self._apply_cubo_diagnostics({
            "IMU gyroscope (instant, rad/s)": ", ".join(f"{v:+.5f}" for v in gyro),
            "IMU accelerometer (instant, m/s²)": ", ".join(f"{v:+.4f}" for v in accel),
            "IMU sample source": source,
        }, "INFO")
        self._update_sensor_attitude(timestamp_us, gyro, accel, rx_s)

    def _ingest_mag_sample(self, sample, rx_s, *, source):
        field = sample["field_T"]
        self.cubo_mag_rx = rx_s
        self.cubo_mag_latest = {"timestamp_us": sample["timestamp_us"], "field": field}
        self.cubo_mag_samples.append((rx_s, field, sample["timestamp_us"]))
        self._apply_cubo_diagnostics({
            "Magnetometer field (instant, T)": ", ".join(f"{v:+.7g}" for v in field),
            "Magnetometer sample source": source,
        }, "INFO")

    def _paired_mag_for_imu(self, timestamp_us, max_skew_us=100_000):
        """Return the closest recent MAG sample to an IMU timestamp.

        The Cube samples the sensors independently. A 20 ms exact-pair window
        can therefore suppress attitude forever even with healthy streams.
        Bound the age to 100 ms (one typical low-rate MAG interval) so old
        magnetic data is never fed into attitude correction.
        """
        return nearest_magnetometer_field(timestamp_us, self.cubo_mag_samples,
                                          max_skew_us=max_skew_us)

    def _update_sensor_attitude(self, timestamp_us, gyro, accel, received_at):
        session_result = self.face_calibration.result
        if self.usb_attitude_tracker is None and session_result is not None:
            mag_field = self._paired_mag_for_imu(timestamp_us)
            if mag_field is None:
                return
            try:
                mount = session_result["sensor_to_body"]
                mag_ref = session_result["magnetic_reference_world"]
                initial_q = estimate_attitude(accel, mag_field, mount, mag_ref)
                self.usb_attitude_tracker = AttitudeTracker(
                    mount, session_result["gyro_bias_sensor"], mag_ref, initial_q, timestamp_us)
            except CalibrationError as exc:
                self._calibration_status_var.set(f"Attitude reinitializing: {exc}")
                self._calibration_status_state = "ERROR"
                self._sync_calibration_ui()
                return
        if self.usb_attitude_tracker is None:
            return
        mag_field = self._paired_mag_for_imu(timestamp_us)
        try:
            q = self.usb_attitude_tracker.update(timestamp_us, gyro, accel, mag_field)
        except CalibrationError:
            return
        self.usb_attitude_q = q
        self.usb_attitude_rx = received_at
        self._update_usb_attitude_panels(q)

    # ------------------------------------------------------------------- tick
    def _rate_hz(self, now):
        recent = [t for t in self.rx3d_times if now - t <= 2.0]
        if len(recent) < 2 or recent[-1] == recent[0]:
            return 0.0
        return (len(recent) - 1) / (recent[-1] - recent[0])

    def _series(self, first, names, scale, now):
        t_min = now - WINDOW_S - 1.0
        out = []
        for k, name in enumerate(names):
            pts = []
            for entry in self.hist:
                if entry is None:
                    pts.append(None)
                elif entry[0] >= t_min:
                    v = entry[first + k]
                    pts.append((entry[0], v * scale) if math.isfinite(v) else None)
            out.append({"name": name, "color": T.SERIES[k], "points": pts})
        return out

    def _sensor_series(self, rows, component, names, scale, now):
        t_min = now - WINDOW_S - 1.0
        out = []
        for axis, name in enumerate(names):
            points = [(row[0], row[component][axis] * scale)
                      for row in rows if row[0] >= t_min]
            out.append({"name": name, "color": T.SERIES[axis], "points": points})
        return out

    def _tick(self):
        now = time.monotonic()
        motor_rows = self.motor_telemetry.rows(now)
        self.motor_overview_view.render(motor_rows)
        self.motor_diagnostics_view.render(motor_rows)
        if hasattr(self, "motor_rpm_panel"):
            self.motor_rpm_panel.render(now)
        self.motor_pulse_panel.refresh()
        self.motor_pulse_panel.update_feedback(motor_rows)
        self._tick_n += 1
        self._poll_estimator_sources_readback(now)
        self._advance_face_calibration(now)
        self.image_view.set_availability(self.availability(self.camera_frame_rx))
        s3 = self.availability(self.att3d_rx)
        age3 = None if self.att3d_rx is None else now - self.att3d_rx
        local_q = self.usb_attitude_q
        device_q = None if self.att3d is None else self.att3d.get("q")
        pose_q = local_q if local_q is not None else device_q
        pose_rx = self.usb_attitude_rx if local_q is not None else self.att3d_rx
        view_state = self.availability(pose_rx) if pose_q is not None else "NO DATA"
        pose_no_data = ("Click CALIBRATE, then align one face from each cube axis."
                        if self.face_calibration.phase != "done" else
                        "Waiting for fresh attitude or IMU/magnetometer samples.")
        self.cube.set_pose(pose_q, view_state,
                           None if pose_rx is None or view_state != "STALE" else now - pose_rx,
                           None if pose_q is not None else pose_no_data)
        self.cube.render()
        self._refresh_stabilization_preview()
        if self._tick_n % 2 == 0:
            raw_sensor_mode = bool(self.cubo_imu_samples or self.cubo_mag_samples)
            if raw_sensor_mode:
                if self.usb_attitude_tracker is not None:
                    self.attitude_subtitle_var.set(
                        "IMU/MAG estimate  |  yaw referenced to local magnetic north")
                elif self.face_calibration.phase == "capturing":
                    self.attitude_subtitle_var.set("Face alignment capture  |  keep the selected face upward")
                elif self.face_calibration.captures:
                    self.attitude_subtitle_var.set(
                        f"IMU alignment {len(self.face_calibration.captures)}/3 faces  |  select another axis")
                else:
                    self.attitude_subtitle_var.set("Select CALIBRATE to align IMU axes with cube faces")
                self.rate_card_title.set("RAW GYROSCOPE")
                self.rate_card_subtitle.set("rad/s")
                self.wheel_card_title.set("ACCELEROMETER")
                self.wheel_card_subtitle.set("m/s²")
                for name, axis in zip(self.wheel_axis_names, ("AX", "AY", "AZ")):
                    name.set(axis)
                self.chart_rate.title, self.chart_rate.unit = "RAW GYROSCOPE", "rad/s"
                self.chart_wheel.title, self.chart_wheel.unit = "ACCELEROMETER", "m/s²"
                self.chart_euler.title, self.chart_euler.unit = "MAGNETOMETER FIELD", "µT"
                self.chart_rate.render(self._sensor_series(self.cubo_imu_samples, 1, ("X", "Y", "Z"), 1.0, now), now)
                self.chart_wheel.render(self._sensor_series(self.cubo_imu_samples, 2, ("AX", "AY", "AZ"), 1.0, now), now)
                self.chart_euler.render(self._sensor_series(self.cubo_mag_samples, 1, ("X", "Y", "Z"), 1e6, now), now)
            else:
                self.attitude_subtitle_var.set("quaternion (wxyz)  |  Euler derived for display")
                self.rate_card_title.set("BODY RATE")
                self.rate_card_subtitle.set("rad/s")
                self.wheel_card_title.set("WHEEL X/Y/Z SPEED (relative)")
                self.wheel_card_subtitle.set("rad/s")
                for name, axis in zip(self.wheel_axis_names, ("X", "Y", "Z")):
                    name.set(axis)
                self.chart_rate.title, self.chart_rate.unit = "BODY RATE", "rad/s"
                self.chart_wheel.title, self.chart_wheel.unit = "WHEEL X/Y/Z SPEED (relative)", "rad/s"
                self.chart_euler.title, self.chart_euler.unit = "EULER ANGLES (derived)", "deg"
                self.chart_rate.render(self._series(4, ("X", "Y", "Z"), 1.0, now), now)
                self.chart_wheel.render(self._series(7, ("X", "Y", "Z"), 1.0, now), now)
                self.chart_euler.render(self._series(1, ("ROLL", "PITCH", "YAW"), RAD2DEG, now), now)
            cs = self.availability(self.camera_rx)
            self.camera_view.render(pose_q, self.camera, cs,
                                    None if self.camera_rx is None else now - self.camera_rx,
                                    no_data_message=None)
        if self._tick_n % 4 == 0:
            self._refresh_text(now, s3)
            for panel in self.panels:
                panel.refresh()
            if (self.autopoll.get() and self.connected and now - self.last_poll >= AUTO_POLL_S):
                self.last_poll = now
                self.get_status()
        stabilization_active = (self.stabilization_device_status is not None and
            self.stabilization_device_status["state"] in ("QUEUED", "RUNNING", "STABILIZED"))
        if (stabilization_active and self.connected and
                K.supports(self.caps, "GET_STABILIZATION_STATUS") and
                now - self._last_stabilization_status_poll >= 1.0 and
                not any(kind == "GET_STABILIZATION_STATUS" for kind in self.pending_kind.values())):
            self._last_stabilization_status_poll = now
            self.command("GET_STABILIZATION_STATUS", {}, quiet=True)
        if (self.connected and self._active_link_mode == "Wi-Fi / TCP" and
                now - self._tcp_heartbeat_at >= TCP_HEARTBEAT_S):
            self._tcp_heartbeat_at = now
            if not any(kind == "GET_STATUS" for kind in self.pending_kind.values()):
                self.get_status()
        self.after(50, self._tick)

    def _refresh_text(self, now, s3):
        pose_rx = self.usb_attitude_rx if self.usb_attitude_q is not None else self.att3d_rx
        view_state = self.availability(pose_rx) if pose_rx is not None else "NO DATA"
        self.clock_label.configure(text=datetime.now().strftime("%H:%M:%S"))

        def kpi(key, text, sub, state=None):
            value, subl = self.kpi[key]
            fg = T.STATE_COLORS[state][1] if state else T.TEXT
            value.configure(text=text, fg=fg)
            subl.configure(text=sub)

        mode = self.status["mode"] if self.status else "-"
        kpi("mode", mode, "application state")
        self.mode_badge.set(f"MODE  {mode}", "LIVE" if self.status and self.connected else "NO DATA")
        ctl = self.control if self.connected else None
        self.ctl_badge.set(f"CONTROL  {ctl['mode']}" if ctl else "CONTROL  -",
                           MODE_STATE.get(ctl["mode"], "NO DATA") if ctl else "NO DATA")
        if self.status:
            kpi("uptime", f"{self.status['uptime_ms'] / 1000:,.1f} s",
                f"reported {now - self.status_rx:.1f} s ago")
        else:
            kpi("uptime", "-", "send GET_STATUS")
        link_state = "LIVE" if self.connected else ("CONNECTING" if self.connecting else "DISCONNECTED")
        if self.connected and self.connection_description:
            endpoint = self.connection_description
        elif self.transport_var.get() == "Wi-Fi / TCP":
            endpoint = f"{self.host_var.get()}:{self.port_var.get()} (TCP)"
        elif self.transport_var.get() == "Wi-Fi / cubo HTTP diagnostics":
            endpoint = f"{self.host_var.get()}:80 (HTTP diagnostics)"
        else:
            endpoint = self.serial_port_var.get().strip() or "select serial port"
        kpi("link", "CONNECTED" if self.connected else link_state, endpoint, link_state)
        hz = self._rate_hz(now)
        if self.usb_attitude_q is not None:
            age = now - self.usb_attitude_rx if self.usb_attitude_rx is not None else math.inf
            full_sub = f"IMU/mag estimate  |  {age:.2f} s old" if view_state == "STALE" else "IMU/mag estimate"
        else:
            full_sub = f"{hz:.1f} Hz" if s3 == "LIVE" else (
                "no packet for %.1f s" % (now - self.att3d_rx)
                if self.att3d_rx and s3 == "STALE" else "ATTITUDE_3D_DATA")
        kpi("full", view_state, full_sub, view_state)
        yaw_rad = None
        yaw_rx = None
        yaw_source = "Waiting for attitude telemetry"
        if self.usb_attitude_q is not None:
            estimated_euler = euler_zyx(self.usb_attitude_q)
            if estimated_euler is not None:
                yaw_rad = estimated_euler[2]
            yaw_rx = self.usb_attitude_rx
            yaw_source = "IMU/MAG estimate"
        elif self.att3d is not None:
            if self.att3d["euler"] is not None:
                yaw_rad = self.att3d["euler"][2]
            yaw_rx = self.att3d_rx
            yaw_source = "ATTITUDE_3D_DATA"
        elif self.att1d is not None:
            yaw_rad = self.att1d["yaw_rad"]
            yaw_rx = self.att1d_rx
            yaw_source = f"ATTITUDE_DATA; rate {self.att1d['yaw_rate_rad_s']:+.4f} rad/s"
        yaw_state = self.availability(yaw_rx)
        yaw_text = "n/a" if yaw_rad is None else f"{yaw_rad * RAD2DEG:+.2f}\u00B0"
        if yaw_rad is None and yaw_rx is not None:
            yaw_source = "Yaw undefined at this attitude"
        kpi("yaw", yaw_text, f"{yaw_source} | {yaw_state.lower()}", yaw_state)
        if self._is_legacy_diagnostics():
            prefix = "HTTP log lines" if self.transport_var.get() == "Wi-Fi / cubo HTTP diagnostics" else "USB lines"
            kpi("frames", f"{self.cubo_line_count:,}", f"{prefix}  |  images {self.cubo_image_count:,}")
            self.counter_label.configure(text=f"{prefix} {self.cubo_line_count:,}  |  images {self.cubo_image_count:,}")
        else:
            kpi("frames", f"{self.rx_count:,}", f"TX {self.tx_count}")
        attitude_dim = view_state != "LIVE"
        sensor_dim = (self.cubo_imu_rx is None or now - self.cubo_imu_rx > STALE_AFTER_S)
        for label in (*self.q_vals, *self.e_vals, self.norm_val):
            label.configure(fg=T.MUTED if attitude_dim else T.TEXT)
        for label in (*self.rate_vals, *self.wheel_vals):
            label.configure(fg=T.MUTED if sensor_dim else T.TEXT)
        if self.usb_attitude_q is None and self.att3d is None:
            for label in (*self.q_vals, *self.e_vals, self.norm_val):
                label.configure(fg=T.MUTED)
        if self.last_ack:
            ref, accepted, rtt = self.last_ack
            rtt_text = "" if rtt is None else f"   round trip {rtt:.1f} ms"
            self.ack_label.configure(text=f"Last ACK: ref_seq={ref}  accepted={accepted}{rtt_text}")
        else:
            self.ack_label.configure(text="Last ACK: -")
        self.quality_label.configure(
            text=f"Rejected frames: {self.counters['invalid']}   Unknown IDs: {self.counters['unknown']}")
        if not self._is_legacy_diagnostics():
            self.counter_label.configure(text=f"RX {self.rx_count}   TX {self.tx_count}")

    def _close(self):
        self.disconnect()
        self.destroy()


def _enable_hidpi():
    try:
        import ctypes
        ctypes.windll.shcore.SetProcessDpiAwareness(1)
    except Exception:
        pass


def main(argv=None):
    parser = argparse.ArgumentParser(prog="ground_station", description="Cube ADCS Ground Station")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=5000)
    parser.add_argument("--transport", choices=("tcp", "serial", "console", "cubo-http"), default="tcp",
                        help="initial link mode; console/cubo-http are read-only diagnostics")
    parser.add_argument("--serial-port", default="", help="initial COMx or /dev/tty* serial port")
    parser.add_argument("--baudrate", type=int, default=115200, help="USB serial baud rate (default: 115200)")
    parser.add_argument("--auto-connect", action="store_true", help="connect to the selected initial endpoint at launch")
    parser.add_argument("--read-only", action="store_true",
                        help="allow telemetry queries but block state-changing TMTC commands")
    args = parser.parse_args(argv)
    _enable_hidpi()
    GroundStation(args.host, args.port, args.transport, args.serial_port, args.baudrate,
                  args.auto_connect, read_only=args.read_only).mainloop()


if __name__ == "__main__":
    main()
