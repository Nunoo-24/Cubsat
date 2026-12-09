"""TMTC ICD 0.7 command vocabulary (additive to ICD 0.2 / 0.3).

One shared definition used by every device (the simulator today, the real cube later) to
validate and dispatch, and by the Ground Station to build its command library, composer and
sliders. Envelope, framing and sequence rules are unchanged: see ``tmtc_protocol``.

Semantics that apply to every command here:

* ``ACK accepted=true`` means "validated and applied by the device". It is NOT proof of
  actuation or of a finished manoeuvre (ICD 0.2).
* A command a device cannot execute is answered with ``ACK accepted=false`` followed by
  ``COMMAND_REJECTED`` carrying one of ``REASONS``.
* Unknown or malformed payloads are rejected; the session stays open.
* The Ground Station commands only the cube's own movement and control. Scene editing of a
  simulation (placing a point, resetting) is not part of this vocabulary.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

SEARCH_PATTERNS = ("YAW_CIRCLE", "PITCH_CIRCLE", "COMBINED")
CONTROL_MODES = ("EXTERNAL", "HOLD", "POINT", "SEARCH", "LOCKED", "TURN", "SPIN", "RETURN", "STOPPED")
AXES = ("YAW", "PITCH", "ROLL")                      # body Z, Y, X (right-hand rotation)
MOTION_COMMANDS = ("TURN_BY", "SPIN", "RETURN_TO_ZERO", "POINT_AT", "SEARCH_START")
REASONS = ("UNKNOWN_COMMAND", "BAD_PAYLOAD", "OUT_OF_RANGE", "UNSUPPORTED", "NOT_ALLOWED_NOW")
DEVICES = ("SIMULATOR", "CUBE")
ZERO_REFERENCES = ("MAGNETIC_NORTH", "POWER_ON", "NONE")
CAMERA_KINDS = ("POINT_ONLY", "JPEG_CHUNKS", "NONE")
LINK_LOSS_ACTIONS = ("HOLD", "STOP", "NONE")
MOTOR_CHECK_COMMANDS = ("MOTOR_CHECK_START", "MOTOR_CHECK_ABORT")
MOTOR_CHECK_STATES = ("IDLE", "RUNNING", "COMPLETE", "ABORTED", "FAULT")
MOTOR_PULSE_COMMANDS = ("MOTOR_PULSE_START", "MOTOR_PULSE_ABORT")
MOTOR_RPM_COMMANDS = ("SET_WHEEL_RPM", "STOP_WHEELS")
MOTOR_FEEDBACK_TIMEOUT_COMMANDS = ("GET_MOTOR_FEEDBACK_TIMEOUT", "SET_MOTOR_FEEDBACK_TIMEOUT")
MOTEUS_CONFIG_PARAMETERS = (
    "servo.max_velocity", "servo.max_velocity_derate",
    "servo.default_velocity_limit", "servo.default_accel_limit",
    "servo.max_current_A", "servo.default_timeout_s", "servo.timeout_mode",
    "servo.timeout_max_torque_Nm", "servo.fault_temperature",
    "servo.temperature_margin", "servo.fet_junction_fault_temperature",
    "servo.fet_junction_temperature_margin", "servo.enable_motor_temperature",
    "servo.motor_fault_temperature", "servo.motor_temperature_margin",
    "servo.motor_thermistor_ohm",
)
STABILIZATION_INTENTS = ("START", "STOP")
STABILIZATION_FACES = ("+X", "-X", "+Y", "-Y", "+Z", "-Z")
ORIGIN_AXES = ("+OX", "-OX", "+OY", "-OY", "+OZ", "-OZ")
STABILIZATION_STATES = ("IDLE", "REJECTED", "QUEUED", "RUNNING", "STABILIZED", "STOPPED", "FAULT")
PID_PRESET_COMMANDS = ("GET_PID_PRESETS", "SAVE_PID_PRESET", "ACTIVATE_PID_PRESET", "DELETE_PID_PRESET")
CALIBRATION_FRAME = "CUBE_BODY_SENSOR_TO_BODY_MAGNETIC_NEU"


class CommandError(ValueError):
    """A rejected command; ``reason`` is one of ``REASONS`` (sent as COMMAND_REJECTED)."""

    def __init__(self, reason, message):
        super().__init__(message)
        self.reason = reason
GAIN_FIELDS = ("kp_nm_rad", "ki_nm_per_rad_s", "kd_nm_s_rad",
               "max_torque_nm", "max_reference_rate_deg_s", "max_wheel_rad_s")


@dataclass(frozen=True)
class Field:
    name: str
    kind: str                    # "number" | "bool" | "enum"
    unit: str = ""
    minimum: float | None = None
    maximum: float | None = None
    default: object = None
    choices: tuple = ()
    required: bool = False
    note: str = ""
    min_abs: float | None = None  # |value| must be at least this (excludes a zero-width band around 0)


@dataclass(frozen=True)
class CommandSpec:
    msg_id: str
    summary: str
    fields: tuple = ()
    at_least_one: bool = False   # partial update: any non-empty subset of the optional fields
    example: dict | None = None


def _number(name, unit, lo, hi, *, default=None, required=False, note="", min_abs=None):
    return Field(name, "number", unit, lo, hi, default, (), required, note, min_abs)


def _preset_name(*, required=True):
    return Field("name", "preset_name", required=required)


COMMANDS = {spec.msg_id: spec for spec in (
    CommandSpec("SET_CONTROL_TELEMETRY",
                "Opt in/out of the periodic CONTROL_STATUS and CAMERA_DATA downlink for this session "
                "(default: off, so ICD 0.3 streams are unchanged).",
                (Field("enabled", "bool", required=True),), example={"enabled": True}),
    CommandSpec("SET_CONTROL_GAINS",
                "Change PID gains and limits of the simulator controller. Send any subset; omitted fields "
                "keep their value. Resets the integral term.",
                (_number("kp_nm_rad", "N*m/rad", .005, 1.0, note="proportional gain"),
                 _number("ki_nm_per_rad_s", "N*m/(rad*s)", 0.0, .5, note="integral gain, 0 = PD only"),
                 _number("kd_nm_s_rad", "N*m*s/rad", .005, 1.0, note="derivative (rate damping) gain"),
                 _number("max_torque_nm", "N*m", .001, .1, note="motor torque limit per wheel"),
                 _number("max_reference_rate_deg_s", "deg/s", 1.0, 360.0, note="slew-rate limit of the reference"),
                 _number("max_wheel_rad_s", "rad/s", 5.0, 500.0, note="relative wheel speed limit")),
                at_least_one=True,
                example={"kp_nm_rad": .08, "ki_nm_per_rad_s": 0.0, "kd_nm_s_rad": .06}),
    CommandSpec("POINT_AT",
                "Command the cube to point body +X (camera axis) at a world direction. Oracle command: "
                "does not use the camera.",
                (_number("azimuth_deg", "deg", -180.0, 180.0, required=True, note="0 = world +X, +90 = world +Y"),
                 _number("elevation_deg", "deg", -90.0, 90.0, required=True, note="positive = up (+Z)")),
                example={"azimuth_deg": 45.0, "elevation_deg": 10.0}),
    CommandSpec("SEARCH_START",
                "Spin to search for the point with the virtual camera: YAW_CIRCLE (camera circles the "
                "vertical axis), PITCH_CIRCLE (camera circles a horizontal axis over the top), COMBINED "
                "(alternates both). On detection the cube locks on and tracks it; if it is lost for 1.5 s "
                "the search resumes.",
                (Field("pattern", "enum", choices=SEARCH_PATTERNS, required=True),
                 _number("rate_deg_s", "deg/s", 1.0, 90.0, default=20.0,
                         note="clamped to 80% of the reference slew limit"),
                 _number("elevation_deg", "deg", -80.0, 80.0, default=0.0,
                         note="camera elevation of the yaw circle")),
                example={"pattern": "COMBINED", "rate_deg_s": 20.0, "elevation_deg": 0.0}),
    CommandSpec("SEARCH_STOP", "Stop searching or tracking and hold the current attitude.", example={}),
    CommandSpec("STOP",
                "Emergency stop: command zero torque on every wheel and latch mode STOPPED. Does not brake "
                "(the body keeps its angular velocity); HOLD clears the latch and brakes.", example={}),
    CommandSpec("TURN_BY",
                "Rotate by delta_deg about a body axis (YAW = body Z, PITCH = body Y, ROLL = body X, right-hand "
                "rule), relative to the current attitude, then hold.",
                (Field("axis", "enum", choices=AXES, required=True),
                 _number("delta_deg", "deg", -180.0, 180.0, required=True, min_abs=1e-6,
                         note="signed angle, not zero"),
                 _number("rate_deg_s", "deg/s", 1.0, 90.0, default=20.0, note="slew rate, clamped to the device limit")),
                example={"axis": "YAW", "delta_deg": 45.0, "rate_deg_s": 20.0}),
    CommandSpec("SPIN",
                "Rotate continuously at rate_deg_s about a body axis until STOP, HOLD or another motion command. "
                "The rate is clamped to 80 % of the reference slew limit.",
                (Field("axis", "enum", choices=AXES, required=True),
                 _number("rate_deg_s", "deg/s", -90.0, 90.0, required=True, min_abs=1.0,
                         note="signed rate, magnitude at least 1")),
                example={"axis": "YAW", "rate_deg_s": 15.0}),
    CommandSpec("RETURN_TO_ZERO",
                "Slew to the zero attitude (yaw = magnetic north, roll and pitch = the device's level reference), "
                "then hold.", example={}),
    CommandSpec("GET_CAPABILITIES",
                "Ask the device which commands and limits it supports; answered with ACK then CAPABILITIES.",
                example={}),
    CommandSpec("MOTOR_CHECK_START",
                "Run configured motor outputs 1, 2 and 3 in sequence for one second each using velocity mode. "
                "The legacy power_percent field is interpreted as a percentage of the device's reviewed RPM ceiling, "
                "not PWM or torque. The device must "
                "enforce its own cutoff and advertise this command only after its channel map and stop path "
                "are verified.",
                (_number("power_percent", "% of reviewed RPM ceiling (legacy field name)", 1.0, 50.0, required=True,
                         note="Ground Station starts at 10% and increases by at most 10 points after each completed run"),),
                example={"power_percent": 10}),
    CommandSpec("MOTOR_CHECK_ABORT",
                "Abort the active sequential motor check and command all outputs to zero.", example={}),
    CommandSpec("SET_WHEEL_RPM",
                "Request a signed target speed for one logical wheel. The device must independently enforce its advertised limit and watchdog.",
                (Field("wheel_index", "integer", minimum=1, maximum=3, required=True),
                 _number("target_rpm", "RPM", -3000.0, 3000.0, required=True)),
                example={"wheel_index": 1, "target_rpm": 250}),
    CommandSpec("STOP_WHEELS", "Stop all wheel outputs and latch the direct RPM command path idle.", example={}),
    CommandSpec("GET_MOTOR_FEEDBACK_TIMEOUT",
                "Read the Cube-local motor feedback stale-stop timeout and its supported range.", example={}),
    CommandSpec("SET_MOTOR_FEEDBACK_TIMEOUT",
                "Set the Cube-local motor feedback stale-stop timeout for the current boot session. "
                "Accepted only while every motor output is idle; reset restores the firmware profile default.",
                (Field("timeout_ms", "integer", "ms", 100, 1500, required=True),),
                example={"timeout_ms": 1250}),
    CommandSpec("GET_MOTEUS_CONFIG",
                "Read one whitelisted moteus controller parameter over CAN diagnostics. This is available only "
                "with motor outputs disabled; it does not change controller configuration.",
                (Field("wheel_index", "integer", minimum=1, maximum=3, required=True),
                 Field("parameter", "enum", choices=MOTEUS_CONFIG_PARAMETERS, required=True)),
                example={"wheel_index": 1, "parameter": "servo.max_velocity"}),
    CommandSpec("MOTOR_PULSE_START",
                "Run one one-second pulse on the Cube's reviewed fixed controller slot. The Cube profile, "
                "not the host, selects the slot, current and duration. No automatic repeat.", example={}),
    CommandSpec("MOTOR_PULSE_ABORT",
                "Abort the one-shot Cube motor pulse and command the selected output to stop.", example={}),
    CommandSpec("STABILIZATION_COMMAND",
                "Start Cube-local attitude stabilization for a calibrated body face and origin axis, or stop the active maneuver. "
                "An accepted ACK means queued only; completion is reported separately.",
                (Field("intent", "enum", choices=STABILIZATION_INTENTS, required=True),
                 Field("face", "enum", choices=STABILIZATION_FACES),
                 Field("origin_axis", "enum", choices=ORIGIN_AXES),
                 Field("pid_preset", "preset_name")),
                example={"intent": "START", "face": "+X", "origin_axis": "+OX", "pid_preset": "SAFE"}),
    CommandSpec("GET_STABILIZATION_STATUS",
                "Read the current Cube-local stabilization state and target.", example={}),
    CommandSpec("SET_ESTIMATOR_SOURCES",
                "Request a change to the estimator sources reported configurable by the Cube. "
                "The device applies accepted changes only while stabilization is disarmed and reports "
                "the applied and configurable state separately. Required or unsupported sources remain fixed.",
                (Field("gyro_enabled", "bool", required=True),
                 Field("magnetometer_enabled", "bool", required=True),
                 Field("camera_enabled", "bool", required=True)),
                example={"gyro_enabled": True, "magnetometer_enabled": True, "camera_enabled": False}),
    CommandSpec("GET_ESTIMATOR_SOURCES",
                "Read the estimator source selection actually applied by the Cube.", example={}),
    CommandSpec("GET_PID_PRESETS",
                "Read the device's saved PID preset catalog (maximum five entries).", example={}),
    CommandSpec("SAVE_PID_PRESET",
                "Save or replace a named RPM-domain Cube stabilization PID preset. Gains produce wheel RPM "
                "references from attitude error/rate; actuator RPM and torque ceilings remain board-profile limits.",
                (_preset_name(),
                 _number("kp_rpm_per_rad", "RPM/rad", 0.0, 6000.0, required=True),
                 _number("ki_rpm_per_rad_s", "RPM/(rad*s)", 0.0, 6000.0, required=True),
                 _number("kd_rpm_s_per_rad", "RPM*s/rad", 0.0, 6000.0, required=True)),
                example={"name": "BALANCED", "kp_rpm_per_rad": .08,
                         "ki_rpm_per_rad_s": 0.0, "kd_rpm_s_per_rad": .06}),
    CommandSpec("ACTIVATE_PID_PRESET", "Select a saved PID preset for the device's local controller.",
                (_preset_name(),), example={"name": "Low power"}),
    CommandSpec("DELETE_PID_PRESET", "Delete a saved PID preset. The active preset cannot be deleted.",
                (_preset_name(),), example={"name": "Low power"}),
    CommandSpec("APPLY_SENSOR_CALIBRATION",
                "Queue validated sensor alignment for the Cube estimator; does not authorize control.",
                (Field("schema_version", "integer", minimum=1, maximum=1, required=True),
                 Field("frame", "enum", choices=(CALIBRATION_FRAME,), required=True),
                 Field("units", "enum", choices=("SI",), required=True),
                 Field("accel_static_correction", "enum", choices=("UNCALIBRATED",), required=True),
                 Field("mag_hard_soft_iron", "enum", choices=("UNCALIBRATED",), required=True),
                 *tuple(_number(f"m{row}{col}", "", -1.0, 1.0, required=True)
                        for row in range(3) for col in range(3)),
                 *tuple(_number(name, "rad/s", -0.081, 0.081, required=True)
                        for name in ("gbx", "gby", "gbz")),
                 *tuple(_number(name, "T", -0.001, 0.001, required=True)
                        for name in ("mrx", "mry", "mrz"))),
                example={"schema_version": 1, "frame": CALIBRATION_FRAME, "units": "SI",
                         "accel_static_correction": "UNCALIBRATED",
                         "mag_hard_soft_iron": "UNCALIBRATED",
                         **{f"m{row}{col}": float(row == col) for row in range(3) for col in range(3)},
                         "gbx": 0.0, "gby": 0.0, "gbz": 0.0,
                         "mrx": 20e-6, "mry": 0.0, "mrz": -40e-6}),
    CommandSpec("HOLD", "Hold the current attitude (cancels POINT_AT, search and lock).", example={}),
)}

RESPONSES = ("CONTROL_STATUS", "CAMERA_DATA", "CAMERA_FRAME_CHUNK", "IMU_DATA", "MAG_DATA", "BATTERY_DATA",
             "SENSOR_STATUS",
             "CAPABILITIES", "COMMAND_REJECTED", "MOTOR_CHECK_STATUS", "MOTOR_PULSE_STATUS",
             "MOTOR_SPEEDS", "MOTOR_DIAGNOSTICS", "MOTOR_POLL_TIMING", "MOTEUS_CONFIG_DATA",
             "PID_PRESETS", "PID_PRESET_STATUS", "SENSOR_CALIBRATION_STATUS",
             "STABILIZATION_STATUS", "ESTIMATOR_SOURCES_STATUS")


def _is_number(value):
    try:
        return type(value) in (int, float) and math.isfinite(value)
    except OverflowError:
        return False


def validate_command(msg_id, data):
    """Return the normalised payload (defaults filled) or raise ``CommandError`` (a ``ValueError``)."""
    spec = COMMANDS.get(msg_id)
    if spec is None:
        raise CommandError("UNKNOWN_COMMAND", f"unknown command {msg_id!r}")
    if not isinstance(data, dict):
        raise CommandError("BAD_PAYLOAD", "payload must be a JSON object")
    names = {f.name for f in spec.fields}
    extra = set(data) - names
    if extra:
        raise CommandError("BAD_PAYLOAD", f"unexpected field(s): {sorted(extra)}")
    if spec.at_least_one and not data:
        raise CommandError("BAD_PAYLOAD", "at least one field is required")
    out = {}
    for f in spec.fields:
        if f.name not in data:
            if f.required:
                raise CommandError("BAD_PAYLOAD", f"missing field {f.name}")
            if f.default is not None:
                out[f.name] = f.default
            continue
        value = data[f.name]
        if f.kind == "bool":
            if type(value) is not bool:
                raise CommandError("BAD_PAYLOAD", f"{f.name} must be a Boolean")
        elif f.kind == "enum":
            if value not in f.choices:
                raise CommandError("BAD_PAYLOAD", f"{f.name} must be one of {list(f.choices)}")
        elif f.kind == "preset_name":
            if (not isinstance(value, str) or not 1 <= len(value) <= 24 or
                    value[0] == " " or value[-1] == " " or
                    any(not (ch.isascii() and (ch.isalnum() or ch in " _-")) for ch in value)):
                raise CommandError("BAD_PAYLOAD", "name must be 1..24 ASCII letters, digits, spaces, '_' or '-'")
        else:
            if not _is_number(value):
                raise CommandError("BAD_PAYLOAD", f"{f.name} must be a finite number")
            if f.kind == "integer" and type(value) is not int:
                raise CommandError("BAD_PAYLOAD", f"{f.name} must be an integer")
            if (f.minimum is not None and value < f.minimum) or (f.maximum is not None and value > f.maximum):
                raise CommandError("OUT_OF_RANGE", f"{f.name} must be in [{f.minimum}, {f.maximum}] {f.unit}")
            if f.min_abs is not None and abs(value) < f.min_abs:
                raise CommandError("OUT_OF_RANGE", f"{f.name} must not be smaller than {f.min_abs} in magnitude")
            if f.kind != "integer":
                value = float(value)
        out[f.name] = value
    if msg_id == "STABILIZATION_COMMAND":
        if out["intent"] == "START":
            required = ("face", "origin_axis", "pid_preset")
            if any(name not in out for name in required):
                raise CommandError("BAD_PAYLOAD", "START requires face, origin_axis and pid_preset")
        elif any(name in out for name in ("face", "origin_axis", "pid_preset")):
            raise CommandError("BAD_PAYLOAD", "STOP accepts only intent")
    return out


def validate_stabilization_status(data):
    """Validate Cube-local stabilization state; queued acceptance is not completion."""
    keys = {"state", "accepted", "stabilized", "intent", "face", "origin_axis", "pid_preset", "detail"}
    if not isinstance(data, dict) or data.keys() != keys:
        raise ValueError("invalid STABILIZATION_STATUS fields")
    if data["state"] not in STABILIZATION_STATES:
        raise ValueError("invalid stabilization state")
    for key in ("accepted", "stabilized"):
        if type(data[key]) is not bool:
            raise ValueError(f"{key} must be Boolean")
    if data["stabilized"] != (data["state"] == "STABILIZED"):
        raise ValueError("stabilized must be true exactly in STABILIZED state")
    if data["state"] == "IDLE":
        if (data["intent"] != "" or data["accepted"] or data["face"] != "" or
                data["origin_axis"] != "" or data["pid_preset"] != ""):
            raise ValueError("IDLE status must have no accepted request or target")
    elif data["state"] == "REJECTED":
        if data["accepted"] or data["intent"] not in STABILIZATION_INTENTS:
            raise ValueError("REJECTED status must identify an unaccepted request")
    elif data["intent"] not in STABILIZATION_INTENTS:
        raise ValueError("invalid stabilization intent")
    elif data["state"] in ("QUEUED", "RUNNING", "STABILIZED", "STOPPED") and not data["accepted"]:
        raise ValueError("active or stopped status must describe an accepted request")
    if data["face"] not in ("",) + STABILIZATION_FACES:
        raise ValueError("invalid stabilization face")
    if data["origin_axis"] not in ("",) + ORIGIN_AXES:
        raise ValueError("invalid stabilization origin axis")
    if not isinstance(data["pid_preset"], str) or len(data["pid_preset"]) > 24:
        raise ValueError("invalid stabilization PID preset")
    if not isinstance(data["detail"], str) or not 0 < len(data["detail"]) <= 80:
        raise ValueError("invalid stabilization detail")
    return True


def validate_estimator_sources_status(data):
    """Validate the estimator's reported applied source selection."""
    keys = {
        "gyro_enabled", "magnetometer_enabled", "camera_enabled",
        "gyro_configurable", "magnetometer_configurable", "camera_configurable",
        "applied", "detail",
    }
    if not isinstance(data, dict) or data.keys() != keys:
        raise ValueError("invalid ESTIMATOR_SOURCES_STATUS fields")
    for key in ("gyro_enabled", "magnetometer_enabled", "camera_enabled",
                "gyro_configurable", "magnetometer_configurable", "camera_configurable",
                "applied"):
        if type(data[key]) is not bool:
            raise ValueError(f"{key} must be Boolean")
    if not isinstance(data["detail"], str) or len(data["detail"]) > 160:
        raise ValueError("invalid estimator source status detail")
    return True


def validate_control_status(data):
    """Application payload of CONTROL_STATUS (endpoint -> GS)."""
    keys = {"mode", "detail", "search_pattern", "point_visible", "gains",
            "error_rad", "requested_motor_torque_nm", "wheel_limited"}
    if not isinstance(data, dict) or data.keys() != keys:
        raise ValueError("invalid CONTROL_STATUS fields")
    if data["mode"] not in CONTROL_MODES:
        raise ValueError("invalid mode")
    if not isinstance(data["detail"], str) or not 0 < len(data["detail"]) <= 80:
        raise ValueError("invalid detail")
    if data["search_pattern"] not in SEARCH_PATTERNS + ("NONE",):
        raise ValueError("invalid search_pattern")
    for key in ("point_visible", "wheel_limited"):
        if type(data[key]) is not bool:
            raise ValueError(f"{key} must be Boolean")
    gains = data["gains"]
    if not isinstance(gains, dict) or gains.keys() != set(GAIN_FIELDS) or not all(map(_is_number, gains.values())):
        raise ValueError("invalid gains")
    if not _is_number(data["error_rad"]) or data["error_rad"] < 0:
        raise ValueError("invalid error_rad")
    torque = data["requested_motor_torque_nm"]
    if not isinstance(torque, list) or len(torque) != 3 or not all(map(_is_number, torque)):
        raise ValueError("invalid requested_motor_torque_nm")
    return True


def validate_camera_data(data):
    """Application payload of CAMERA_DATA (endpoint -> GS): detector result, not an image."""
    keys = {"width", "height", "hfov_deg", "point"}
    if not isinstance(data, dict) or data.keys() != keys:
        raise ValueError("invalid CAMERA_DATA fields")
    for key in ("width", "height"):
        if type(data[key]) is not int or not 2 <= data[key] <= 640:
            raise ValueError(f"invalid {key}")
    if not _is_number(data["hfov_deg"]) or not 10 <= data["hfov_deg"] <= 170:
        raise ValueError("invalid hfov_deg")
    point = data["point"]
    if point is not None:
        if not isinstance(point, dict) or point.keys() != {"x_px", "y_px"} or not all(map(_is_number, point.values())):
            raise ValueError("invalid point")
        if not (0 <= point["x_px"] < data["width"] and 0 <= point["y_px"] < data["height"]):
            raise ValueError("point outside the frame")
    return True


def validate_motor_check_status(data):
    """Validate explicit hardware progress; a command ACK alone is not motor feedback."""
    keys = {"state", "motor_number", "power_percent", "detail"}
    if not isinstance(data, dict) or data.keys() != keys:
        raise ValueError("invalid MOTOR_CHECK_STATUS fields")
    if data["state"] not in MOTOR_CHECK_STATES:
        raise ValueError("invalid motor-check state")
    motor = data["motor_number"]
    if type(motor) is not int or not 0 <= motor <= 3:
        raise ValueError("motor_number must be 0 through 3")
    if (data["state"] == "RUNNING") != (motor in (1, 2, 3)):
        raise ValueError("RUNNING requires motor 1..3; other states require motor 0")
    power = data["power_percent"]
    if not _is_number(power) or not 0.0 <= power <= 50.0:
        raise ValueError("power_percent must be in [0, 50]")
    if not isinstance(data["detail"], str) or len(data["detail"]) > 80:
        raise ValueError("detail must be a string up to 80 characters")
    return True


def validate_motor_pulse_status(data):
    """The one-shot command uses the shared status shape but no host power percentage."""
    validate_motor_check_status(data)
    if data["power_percent"] != 0:
        raise ValueError("MOTOR_PULSE_STATUS power_percent must be zero")
    return True


def validate_sensor_calibration_status(data):
    """Validate the explicit, non-actuating Cube calibration queue response."""
    if not isinstance(data, dict) or data.keys() != {"status", "control_authorized", "schema_version"}:
        raise ValueError("invalid SENSOR_CALIBRATION_STATUS fields")
    if data["status"] != "QUEUED_FOR_OWNER_TASK":
        raise ValueError("invalid sensor calibration status")
    if data["control_authorized"] is not False:
        raise ValueError("sensor calibration must not authorize control")
    if type(data["schema_version"]) is not int or data["schema_version"] != 1:
        raise ValueError("unsupported sensor calibration schema")
    return True


def validate_capabilities(data):
    """Application payload of CAPABILITIES (device -> GS). Unknown command names are allowed (newer device)."""
    keys = {"device", "icd", "commands", "limits", "sensors", "zero_reference", "camera", "link_loss_action"}
    if not isinstance(data, dict) or data.keys() not in (keys, keys | {"wheel_indices"}):
        raise ValueError("invalid CAPABILITIES fields")
    for key, choices in (("device", DEVICES), ("zero_reference", ZERO_REFERENCES), ("camera", CAMERA_KINDS),
                         ("link_loss_action", LINK_LOSS_ACTIONS)):
        if data[key] not in choices:
            raise ValueError(f"invalid {key}")
    if not isinstance(data["icd"], str) or not 0 < len(data["icd"]) <= 16:
        raise ValueError("invalid icd")
    for key, limit in (("commands", 40), ("sensors", 8)):
        value = data[key]
        if not isinstance(value, list) or len(value) > limit or not all(isinstance(v, str) and 0 < len(v) <= 32 for v in value):
            raise ValueError(f"invalid {key}")
    if "wheel_indices" in data:
        wheels = data["wheel_indices"]
        if (not isinstance(wheels, list) or len(wheels) > 3 or
                any(type(wheel) is not int or wheel not in (1, 2, 3) for wheel in wheels) or
                len(set(wheels)) != len(wheels)):
            raise ValueError("wheel_indices must be a unique list containing only 1, 2, 3")
        if wheels and not {"SET_WHEEL_RPM", "STOP_WHEELS"}.issubset(data["commands"]):
            raise ValueError("wheel_indices require advertised direct RPM and stop commands")
    limits = data["limits"]
    if not isinstance(limits, dict) or len(limits) > 16:
        raise ValueError("invalid limits")
    for name, pair in limits.items():
        if (not isinstance(name, str) or not name or not isinstance(pair, list) or len(pair) != 2
                or not all(map(_is_number, pair)) or pair[0] > pair[1]):
            raise ValueError(f"invalid limit {name!r}")
    return True


def validate_command_rejected(data):
    """Application payload of COMMAND_REJECTED (device -> GS), sent right after ACK accepted=false."""
    if not isinstance(data, dict) or data.keys() != {"ref_seq", "reason", "detail"}:
        raise ValueError("invalid COMMAND_REJECTED fields")
    if type(data["ref_seq"]) is not int or data["ref_seq"] < 0:
        raise ValueError("invalid ref_seq")
    if data["reason"] not in REASONS:
        raise ValueError("invalid reason")
    if not isinstance(data["detail"], str) or not 0 < len(data["detail"]) <= 80:
        raise ValueError("invalid detail")
    return True
