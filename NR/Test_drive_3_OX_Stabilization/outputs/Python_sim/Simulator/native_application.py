"""C6 simulation binding. Explicit metadata, typed local actions, no network I/O."""
import ctypes as c
from dataclasses import dataclass
import math
from .native_bridge import (_NativeInstance, _Config, _Output, _record, _uint, _vector,
                            ActuatorOutput, U32, U64, V3)

ACTIONS = {"none": 0, "select": 1, "arm": 2, "disarm": 3, "clear_fault": 4}
MODES = {"standby": 0, "wheel_speed": 1, "body_rate": 2, "attitude": 3}
STOPS = ("none", "operator_disarm", "invalid_config", "hardware_disabled", "reference_expired",
         "wheel_feedback", "attitude_feedback", "driver_fault", "timing", "controller_rejected")
REPLIES = ("none", "accepted", "invalid_reference", "old_sequence", "denied", "fault_latched")


class _Stamp(c.Structure):
    _fields_ = [("timestamp", U64), ("epoch", U32), ("source", U32), ("domain", U32), ("validity", U32)]


@dataclass(frozen=True)
class SampleStamp:
    timestamp_us: int
    epoch: int = 0
    source: int = 1  # normative ABI code: Simulated
    clock_domain: int = 0
    validity: int = 1


def _stamp(meta):
    return _Stamp(_uint(meta.timestamp_us, 64, "sample time"), _uint(meta.epoch, 32, "epoch"),
                  _uint(meta.source, 32, "source"), _uint(meta.clock_domain, 32, "domain"), _uint(meta.validity, 32, "validity"))


def _quaternion(value):
    if len(value) != 4 or any(type(x) not in (int, float) or not math.isfinite(x) for x in value):
        raise ValueError("expected four finite quaternion numbers")
    return (c.c_double*4)(*value)


@dataclass(frozen=True)
class ApplicationReference:
    mode: str
    sequence: int
    stamp: SampleStamp
    wheel_rad_s: tuple = (0, 0, 0)
    body_rate_rad_s: tuple = (0, 0, 0)
    body_to_world: tuple = (0, 0, 0, 0)


class _ApplicationConfig(c.Structure):
    _fields_ = [("version", U32), ("size", U32), ("actuator", _Config), ("kp", V3), ("ki", V3),
                ("integral_limit", V3), ("angle_gain", V3), ("rate_gain", V3), ("max_rate", V3),
                ("max_step", U64), ("reference_timeout", U64), ("attitude_age", U64)]


class _ApplicationInput(c.Structure):
    _fields_ = [("version", U32), ("size", U32), ("now", U64), ("dt", U64), ("uptime", U64),
                ("action", U32), ("reserved", U32), ("reference_stamp", _Stamp), ("sequence", U64),
                ("reference_mode", U32), ("reserved2", U32), ("wheel_reference", V3), ("rate_reference", V3),
                ("q_reference", c.c_double*4), ("attitude_stamp", _Stamp), ("q", c.c_double*4), ("rate", V3),
                ("wheel_stamp", _Stamp), ("wheels", V3), ("faults_known", U32), ("fault_mask", U32)]


class _ApplicationOutput(c.Structure):
    _fields_ = [("version", U32), ("size", U32), ("actuation", _Output), ("mode", U32), ("selected", U32),
                ("armed", U32), ("latched", U32), ("stop", U32), ("reply", U32), ("integral", V3), ("uptime", U64)]


@dataclass(frozen=True)
class ApplicationOutput:
    actuation: ActuatorOutput
    mode: str
    selected_mode: str
    armed: bool
    fault_latched: bool
    stop: str
    reply: str
    integral_nm: tuple
    uptime_ms: int


class NativeApplication(_NativeInstance):
    """Compiled C6 state machine and C4/C5, receiving canonical estimated state.

    Callers must stop applying torque if the ABI raises. A well-formed runtime
    failure is returned as disabled/latched state, not an exception. Simulation
    arming only; the bridge cannot authorize Hardware-origin motor control.
    """
    def __init__(self, library, *, runtime_directory=None, axes, max_torque, max_speed,
                 command_max_age_us, feedback_max_age_us, wheel_kp, wheel_ki, integral_limit,
                 angle_gain, rate_gain, max_rate, max_step_us, reference_timeout_us, attitude_max_age_us):
        value = _record(_ApplicationConfig)
        value.actuator = _record(_Config)
        if len(axes) != 3:
            raise ValueError("expected three wheel axes")
        value.actuator.axes = (c.c_double*9)(*(x for axis in axes for x in _vector(axis)))
        value.actuator.torque, value.actuator.speed = _vector(max_torque), _vector(max_speed)
        value.actuator.command_age = _uint(command_max_age_us, 64, "command age")
        value.actuator.feedback_age = _uint(feedback_max_age_us, 64, "feedback age")
        value.kp, value.ki, value.integral_limit = _vector(wheel_kp), _vector(wheel_ki), _vector(integral_limit)
        value.angle_gain, value.rate_gain, value.max_rate = _vector(angle_gain), _vector(rate_gain), _vector(max_rate)
        value.max_step = _uint(max_step_us, 64, "maximum step")
        value.reference_timeout = _uint(reference_timeout_us, 64, "reference timeout")
        value.attitude_age = _uint(attitude_max_age_us, 64, "attitude age")
        self._create_instance(library, runtime_directory, value, _ApplicationInput, "application", _ApplicationOutput)

    def step(self, now_us, dt_us, *, uptime_ms, attitude_stamp, estimated_wxyz, estimated_body_rate_rad_s,
             wheel_stamp, relative_wheel_rad_s, faults_known=True, fault_mask=0, action="none", reference=None):
        self._open()
        if action not in ACTIONS or type(faults_known) is not bool:
            raise ValueError("unknown action or invalid faults_known")
        value = _record(_ApplicationInput)
        value.now, value.dt, value.uptime = _uint(now_us,64,"now"), _uint(dt_us,64,"duration"), _uint(uptime_ms,64,"uptime")
        value.action = ACTIONS[action]
        value.attitude_stamp, value.wheel_stamp = _stamp(attitude_stamp), _stamp(wheel_stamp)
        value.q, value.rate, value.wheels = _quaternion(estimated_wxyz), _vector(estimated_body_rate_rad_s), _vector(relative_wheel_rad_s)
        value.faults_known, value.fault_mask = int(faults_known), _uint(fault_mask,32,"fault mask")
        if action == "select" and reference is None:
            raise ValueError("select requires a reference")
        if reference is not None:
            if reference.mode not in MODES:
                raise ValueError("unknown reference mode")
            value.reference_stamp, value.sequence = _stamp(reference.stamp), _uint(reference.sequence,64,"reference sequence")
            value.reference_mode = MODES[reference.mode]
            value.wheel_reference = _vector(reference.wheel_rad_s)
            value.rate_reference, value.q_reference = _vector(reference.body_rate_rad_s), _quaternion(reference.body_to_world)
        out = self._call_native(value)
        modes = tuple(MODES)
        a = out.actuation
        return ApplicationOutput(ActuatorOutput(a.next_us,a.epoch,a.state,tuple(a.torque),a.limited_mask),
                                 modes[out.mode],modes[out.selected],bool(out.armed),bool(out.latched),
                                 STOPS[out.stop],REPLIES[out.reply],tuple(out.integral),out.uptime)
