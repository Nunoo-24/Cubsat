"""Explicit host C ABI binding to the portable firmware. No implicit build/load.

Exposes implemented C3/C4 and the S2/S3/C5 attitude path. Python owns time,
plant and scheduling. No hardware access is possible here.
"""
import ctypes as c
from dataclasses import dataclass
import math
import os
from pathlib import Path

ABI_VERSION = 1
U32, U64, V3 = c.c_uint32, c.c_uint64, c.c_double * 3


class _Config(c.Structure):
    _fields_ = [("version", U32), ("size", U32), ("axes", c.c_double * 9),
                ("torque", V3), ("speed", V3), ("command_age", U64), ("feedback_age", U64)]


class _Input(c.Structure):
    _fields_ = [("version", U32), ("size", U32), ("now_us", U64), ("dt_us", U64),
                ("epoch", U32), ("enabled", U32), ("body_torque", V3), ("wheel_speed", V3),
                ("wheel_timestamp", U64), ("validity", U32), ("faults_known", U32),
                ("fault_mask", U32), ("reserved", U32)]


class _Output(c.Structure):
    _fields_ = [("version", U32), ("size", U32), ("next_us", U64), ("epoch", U32),
                ("state", U32), ("torque", V3), ("limited_mask", U32), ("reserved", U32)]


def _record(cls):
    value = cls()
    value.version, value.size = ABI_VERSION, c.sizeof(cls)
    return value


def _uint(value, bits, name):
    if type(value) is not int or not 0 <= value < 1 << bits:
        raise ValueError(f"{name} must be a uint{bits}, excluding bool")
    return value


def _vector(value):
    if len(value) != 3 or any(type(x) not in (int, float) or not math.isfinite(x) for x in value):
        raise ValueError("expected three finite SI numbers, excluding bool")
    return V3(*value)


@dataclass(frozen=True)
class ActuatorOutput:
    next_us: int
    epoch: int
    state: int
    motor_torque_nm: tuple
    limited_mask: int


class _NativeInstance:
    def _create_instance(self, library, runtime_directory, config, input_type, operation, output_type=_Output):
        self._handle, self._runtime = c.c_void_p(), None
        self._output_type = output_type
        path = Path(library)
        if not path.is_absolute() or not path.is_file():
            raise ValueError("library must be an existing absolute file path")
        if runtime_directory is not None and os.name == "nt":
            runtime = Path(runtime_directory)
            if not runtime.is_absolute() or not runtime.is_dir():
                raise ValueError("runtime_directory must be an existing absolute directory")
            self._runtime = os.add_dll_directory(str(runtime))
        try:
            self._lib = c.CDLL(str(path))  # C calling convention on Windows too
            lib, ptr = self._lib, c.POINTER
            lib.adcs_bridge_abi_version.argtypes, lib.adcs_bridge_abi_version.restype = [], U32
            for name, args, result in [
                ("sizes", [ptr(U32)], c.c_int32),
                ("create", [ptr(type(config)), ptr(c.c_void_p)], c.c_int32),
                ("destroy", [c.c_void_p], None),
                ("reset", [c.c_void_p, U32], c.c_int32),
                ("step", [c.c_void_p, ptr(input_type), ptr(output_type)], c.c_int32),
            ]:
                fn = getattr(lib, f"adcs_{operation}_{name}")
                fn.argtypes, fn.restype = args, result
                setattr(self, f"_{name}", fn)
            if lib.adcs_bridge_abi_version() != ABI_VERSION:
                raise RuntimeError("unsupported native ABI version")
            sizes = (U32 * 3)()
            self._check(self._sizes(sizes))
            if tuple(sizes) != tuple(c.sizeof(t) for t in (type(config), input_type, output_type)):
                raise RuntimeError("native/ctypes structure layout mismatch")
            self._check(self._create(c.byref(config), c.byref(self._handle)))
        except BaseException:
            self.close()
            raise

    @staticmethod
    def _check(code):
        if code:
            raise ValueError(f"native bridge rejected call (code {code})")

    def _open(self):
        if not self._handle.value:
            raise ValueError("native instance is closed")

    def _input(self, cls, now_us, dt_us, wheel_timestamp_us, epoch, enabled, validity, faults_known, fault_mask):
        self._open()
        if type(enabled) is not bool or type(faults_known) is not bool:
            raise ValueError("enabled and faults_known must be bool")
        value = _record(cls)
        value.now_us, value.dt_us = _uint(now_us, 64, "now"), _uint(dt_us, 64, "duration")
        value.epoch, value.enabled = _uint(epoch, 32, "epoch"), int(enabled)
        value.wheel_timestamp = _uint(wheel_timestamp_us, 64, "wheel timestamp")
        value.validity = _uint(validity, 32, "validity")
        value.faults_known, value.fault_mask = int(faults_known), _uint(fault_mask, 32, "fault mask")
        return value

    def _call_step(self, value):
        output = self._call_native(value)
        return ActuatorOutput(output.next_us, output.epoch, output.state, tuple(output.torque), output.limited_mask)

    def _call_native(self, value):
        output = _record(self._output_type)
        self._check(self._step(self._handle, c.byref(value), c.byref(output)))
        return output

    def reset(self, new_epoch):
        self._open()
        self._check(self._reset(self._handle, _uint(new_epoch, 32, "epoch")))

    def close(self):
        if self._handle.value:
            self._destroy(self._handle)
            self._handle = c.c_void_p()
        if self._runtime is not None:
            self._runtime.close()
            self._runtime = None

    def __enter__(self):
        self._open()
        return self

    def __exit__(self, *_):
        self.close()


class NativeActuator(_NativeInstance):
    """Independent simulation-only C3 path. Close explicitly or use with.

    state: 0 disabled, 1 enabled, 2 config, 3 command, 4 feedback, 5 fault.
    Nonzero ABI return raises and leaves the instance clock unchanged.
    """
    def __init__(self, library, *, runtime_directory=None, axes, max_torque, max_speed,
                 command_max_age_us, feedback_max_age_us):
        config = _record(_Config)
        if len(axes) != 3:
            raise ValueError("expected three wheel axes")
        config.axes = (c.c_double * 9)(*(x for axis in axes for x in _vector(axis)))
        config.torque, config.speed = _vector(max_torque), _vector(max_speed)
        config.command_age = _uint(command_max_age_us, 64, "command age")
        config.feedback_age = _uint(feedback_max_age_us, 64, "feedback age")
        self._create_instance(library, runtime_directory, config, _Input, "actuator")

    def step(self, now_us, dt_us, body_torque, wheel_speed, *, wheel_timestamp_us,
             epoch=0, enabled=True, validity=1, faults_known=True, fault_mask=0):
        value = self._input(_Input, now_us, dt_us, wheel_timestamp_us, epoch, enabled, validity, faults_known, fault_mask)
        value.body_torque, value.wheel_speed = _vector(body_torque), _vector(wheel_speed)
        return self._call_step(value)


class _WheelConfig(c.Structure):
    _fields_ = [("version", U32), ("size", U32), ("torque", V3), ("speed", V3),
                ("command_age", U64), ("feedback_age", U64), ("kp", V3), ("ki", V3),
                ("integral_limit", V3), ("max_dt", U64)]


class _WheelInput(c.Structure):
    _fields_ = [("version", U32), ("size", U32), ("now_us", U64), ("dt_us", U64),
                ("epoch", U32), ("enabled", U32), ("reference", V3), ("measured", V3),
                ("wheel_timestamp", U64), ("validity", U32), ("faults_known", U32),
                ("fault_mask", U32), ("reserved", U32)]


class NativeWheelSpeed(_NativeInstance):
    """C4 compiled wheel-speed PI controller and C3 guards, simulation-only."""
    def __init__(self, library, *, runtime_directory=None, max_torque, max_speed,
                 command_max_age_us, feedback_max_age_us, kp, ki, integral_limit, max_dt_us):
        config = _record(_WheelConfig)
        config.torque, config.speed = _vector(max_torque), _vector(max_speed)
        config.kp, config.ki, config.integral_limit = _vector(kp), _vector(ki), _vector(integral_limit)
        config.command_age = _uint(command_max_age_us, 64, "command age")
        config.feedback_age = _uint(feedback_max_age_us, 64, "feedback age")
        config.max_dt = _uint(max_dt_us, 64, "maximum duration")
        self._create_instance(library, runtime_directory, config, _WheelInput, "wheel")

    def step(self, now_us, dt_us, reference_relative_rad_s, measured_relative_rad_s, *, wheel_timestamp_us,
             epoch=0, enabled=True, validity=1, faults_known=True, fault_mask=0):
        value = self._input(_WheelInput, now_us, dt_us, wheel_timestamp_us, epoch, enabled, validity, faults_known, fault_mask)
        value.reference, value.measured = _vector(reference_relative_rad_s), _vector(measured_relative_rad_s)
        return self._call_step(value)


class _AttitudeConfig(c.Structure):
    _fields_ = [("version", U32), ("size", U32), ("actuator", _Config), ("angle_gain", V3),
                ("rate_gain", V3), ("max_rate", V3), ("attitude_age", U64), ("max_dt", U64), ("field", V3)]


class _AttitudeInput(c.Structure):
    _fields_ = [("version", U32), ("size", U32), ("now_us", U64), ("dt_us", U64),
                ("epoch", U32), ("operation", U32), ("reference_q", c.c_double*4), ("reference_rate", V3),
                ("gyro", V3), ("accel", V3), ("mag", V3), ("wheel", V3),
                ("imu_timestamp", U64), ("mag_timestamp", U64), ("wheel_timestamp", U64),
                ("imu_status", U32), ("mag_status", U32), ("wheel_validity", U32),
                ("faults_known", U32), ("fault_mask", U32), ("reserved", U32)]


class _AttitudeOutput(c.Structure):
    _fields_ = [("version", U32), ("size", U32), ("actuation", _Output),
                ("q", c.c_double*4), ("rate", V3), ("timestamp", U64), ("validity", U32), ("estimator_state", U32)]


@dataclass(frozen=True)
class AttitudeOutput:
    actuation: ActuatorOutput
    estimated_wxyz: tuple
    estimated_body_rate_rad_s: tuple
    estimate_timestamp_us: int
    estimate_validity: int
    estimator_state: int


class NativeAttitude(_NativeInstance):
    """Compiled S2 acquisition -> identity static calibration -> S3 -> C5.

    Simulation only: sensor axes = body axes, declared identity static
    calibration, S3 starting config with supplied fixed magnetic reference.
    No plant attitude/truth input exists on this interface.
    """
    def __init__(self, library, *, runtime_directory=None, axes, max_torque, max_speed,
                 command_max_age_us, feedback_max_age_us, angle_gain, rate_gain, max_rate,
                 attitude_max_age_us, max_dt_us, magnetic_reference_world_T):
        config = _record(_AttitudeConfig)
        config.actuator = _record(_Config)
        if len(axes) != 3:
            raise ValueError("expected three wheel axes")
        config.actuator.axes = (c.c_double*9)(*(x for axis in axes for x in _vector(axis)))
        config.actuator.torque, config.actuator.speed = _vector(max_torque), _vector(max_speed)
        config.actuator.command_age = _uint(command_max_age_us, 64, "command age")
        config.actuator.feedback_age = _uint(feedback_max_age_us, 64, "feedback age")
        config.angle_gain, config.rate_gain, config.max_rate = _vector(angle_gain), _vector(rate_gain), _vector(max_rate)
        config.attitude_age = _uint(attitude_max_age_us, 64, "attitude age")
        config.max_dt = _uint(max_dt_us, 64, "maximum duration")
        config.field = _vector(magnetic_reference_world_T)
        self._create_instance(library, runtime_directory, config, _AttitudeInput, "attitude", _AttitudeOutput)

    def step(self, now_us, dt_us, *, gyro_sensor_rad_s, specific_force_sensor_m_s2, magnetic_sensor_T,
             relative_wheel_rad_s, imu_timestamp_us, mag_timestamp_us, wheel_timestamp_us,
             operation=0, reference_wxyz=(1, 0, 0, 0), reference_body_rate_rad_s=(0, 0, 0), epoch=0,
             imu_status=1, mag_status=1, wheel_validity=1, faults_known=True, fault_mask=0):
        self._open()
        value = _record(_AttitudeInput)
        value.now_us, value.dt_us = _uint(now_us, 64, "now"), _uint(dt_us, 64, "duration")
        value.epoch, value.operation = _uint(epoch, 32, "epoch"), _uint(operation, 32, "operation")
        if len(reference_wxyz) != 4 or any(type(x) not in (int, float) or not math.isfinite(x) for x in reference_wxyz):
            raise ValueError("expected four finite quaternion numbers")
        value.reference_q = (c.c_double*4)(*reference_wxyz)
        value.reference_rate = _vector(reference_body_rate_rad_s)
        value.gyro, value.accel, value.mag = _vector(gyro_sensor_rad_s), _vector(specific_force_sensor_m_s2), _vector(magnetic_sensor_T)
        value.wheel = _vector(relative_wheel_rad_s)
        value.imu_timestamp = _uint(imu_timestamp_us, 64, "IMU timestamp")
        value.mag_timestamp = _uint(mag_timestamp_us, 64, "mag timestamp")
        value.wheel_timestamp = _uint(wheel_timestamp_us, 64, "wheel timestamp")
        value.imu_status, value.mag_status = _uint(imu_status, 32, "IMU status"), _uint(mag_status, 32, "mag status")
        value.wheel_validity, value.fault_mask = _uint(wheel_validity, 32, "wheel validity"), _uint(fault_mask, 32, "fault mask")
        if type(faults_known) is not bool:
            raise ValueError("faults_known must be bool")
        value.faults_known = int(faults_known)
        output = self._call_native(value)
        a = output.actuation
        return AttitudeOutput(ActuatorOutput(a.next_us, a.epoch, a.state, tuple(a.torque), a.limited_mask),
                              tuple(output.q), tuple(output.rate), output.timestamp, output.validity, output.estimator_state)
