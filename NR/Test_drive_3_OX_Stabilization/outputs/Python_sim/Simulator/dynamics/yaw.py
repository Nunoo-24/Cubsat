"""Ideal aligned reaction-wheel dynamics, SI units, explicit simulation time."""
from dataclasses import dataclass
import math

MAX_TIME_US = (1 << 64) - 1


def _finite(name, value):
    if type(value) not in (int, float):
        raise TypeError(f"{name} must be a real int/float, excluding bool")
    try:
        result = float(value)
    except OverflowError as exc:
        raise ValueError(f"{name} is not representable") from exc
    if not math.isfinite(result):
        raise ValueError(f"{name} must be finite")
    return result


def _duration(name, value):
    if type(value) is not int:
        raise TypeError(f"{name} must be an integer, excluding bool")
    if not 0 < value <= MAX_TIME_US:
        raise ValueError(f"{name} must be in [1, 2**64-1]")
    return value


def _run_id(value):
    if not isinstance(value, str) or not value.strip():
        raise ValueError("run_id must be a nonblank string")
    return value


@dataclass(frozen=True)
class Parameters:
    body_inertia_kg_m2: float
    wheel_inertia_kg_m2: float

    def __post_init__(self):
        for name in self.__dataclass_fields__:
            value = _finite(name, getattr(self, name))
            if value <= 0:
                raise ValueError(f"{name} must be positive")
            object.__setattr__(self, name, value)


@dataclass(frozen=True)
class InitialState:
    body_yaw_continuous_rad: float
    body_yaw_rate_rad_s: float
    wheel_speed_relative_rad_s: float

    def __post_init__(self):
        for name in self.__dataclass_fields__:
            object.__setattr__(self, name, _finite(name, getattr(self, name)))


@dataclass(frozen=True)
class AppliedTorques:
    applied_motor_torque_nm: float
    external_body_torque_nm: float = 0.0

    def __post_init__(self):
        for name in self.__dataclass_fields__:
            object.__setattr__(self, name, _finite(name, getattr(self, name)))


@dataclass(frozen=True)
class GroundTruth:
    run_id: str
    epoch: int
    simulation_time_us: int
    body_yaw_continuous_rad: float
    body_yaw_wrapped_rad: float
    body_yaw_rate_rad_s: float
    wheel_speed_relative_rad_s: float
    wheel_speed_absolute_rad_s: float
    total_angular_momentum_kg_m2_rad_s: float


class YawPlant:
    """Single-threaded instance. Each step holds inputs over [t, t+dt).

    Validation and arithmetic failures leave time, state and epoch unchanged.
    Snapshot reads have no side effects. Reset increments a local epoch; callers
    assign run_id for association across instances (no global uniqueness claim).
    """

    def __init__(self, parameters: Parameters, initial_state: InitialState,
                 *, run_id: str, max_substep_us: int = 1000):
        if not isinstance(parameters, Parameters):
            raise TypeError("parameters must be Parameters")
        self._parameters = parameters
        self._max_substep_us = _duration("max_substep_us", max_substep_us)
        self._truth = self._make_truth(initial_state, _run_id(run_id), 0, 0)

    @property
    def parameters(self):
        return self._parameters

    @property
    def max_substep_us(self):
        return self._max_substep_us

    def _make_truth(self, state, run_id, epoch, time_us):
        if not isinstance(state, InitialState):
            raise TypeError("initial_state must be InitialState")
        theta, body, relative = (state.body_yaw_continuous_rad,
                                 state.body_yaw_rate_rad_s,
                                 state.wheel_speed_relative_rad_s)
        absolute = _finite("absolute wheel rate", body + relative)
        p = self._parameters
        # Equivalent to (J_b+J_w)*body + J_w*relative, avoiding an inertia sum.
        momentum = _finite("angular momentum", p.body_inertia_kg_m2 * body
                           + p.wheel_inertia_kg_m2 * absolute)
        wrapped = theta % math.tau
        if wrapped >= math.pi:
            wrapped -= math.tau
        return GroundTruth(run_id, epoch, time_us, theta, wrapped, body,
                           relative, absolute, momentum)

    def snapshot(self) -> GroundTruth:
        return self._truth

    def reset(self, initial_state: InitialState, *, run_id: str) -> GroundTruth:
        candidate = self._make_truth(initial_state, _run_id(run_id),
                                     self._truth.epoch + 1, 0)
        self._truth = candidate
        return candidate

    def step(self, dt_us: int, torques: AppliedTorques) -> GroundTruth:
        dt_us = _duration("dt_us", dt_us)
        if not isinstance(torques, AppliedTorques):
            raise TypeError("torques must be AppliedTorques")
        old = self._truth
        if dt_us > MAX_TIME_US - old.simulation_time_us:
            raise OverflowError("simulation timestamp exceeds uint64 range")
        p = self._parameters
        body_accel = _finite("body acceleration", (
            torques.external_body_torque_nm - torques.applied_motor_torque_nm
        ) / p.body_inertia_kg_m2)
        relative_accel = _finite("relative wheel acceleration",
            torques.applied_motor_torque_nm / p.wheel_inertia_kg_m2 - body_accel)

        def derivative(y):
            return (y[1], body_accel, relative_accel)

        def offset(y, k, h):
            return tuple(a + h*b for a, b in zip(y, k))

        y = (old.body_yaw_continuous_rad, old.body_yaw_rate_rad_s,
             old.wheel_speed_relative_rad_s)
        remaining = dt_us
        while remaining:
            substep = min(remaining, self._max_substep_us)
            h = substep * 1e-6
            k1 = derivative(y)
            k2 = derivative(offset(y, k1, h/2))
            k3 = derivative(offset(y, k2, h/2))
            k4 = derivative(offset(y, k3, h))
            y = tuple(_finite("integrated state", a + h*(b/6 + c/3 + d/3 + e/6))
                      for a, b, c, d, e in zip(y, k1, k2, k3, k4))
            remaining -= substep
        candidate = self._make_truth(InitialState(*y), old.run_id, old.epoch,
                                     old.simulation_time_us + dt_us)
        self._truth = candidate
        return candidate
