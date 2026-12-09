"""Ideal coupled three-wheel dynamics with explicit time and SI units.

Balanced axisymmetric wheels are fixed in the body. J_lock includes the wheels'
locked axial inertia; J_eff removes that axial part. Default fixture values are
hypothetical, not calibrated hardware. q_WB is Hamilton (w,x,y,z), body -> world.
"""
from dataclasses import dataclass
import math

MAX_TIME_US = (1 << 64) - 1


def _real(name, value):
    if type(value) not in (int, float):
        raise TypeError(f"{name} must be a real int/float, excluding bool")
    try:
        result = float(value)
    except OverflowError as error:
        raise ValueError(f"{name} is not representable") from error
    if not math.isfinite(result):
        raise ValueError(f"{name} must be finite")
    return result


def _vector(name, value, length=3):
    if not isinstance(value, (tuple, list)) or len(value) != length:
        raise ValueError(f"{name} must have {length} components")
    return tuple(_real(name, item) for item in value)


def _matrix(name, value):
    if not isinstance(value, (tuple, list)) or len(value) != 3:
        raise ValueError(f"{name} must have three rows")
    return tuple(_vector(name, row) for row in value)


def _duration(value):
    if type(value) is not int:
        raise TypeError("duration must be integer microseconds, excluding bool")
    if not 0 < value <= MAX_TIME_US:
        raise ValueError("duration must be in [1, 2**64-1]")
    return value


def _run_id(value):
    if not isinstance(value, str) or not value.strip():
        raise ValueError("run_id must be a nonblank string")
    return value


def _dot(a, b):
    return sum(x*y for x, y in zip(a, b))


def _cross(a, b):
    return (a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2],
            a[0]*b[1]-a[1]*b[0])


def _matvec(matrix, vector):
    return tuple(_dot(row, vector) for row in matrix)


def _solve(matrix, rhs):
    """Three-by-three partial-pivot elimination, also checking allocation rank."""
    rows = [list(row) + [value] for row, value in zip(matrix, rhs)]
    scale = max(abs(x) for row in matrix for x in row)
    if not math.isfinite(scale) or scale == 0:
        raise ValueError("singular matrix")
    for column in range(3):
        pivot = max(range(column, 3), key=lambda index: abs(rows[index][column]))
        if abs(rows[pivot][column]) <= scale*1e-12:
            raise ValueError("singular or ill-conditioned matrix")
        rows[column], rows[pivot] = rows[pivot], rows[column]
        divisor = rows[column][column]
        rows[column] = [value/divisor for value in rows[column]]
        for index in range(3):
            if index != column:
                factor = rows[index][column]
                rows[index] = [a-factor*b for a, b in zip(rows[index], rows[column])]
    return tuple(_real("matrix solution", rows[index][3]) for index in range(3))


def _cholesky(matrix):
    scale = max(abs(x) for row in matrix for x in row)
    if not math.isfinite(scale) or scale == 0:
        raise ValueError("inertia must be positive definite")
    if any(abs(matrix[i][j]-matrix[j][i]) > scale*1e-12
           for i in range(3) for j in range(3)):
        raise ValueError("inertia must be symmetric")
    lower = [[0.0]*3 for _ in range(3)]
    for i in range(3):
        for j in range(i+1):
            residual = matrix[i][j]-sum(lower[i][k]*lower[j][k] for k in range(j))
            if i == j:
                if not math.isfinite(residual) or residual <= scale*1e-14:
                    raise ValueError("inertia must be positive definite and well conditioned")
                lower[i][j] = math.sqrt(residual)
            else:
                lower[i][j] = residual/lower[j][j]
    return tuple(tuple(row) for row in lower)


def _spd_solve(lower, rhs):
    y = [0.0]*3
    for i in range(3):
        y[i] = (rhs[i]-sum(lower[i][j]*y[j] for j in range(i)))/lower[i][i]
    x = [0.0]*3
    for i in range(2, -1, -1):
        x[i] = (y[i]-sum(lower[j][i]*x[j] for j in range(i+1, 3)))/lower[i][i]
    return tuple(_real("angular acceleration", value) for value in x)


def _unit_quaternion(value, *, require_unit=True):
    q = _vector("quaternion_wxyz", value, 4)
    length = math.hypot(*q)
    if not math.isfinite(length) or length < 1e-15:
        raise ValueError("quaternion must have finite nonzero norm")
    if require_unit and abs(length-1.0) > 1e-6:
        raise ValueError("input quaternion must be unit length")
    return tuple(value/length for value in q)


def _product(a, b):
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return (aw*bw-ax*bx-ay*by-az*bz, aw*bx+ax*bw+ay*bz-az*by,
            aw*by-ax*bz+ay*bw+az*bx, aw*bz+ax*by-ay*bx+az*bw)


def _rotate(q, vector):
    v = _cross(q[1:], vector)
    u = _cross(q[1:], v)
    return tuple(a+2*(q[0]*b+c) for a, b, c in zip(vector, v, u))


def rotate_vector(quaternion_wxyz, vector):
    """Rotate a body-frame vector to world using unit Hamilton q_WB."""
    q = _unit_quaternion(quaternion_wxyz)
    return _vector("rotated vector", _rotate(q, _vector("vector", vector)))


def inverse_rotate_vector(quaternion_wxyz, vector):
    """Rotate a world-frame vector to body; no Euler-angle approximation."""
    q = _unit_quaternion(quaternion_wxyz)
    return _vector("rotated vector", _rotate((q[0], -q[1], -q[2], -q[3]),
                                              _vector("vector", vector)))


def quaternion_from_euler(roll, pitch, yaw):
    """Hamilton body->world rotation Rz(yaw) Ry(pitch) Rx(roll), radians."""
    r, p, y = (_real("Euler angle", value)/2 for value in (roll, pitch, yaw))
    cr, sr, cp, sp, cy, sy = (math.cos(r), math.sin(r), math.cos(p),
                             math.sin(p), math.cos(y), math.sin(y))
    return _unit_quaternion((cr*cp*cy+sr*sp*sy, sr*cp*cy-cr*sp*sy,
                             cr*sp*cy+sr*cp*sy, cr*cp*sy-sr*sp*cy))


def euler_from_quaternion(quaternion_wxyz):
    """Return (roll,pitch,yaw); Euler display is singular at pitch +/-pi/2."""
    w, x, y, z = _unit_quaternion(quaternion_wxyz)
    return (math.atan2(2*(w*x+y*z), 1-2*(x*x+y*y)),
            math.asin(max(-1.0, min(1.0, 2*(w*y-z*x)))),
            math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z)))


@dataclass(frozen=True)
class Parameters3D:
    locked_inertia_kg_m2: tuple
    wheel_inertias_kg_m2: tuple
    wheel_axes_body: tuple

    def __post_init__(self):
        locked = _matrix("locked inertia", self.locked_inertia_kg_m2)
        wheels = _vector("wheel inertias", self.wheel_inertias_kg_m2)
        if any(value <= 0 for value in wheels):
            raise ValueError("wheel inertias must be positive")
        axes = _matrix("wheel axes", self.wheel_axes_body)
        if any(abs(math.hypot(*axis)-1) > 1e-6 for axis in axes):
            raise ValueError("each wheel axis must be unit length")
        axes = tuple(tuple(value/math.hypot(*axis) for value in axis) for axis in axes)
        allocation = tuple(tuple(axis[i] for axis in axes) for i in range(3))
        _solve(allocation, (0.0, 0.0, 0.0))
        _cholesky(locked)
        effective = tuple(tuple(locked[i][j]-sum(inertia*axis[i]*axis[j]
                            for inertia, axis in zip(wheels, axes))
                            for j in range(3)) for i in range(3))
        lower = _cholesky(effective)
        object.__setattr__(self, "locked_inertia_kg_m2", locked)
        object.__setattr__(self, "wheel_inertias_kg_m2", wheels)
        object.__setattr__(self, "wheel_axes_body", axes)
        object.__setattr__(self, "_allocation", allocation)
        object.__setattr__(self, "_effective", effective)
        object.__setattr__(self, "_lower", lower)

    @property
    def effective_inertia_kg_m2(self):
        return self._effective

    @classmethod
    def hypothetical_orthogonal(cls):
        """Numerical fixture, not the inertia/mounting of the supplied hardware."""
        return cls(((0.021, 0, 0), (0, 0.026, 0), (0, 0, 0.031)),
                   (0.001, 0.001, 0.001),
                   ((1, 0, 0), (0, 1, 0), (0, 0, 1)))


def motor_torques_for_body(parameters, body_reaction_torque_nm):
    """Solve A*u=-tau_body: motor reaction allocation only, without saturation."""
    if not isinstance(parameters, Parameters3D):
        raise TypeError("parameters must be Parameters3D")
    demand = _vector("body reaction torque", body_reaction_torque_nm)
    return _solve(parameters._allocation, tuple(-value for value in demand))


@dataclass(frozen=True)
class InitialState3D:
    quaternion_wxyz: tuple = (1, 0, 0, 0)
    body_rate_rad_s: tuple = (0, 0, 0)
    wheel_speed_relative_rad_s: tuple = (0, 0, 0)

    def __post_init__(self):
        object.__setattr__(self, "quaternion_wxyz", _unit_quaternion(self.quaternion_wxyz))
        for name in ("body_rate_rad_s", "wheel_speed_relative_rad_s"):
            object.__setattr__(self, name, _vector(name, getattr(self, name)))


@dataclass(frozen=True)
class AppliedTorques3D:
    motor_torque_nm: tuple = (0, 0, 0)
    external_body_torque_nm: tuple = (0, 0, 0)

    def __post_init__(self):
        for name in self.__dataclass_fields__:
            object.__setattr__(self, name, _vector(name, getattr(self, name)))


@dataclass(frozen=True)
class GroundTruth3D:
    run_id: str
    epoch: int
    simulation_time_us: int
    quaternion_wxyz: tuple
    body_rate_rad_s: tuple
    wheel_speed_relative_rad_s: tuple
    wheel_speed_absolute_rad_s: tuple
    angular_momentum_body_kg_m2_rad_s: tuple
    angular_momentum_world_kg_m2_rad_s: tuple
    rotational_energy_j: float
    roll_rad: float
    pitch_rad: float
    yaw_rad: float


class ThreeWheelPlant:
    """Coupled RK4 plant. A failed call never commits partial state/time changes."""

    def __init__(self, parameters, initial_state=None, *, run_id, max_substep_us=1000):
        if not isinstance(parameters, Parameters3D):
            raise TypeError("parameters must be Parameters3D")
        self._parameters = parameters
        self._max_substep_us = _duration(max_substep_us)
        self._truth = self._make_truth(initial_state if initial_state is not None else InitialState3D(),
                                       _run_id(run_id), 0, 0)

    @property
    def parameters(self):
        return self._parameters

    @property
    def max_substep_us(self):
        return self._max_substep_us

    def _make_truth(self, state, run_id, epoch, time_us):
        if not isinstance(state, InitialState3D):
            raise TypeError("state must be InitialState3D")
        q, omega, relative = (state.quaternion_wxyz, state.body_rate_rad_s,
                               state.wheel_speed_relative_rad_s)
        p = self._parameters
        absolute = tuple(_real("wheel absolute rate", rate+_dot(axis, omega))
                         for rate, axis in zip(relative, p.wheel_axes_body))
        relative_momentum = _matvec(p._allocation, tuple(j*r for j, r in
                                                        zip(p.wheel_inertias_kg_m2, relative)))
        h_body = _vector("body angular momentum", tuple(a+b for a, b in
                            zip(_matvec(p.locked_inertia_kg_m2, omega), relative_momentum)))
        h_world = _vector("world angular momentum", _rotate(q, h_body))
        energy = _real("rotational energy", 0.5*_dot(omega, _matvec(p._effective, omega))
                       + 0.5*sum(j*r*r for j, r in zip(p.wheel_inertias_kg_m2, absolute)))
        roll, pitch, yaw = euler_from_quaternion(q)
        # Match the shared [-pi,pi) angle boundary even when atan2 returns +pi.
        roll = (roll+math.pi) % math.tau-math.pi
        yaw = (yaw+math.pi) % math.tau-math.pi
        return GroundTruth3D(run_id, epoch, time_us, q, omega, relative, absolute,
                             h_body, h_world, energy, roll, pitch, yaw)

    def snapshot(self):
        return self._truth

    def reset(self, initial_state, *, run_id):
        candidate = self._make_truth(initial_state, _run_id(run_id), self._truth.epoch+1, 0)
        self._truth = candidate
        return candidate

    def step(self, dt_us, torques):
        dt_us = _duration(dt_us)
        if not isinstance(torques, AppliedTorques3D):
            raise TypeError("torques must be AppliedTorques3D")
        old, p = self._truth, self._parameters
        if dt_us > MAX_TIME_US-old.simulation_time_us:
            raise OverflowError("simulation timestamp exceeds uint64")
        motor_body = _matvec(p._allocation, torques.motor_torque_nm)

        def derivative(y):
            q, omega, relative = y[:4], y[4:7], y[7:]
            h_relative = _matvec(p._allocation, tuple(j*r for j, r in
                                                     zip(p.wheel_inertias_kg_m2, relative)))
            h_body = tuple(a+b for a, b in zip(_matvec(p.locked_inertia_kg_m2, omega),
                                               h_relative))
            transport = _cross(omega, h_body)
            alpha = _spd_solve(p._lower, tuple(e-m-g for e, m, g in
                                 zip(torques.external_body_torque_nm, motor_body, transport)))
            wheel_alpha = tuple(_real("relative wheel acceleration", torque/inertia-_dot(axis, alpha))
                                for torque, inertia, axis in zip(torques.motor_torque_nm,
                                               p.wheel_inertias_kg_m2, p.wheel_axes_body))
            q_dot = tuple(value*0.5 for value in _product(q, (0.0, *omega)))
            return q_dot+alpha+wheel_alpha

        def offset(y, k, h):
            return tuple(_real("intermediate state", a+h*b) for a, b in zip(y, k))

        y = old.quaternion_wxyz+old.body_rate_rad_s+old.wheel_speed_relative_rad_s
        remaining = dt_us
        while remaining:
            substep = min(remaining, self._max_substep_us)
            h = substep*1e-6
            k1 = derivative(y)
            k2 = derivative(offset(y, k1, h/2))
            k3 = derivative(offset(y, k2, h/2))
            k4 = derivative(offset(y, k3, h))
            y = tuple(_real("integrated state", a+h*(b/6+c/3+d/3+e/6))
                      for a, b, c, d, e in zip(y, k1, k2, k3, k4))
            y = _unit_quaternion(y[:4], require_unit=False)+y[4:]
            remaining -= substep
        state = InitialState3D(y[:4], y[4:7], y[7:])
        candidate = self._make_truth(state, old.run_id, old.epoch,
                                     old.simulation_time_us+dt_us)
        self._truth = candidate
        return candidate
