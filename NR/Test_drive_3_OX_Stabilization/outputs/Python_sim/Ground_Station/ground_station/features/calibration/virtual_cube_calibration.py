"""Pure math for aligning the USB IMU frame with the virtual cube body.

The calibration uses three stationary face-up captures. A capture associates a
known cube face normal with the measured specific-force direction in sensor
axes. The resulting proper rotation maps sensor vectors into cube-body axes.

Attitude is then available from calibrated gravity and magnetic-field vectors
using TRIAD. World +Z is up and world +X is the local magnetic-north direction
(the initial heading is therefore a local reference, not geographic north).
"""
from __future__ import annotations

import math
import json
import os
from collections.abc import Mapping
from pathlib import Path
import tempfile

FACE_NORMALS = {
    "+X": (1.0, 0.0, 0.0), "-X": (-1.0, 0.0, 0.0),
    "+Y": (0.0, 1.0, 0.0), "-Y": (0.0, -1.0, 0.0),
    "+Z": (0.0, 0.0, 1.0), "-Z": (0.0, 0.0, -1.0),
}
WORLD_UP = (0.0, 0.0, 1.0)
DEFAULT_GRAVITY = 9.80665
CALIBRATION_SCHEMA = 1
CALIBRATION_CAPTURE_WINDOW_S = 2.0
CALIBRATION_MAX_GYRO_RAD_S = 0.15
CALIBRATION_MAX_ACCEL_STD_M_S2 = 0.60
CALIBRATION_MAX_REJECTED_FRACTION = 0.25


def cube_calibration_transfer_payload(result):
    """Convert a validated local face calibration to the Cube TMTC schema v1."""
    if not isinstance(result, Mapping):
        raise CalibrationError("calibration result is unavailable")
    try:
        matrix = tuple(tuple(float(value) for value in row) for row in result["sensor_to_body"])
        gyro = _vec(result["gyro_bias_sensor"], "gyro bias")
        magnetic = _vec(result["magnetic_reference_world"], "magnetic reference")
    except (KeyError, TypeError, ValueError) as exc:
        raise CalibrationError("calibration result has an invalid shape") from exc
    if len(matrix) != 3 or any(len(row) != 3 for row in matrix):
        raise CalibrationError("sensor mounting matrix must be 3 by 3")
    # The Cube independently validates SO(3) and sensor bounds. Check here too,
    # so a malformed stored/in-memory record is never queued for transfer.
    flat = tuple(value for row in matrix for value in row)
    if not all(math.isfinite(value) and -1.0 <= value <= 1.0 for value in flat):
        raise CalibrationError("sensor mounting matrix contains invalid values")
    payload = {
        "schema_version": 1,
        "frame": "CUBE_BODY_SENSOR_TO_BODY_MAGNETIC_NEU",
        "units": "SI",
        "accel_static_correction": "UNCALIBRATED",
        "mag_hard_soft_iron": "UNCALIBRATED",
    }
    payload.update({f"m{row}{col}": matrix[row][col] for row in range(3) for col in range(3)})
    payload.update(dict(zip(("gbx", "gby", "gbz"), gyro)))
    payload.update(dict(zip(("mrx", "mry", "mrz"), magnetic)))
    return payload


def default_calibration_path():
    """Return a writable persistent location for this station's Cube alignment.

    Prefer the user's home directory. Sandboxed launches may make that tree
    read-only while leaving the project writable; in that case keep the file
    beside the repository's local configuration (ignored by Git).
    """
    home_path = Path.home() / ".cube_adcs_calibration.json"
    if os.access(home_path.parent, os.W_OK):
        return home_path
    return Path(__file__).resolve().parents[4] / ".cube_adcs_calibration.json"


def save_face_calibration(path, captures):
    """Atomically persist a validated three-face sensor alignment.

    Live sessions keep accepted faces in an insertion-ordered mapping, while
    JSON restore uses a list. Accept both forms and order mappings by sensor
    timestamp so the saved magnetic reference and initial pose are preserved.
    """
    if isinstance(captures, Mapping):
        try:
            captures = sorted(captures.values(), key=lambda value: value["timestamp_us"])
        except (KeyError, TypeError) as exc:
            raise CalibrationError("captured face mapping has invalid timestamps") from exc
    session = FaceCalibrationSession()
    session.restore(captures)
    payload = {"schema": CALIBRATION_SCHEMA, "captures": session.result["captures"]}
    destination = Path(path)
    destination.parent.mkdir(parents=True, exist_ok=True)
    fd, temporary = tempfile.mkstemp(prefix=destination.name + ".", suffix=".tmp",
                                     dir=str(destination.parent))
    try:
        with os.fdopen(fd, "w", encoding="utf-8") as stream:
            json.dump(payload, stream, allow_nan=False, separators=(",", ":"))
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(temporary, destination)
    except Exception:
        try:
            os.unlink(temporary)
        except OSError:
            pass
        raise


def load_face_calibration(path):
    """Load and revalidate a saved alignment, returning None when absent."""
    source = Path(path)
    if not source.exists():
        return None
    if source.stat().st_size > 8192:
        raise CalibrationError("saved calibration file is too large")
    try:
        payload = json.loads(source.read_text(encoding="utf-8"))
    except (OSError, UnicodeError, json.JSONDecodeError) as exc:
        raise CalibrationError("saved calibration file cannot be read") from exc
    if not isinstance(payload, dict) or set(payload) != {"schema", "captures"} or \
            type(payload["schema"]) is not int or payload["schema"] != CALIBRATION_SCHEMA or \
            not isinstance(payload["captures"], list):
        raise CalibrationError("saved calibration file has an unsupported format")
    session = FaceCalibrationSession()
    session.restore(payload["captures"])
    return session


class CalibrationError(ValueError):
    """A face set or captured vector cannot define a trustworthy alignment."""


def _vec(value, label):
    try:
        out = tuple(float(x) for x in value)
    except (TypeError, ValueError) as exc:
        raise CalibrationError(f"{label} must contain three finite values") from exc
    if len(out) != 3 or not all(math.isfinite(x) for x in out):
        raise CalibrationError(f"{label} must contain three finite values")
    return out


def _dot(a, b):
    return sum(x * y for x, y in zip(a, b))


def _cross(a, b):
    return (a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0])


def _scale(a, k):
    return tuple(x * k for x in a)


def _sub(a, b):
    return tuple(x - y for x, y in zip(a, b))


def _norm(a):
    return math.sqrt(_dot(a, a))


def _unit(a, label):
    length = _norm(a)
    if length <= 1e-12:
        raise CalibrationError(f"{label} has zero length")
    return _scale(a, 1.0 / length)


def _rotation_from_two_pairs(source_a, source_b, target_a, target_b):
    """Proper rotation carrying two non-parallel source vectors to targets."""
    sa, sb = _unit(source_a, "captured acceleration"), _unit(source_b, "captured acceleration")
    ta, tb = _unit(target_a, "face normal"), _unit(target_b, "face normal")
    sb2 = _unit(_cross(sa, sb), "captured face pair")
    tb2 = _unit(_cross(ta, tb), "face-normal pair")
    sb3, tb3 = _cross(sa, sb2), _cross(ta, tb2)
    source_basis, target_basis = (sa, sb2, sb3), (ta, tb2, tb3)
    # R = [target basis] [source basis]^T; bases are stored as columns.
    return tuple(tuple(sum(target_basis[k][i] * source_basis[k][j] for k in range(3))
                       for j in range(3)) for i in range(3))


def _rotation_from_one_pair(source, target):
    """Shortest-arc proper rotation from one direction (twist is unobservable)."""
    a, b = _unit(source, "captured acceleration"), _unit(target, "face normal")
    c = max(-1.0, min(1.0, _dot(a, b)))
    v = _cross(a, b)
    s2 = _dot(v, v)
    if s2 < 1e-16:
        if c > 0.0:
            return ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
        # Choose a deterministic axis perpendicular to a for the 180-degree case.
        ref = min(((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0)),
                  key=lambda e: abs(_dot(a, e)))
        axis = _unit(_cross(a, ref), "half-turn axis")
        return tuple(tuple(2.0 * axis[i] * axis[j] - (1.0 if i == j else 0.0)
                           for j in range(3)) for i in range(3))
    # Rodrigues with unnormalised cross product: R = I + [v]x + [v]x^2/(1+c).
    vx = ((0.0, -v[2], v[1]), (v[2], 0.0, -v[0]), (-v[1], v[0], 0.0))
    vx2 = tuple(tuple(sum(vx[i][k] * vx[k][j] for k in range(3)) for j in range(3))
                for i in range(3))
    return tuple(tuple((1.0 if i == j else 0.0) + vx[i][j] + vx2[i][j] / (1.0 + c)
                       for j in range(3)) for i in range(3))


def rotate(matrix, vector):
    """Apply a 3x3 rotation matrix to a vector."""
    v = _vec(vector, "vector")
    if len(matrix) != 3 or any(len(row) != 3 for row in matrix):
        raise CalibrationError("rotation matrix must be 3x3")
    return tuple(sum(float(matrix[i][j]) * v[j] for j in range(3)) for i in range(3))


def solve_partial_sensor_to_body(captures, gravity_m_s2=DEFAULT_GRAVITY,
                                 max_face_error_deg=20.0, gravity_tolerance_m_s2=2.5):
    """Return a provisional sensor-to-body rotation from one or two faces.

    ``captures`` is an insertion-ordered mapping of face IDs to average
    sensor-frame specific-force vectors. One face fixes the measured up vector
    but leaves twist around that vector unknowable; the shortest-arc rotation
    supplies a deterministic provisional twist. Two distinct axes determine a
    complete proper rotation via TRIAD. This estimate is for live preview only;
    final calibration must use :func:`solve_sensor_to_body` with three axes.
    """
    if not isinstance(captures, Mapping) or not 1 <= len(captures) <= 2:
        raise CalibrationError("partial calibration needs one or two face captures")
    vectors, axes = [], set()
    if not math.isfinite(gravity_m_s2) or gravity_m_s2 <= 0:
        raise CalibrationError("gravity reference must be positive and finite")
    for face, raw in captures.items():
        if face not in FACE_NORMALS:
            raise CalibrationError(f"unknown face {face!r}")
        axis = face[1]
        if axis in axes:
            raise CalibrationError("partial captures must use different cube axes")
        axes.add(axis)
        accel = _vec(raw, f"{face} acceleration")
        if abs(_norm(accel) - gravity_m_s2) > gravity_tolerance_m_s2:
            raise CalibrationError(f"{face} capture magnitude is not close to gravity")
        vectors.append((face, _unit(accel, f"{face} acceleration")))
    if len(vectors) == 1:
        face, measured = vectors[0]
        return _rotation_from_one_pair(measured, FACE_NORMALS[face])
    first, second = vectors
    rotation = _rotation_from_two_pairs(first[1], second[1],
                                        FACE_NORMALS[first[0]], FACE_NORMALS[second[0]])
    limit = math.cos(math.radians(max_face_error_deg))
    for face, measured in vectors:
        aligned = _unit(rotate(rotation, measured), f"{face} aligned acceleration")
        if _dot(aligned, FACE_NORMALS[face]) < limit:
            raise CalibrationError(f"partial face pair does not agree at {face}")
    return rotation


def solve_sensor_to_body(captures, gravity_m_s2=DEFAULT_GRAVITY,
                         max_face_error_deg=20.0, gravity_tolerance_m_s2=2.5):
    """Solve sensor-to-cube rotation from exactly three independent face captures.

    ``captures`` maps face IDs (e.g. ``"+X"``) to average specific force in
    sensor axes, in m/s². Each vector must have gravity-like magnitude. The
    selected faces must cover X, Y and Z once each. The returned tuple-of-tuples
    is a proper rotation matrix; use :func:`rotate` to transform vectors.

    Raises :class:`CalibrationError` for duplicate axes, implausible gravity,
    malformed captures or a three-face fit whose residual exceeds the supplied
    angular tolerance.
    """
    if not isinstance(captures, Mapping) or len(captures) != 3:
        raise CalibrationError("capture exactly three different cube axes")
    normalized = []
    axes = set()
    for face, raw in captures.items():
        if face not in FACE_NORMALS:
            raise CalibrationError(f"unknown face {face!r}")
        axis = face[1]
        if axis in axes:
            raise CalibrationError("the three selected faces must use X, Y and Z once each")
        axes.add(axis)
        accel = _vec(raw, f"{face} acceleration")
        magnitude = _norm(accel)
        if not math.isfinite(gravity_m_s2) or gravity_m_s2 <= 0:
            raise CalibrationError("gravity reference must be positive and finite")
        if abs(magnitude - gravity_m_s2) > gravity_tolerance_m_s2:
            raise CalibrationError(f"{face} capture magnitude is not close to gravity")
        normalized.append((face, _unit(accel, f"{face} acceleration")))

    first, second, third = normalized
    rotation = solve_partial_sensor_to_body(
        {first[0]: _scale(first[1], gravity_m_s2),
         second[0]: _scale(second[1], gravity_m_s2)},
        gravity_m_s2=gravity_m_s2, max_face_error_deg=max_face_error_deg,
        gravity_tolerance_m_s2=gravity_tolerance_m_s2)
    limit = math.cos(math.radians(max_face_error_deg))
    for face, measured in normalized:
        aligned = _unit(rotate(rotation, measured), f"{face} aligned acceleration")
        if _dot(aligned, FACE_NORMALS[face]) < limit:
            raise CalibrationError(
                f"three face captures do not agree (the {face} face residual is too large)"
            )
    return rotation


def average_stationary_window(samples, min_samples=20,
                              max_gyro_rad_s=CALIBRATION_MAX_GYRO_RAD_S,
                              max_accel_std_m_s2=CALIBRATION_MAX_ACCEL_STD_M_S2,
                              gravity_m_s2=DEFAULT_GRAVITY,
                              gravity_tolerance_m_s2=2.5,
                              max_rejected_fraction=CALIBRATION_MAX_REJECTED_FRACTION):
    """Robustly average a mostly-stationary ``(accel_sensor, gyro_sensor)`` window.

    Returns a dict containing average ``accel``, average ``gyro_bias`` and the
    accelerometer vector scatter (RMS standard deviation). A few transient
    samples while the operator settles the face are discarded; sustained motion
    still rejects the capture. Gyro bias is useful only for a still window.
    """
    if len(samples) < min_samples:
        raise CalibrationError(f"need at least {min_samples} IMU samples; keep telemetry live and retry")
    accels, gyros = [], []
    rejected = 0
    for i, sample in enumerate(samples):
        if len(sample) != 2:
            raise CalibrationError("each sample must be (acceleration, gyroscope)")
        accel = _vec(sample[0], f"sample {i} acceleration")
        gyro = _vec(sample[1], f"sample {i} gyroscope")
        if (_norm(gyro) > max_gyro_rad_s or
                abs(_norm(accel) - gravity_m_s2) > gravity_tolerance_m_s2):
            rejected += 1
            continue
        accels.append(accel)
        gyros.append(gyro)
    if rejected / float(len(samples)) > max_rejected_fraction:
        raise CalibrationError("cube moved during capture; place it flat and keep it still for the final 2 seconds")
    if len(accels) < min_samples:
        raise CalibrationError(f"only {len(accels)} usable IMU samples; keep the face still and retry")
    n = float(len(accels))
    mean_accel = tuple(sum(v[i] for v in accels) / n for i in range(3))
    mean_gyro = tuple(sum(v[i] for v in gyros) / n for i in range(3))
    accel_std = math.sqrt(sum(sum((v[i] - mean_accel[i]) ** 2 for v in accels) / n
                              for i in range(3)))
    if accel_std > max_accel_std_m_s2:
        raise CalibrationError("cube moved during capture; place it flat and keep it still for the final 2 seconds")
    magnitude = _norm(mean_accel)
    if abs(magnitude - gravity_m_s2) > gravity_tolerance_m_s2:
        raise CalibrationError("acceleration magnitude is not close to gravity; set the selected face upward and retry")
    return {"accel": mean_accel, "gyro_bias": mean_gyro, "accel_std": accel_std,
            "rejected_samples": rejected, "total_samples": len(samples)}


def magnetic_reference_from_initial_pose(accel_body, mag_body,
                                         min_horizontal_fraction=0.15):
    """Build a local magnetic reference for TRIAD at calibration completion.

    The horizontal field defines world +X and world +Y is east. This chooses an
    arbitrary local yaw zero aligned with magnetic north; declination and
    hard/soft-iron offsets are not calibrated by the three face procedure.
    """
    up = _unit(_vec(accel_body, "body acceleration"), "body acceleration")
    mag = _vec(mag_body, "body magnetic field")
    mag_norm = _norm(mag)
    if mag_norm <= 1e-12:
        raise CalibrationError("magnetic field is too small to define heading")
    vertical = _dot(mag, up)
    horizontal = _norm(_sub(mag, _scale(up, vertical)))
    if horizontal / mag_norm < min_horizontal_fraction:
        raise CalibrationError("magnetic field is too close to vertical to define heading")
    # Preserve measured dip and scale; TRIAD only uses the vector direction.
    return (horizontal, 0.0, vertical)


def _quaternion_from_matrix(r):
    """Convert a proper 3x3 rotation matrix to Hamilton scalar-first form."""
    trace = r[0][0] + r[1][1] + r[2][2]
    if trace > 0:
        s = math.sqrt(trace + 1.0) * 2.0
        q = (0.25 * s, (r[2][1] - r[1][2]) / s,
             (r[0][2] - r[2][0]) / s, (r[1][0] - r[0][1]) / s)
    elif r[0][0] > r[1][1] and r[0][0] > r[2][2]:
        s = math.sqrt(max(0.0, 1.0 + r[0][0] - r[1][1] - r[2][2])) * 2.0
        q = ((r[2][1] - r[1][2]) / s, 0.25 * s,
             (r[0][1] + r[1][0]) / s, (r[0][2] + r[2][0]) / s)
    elif r[1][1] > r[2][2]:
        s = math.sqrt(max(0.0, 1.0 + r[1][1] - r[0][0] - r[2][2])) * 2.0
        q = ((r[0][2] - r[2][0]) / s, (r[0][1] + r[1][0]) / s,
             0.25 * s, (r[1][2] + r[2][1]) / s)
    else:
        s = math.sqrt(max(0.0, 1.0 + r[2][2] - r[0][0] - r[1][1])) * 2.0
        q = ((r[1][0] - r[0][1]) / s, (r[0][2] + r[2][0]) / s,
             (r[1][2] + r[2][1]) / s, 0.25 * s)
    n = math.sqrt(sum(v * v for v in q))
    if not math.isfinite(n) or n <= 1e-12:
        raise CalibrationError("attitude matrix cannot be converted to a quaternion")
    return tuple(v / n for v in q)


def triad_body_to_world(accel_body, mag_body, magnetic_reference_world):
    """Return body-to-world quaternion from simultaneous gravity and magnetic data.

    At rest acceleration points upward. ``magnetic_reference_world`` is the
    fixed local magnetic vector established by
    :func:`magnetic_reference_from_initial_pose`. Returns a Hamilton scalar-first
    quaternion, or raises :class:`CalibrationError` for degenerate vectors.
    """
    up_b = _unit(_vec(accel_body, "body acceleration"), "body acceleration")
    mag_b = _unit(_vec(mag_body, "body magnetic field"), "body magnetic field")
    up_w = WORLD_UP
    mag_w = _unit(_vec(magnetic_reference_world, "world magnetic reference"),
                  "world magnetic reference")
    b2 = _unit(_cross(up_b, mag_b), "body gravity/magnetic pair")
    r2 = _unit(_cross(up_w, mag_w), "world gravity/magnetic pair")
    b3, r3 = _cross(up_b, b2), _cross(up_w, r2)
    body_basis, world_basis = (up_b, b2, b3), (up_w, r2, r3)
    rotation = tuple(tuple(sum(world_basis[k][i] * body_basis[k][j] for k in range(3))
                           for j in range(3)) for i in range(3))
    return _quaternion_from_matrix(rotation)


def estimate_attitude(accel_sensor, mag_sensor, sensor_to_body, magnetic_reference_world):
    """Transform current raw vectors and return a TRIAD body-to-world quaternion."""
    accel_body = rotate(sensor_to_body, accel_sensor)
    mag_body = rotate(sensor_to_body, mag_sensor)
    q = triad_body_to_world(accel_body, mag_body, magnetic_reference_world)
    return q


def face_up_quaternion(face):
    """Return a minimal body-to-world rotation that points ``face`` upward."""
    if face not in FACE_NORMALS:
        raise CalibrationError(f"unknown face {face!r}")
    source = FACE_NORMALS[face]
    dot = max(-1.0, min(1.0, source[2]))
    cross = (source[1], -source[0], 0.0)  # source × world up
    q = (1.0 + dot, *cross)
    n = math.sqrt(sum(x * x for x in q))
    if n <= 1e-12:  # -Z to +Z: choose a deterministic half-turn about X.
        return (0.0, 1.0, 0.0, 0.0)
    return tuple(x / n for x in q)


class FaceCalibrationSession:
    """Three face-up, five-second captures for virtual sensor/body alignment.

    The caller starts each countdown after the user selects a visible face.
    It passes samples from the final stationary second to :meth:`capture`.
    """

    CAPTURE_SECONDS = 5.0

    def __init__(self):
        self.reset()

    def reset(self):
        self.phase = "idle"
        self.captures = {}
        self.selected_face = None
        self.deadline = None
        self.error = ""
        self.result = None

    @property
    def face_states(self):
        states = {face: "green" for face in self.captures}
        if self.phase == "capturing" and self.selected_face:
            states[self.selected_face] = "yellow"
        return states

    def start(self):
        self.reset()
        self.phase = "select"

    def restore(self, captures):
        """Restore only a complete, independently revalidated 3-axis result."""
        if not isinstance(captures, (list, tuple)) or len(captures) != 3:
            raise CalibrationError("saved calibration must contain three face captures")
        proposed = {}
        timestamps = []
        for raw in captures:
            if not isinstance(raw, Mapping) or set(raw) != {
                    "face", "timestamp_us", "accel", "gyro_bias", "mag"}:
                raise CalibrationError("saved face capture has an invalid field set")
            face = raw["face"]
            if not isinstance(face, str) or face not in FACE_NORMALS or face in proposed:
                raise CalibrationError("saved face capture has an invalid or duplicate face")
            timestamp = raw["timestamp_us"]
            if type(timestamp) is not int or timestamp < 0:
                raise CalibrationError("saved face capture timestamp is invalid")
            accel = _vec(raw["accel"], f"{face} acceleration")
            gyro_bias = _vec(raw["gyro_bias"], f"{face} gyro bias")
            mag = _vec(raw["mag"], f"{face} magnetic field")
            if _norm(gyro_bias) > 0.08 or _norm(mag) <= 1e-12:
                raise CalibrationError("saved sensor readings fail calibration limits")
            proposed[face] = {"face": face, "timestamp_us": timestamp,
                              "accel": accel, "gyro_bias": gyro_bias, "mag": mag}
            timestamps.append(timestamp)
        if {face[1] for face in proposed} != {"X", "Y", "Z"}:
            raise CalibrationError("saved captures must cover X, Y and Z once each")
        if any(later <= earlier for earlier, later in zip(timestamps, timestamps[1:])):
            raise CalibrationError("saved face capture timestamps must advance")

        mount = solve_sensor_to_body({face: capture["accel"]
                                      for face, capture in proposed.items()})
        first = next(iter(proposed.values()))
        final = next(reversed(proposed.values()))
        magnetic_reference = magnetic_reference_from_initial_pose(
            rotate(mount, first["accel"]), rotate(mount, first["mag"]))
        gyro_bias = tuple(sum(capture["gyro_bias"][i] for capture in proposed.values()) / 3.0
                          for i in range(3))
        self.captures = proposed
        self.result = {"sensor_to_body": mount, "gyro_bias_sensor": gyro_bias,
                       "magnetic_reference_world": magnetic_reference,
                       "initial_accel_sensor": final["accel"],
                       "initial_mag_sensor": final["mag"],
                       "timestamp_us": final["timestamp_us"],
                       "reference_accel_sensor": first["accel"],
                       "reference_mag_sensor": first["mag"],
                       "captures": tuple(dict(value) for value in proposed.values())}
        self.phase = "done"
        self.selected_face = None
        self.deadline = None
        self.error = ""

    def select_face(self, face, now):
        if self.phase != "select":
            raise CalibrationError("select a face only when the session asks for one")
        if face not in FACE_NORMALS:
            raise CalibrationError(f"unknown face {face!r}")
        if face[1] in {selected[1] for selected in self.captures}:
            raise CalibrationError(f"axis {face[1]} is already calibrated; choose another axis")
        self.selected_face = face
        self.deadline = float(now) + self.CAPTURE_SECONDS
        self.error = ""
        self.phase = "capturing"

    def remaining(self, now):
        if self.phase != "capturing" or self.deadline is None:
            return None
        return max(0.0, self.deadline - float(now))

    def capture(self, imu_samples, mag_samples, now, timestamp_us=None):
        """Accept current face samples or leave the session ready to retry.

        ``imu_samples`` contains ``(accel_sensor, gyro_sensor)`` pairs;
        ``mag_samples`` contains raw sensor-frame vectors in tesla.
        """
        if self.phase != "capturing" or self.deadline is None:
            raise CalibrationError("there is no face capture in progress")
        if float(now) < self.deadline:
            raise CalibrationError("the five-second alignment countdown is still running")
        face = self.selected_face
        try:
            if type(timestamp_us) is not int or timestamp_us < 0:
                raise CalibrationError("capture needs a valid cube IMU timestamp")
            if self.captures and timestamp_us <= next(reversed(self.captures.values()))["timestamp_us"]:
                raise CalibrationError("capture timestamp did not advance; wait for a fresh IMU sample")
            stationary = average_stationary_window(imu_samples)
            if len(mag_samples) < 5:
                raise CalibrationError("not enough magnetometer samples; keep USB telemetry live and retry")
            vectors = [_vec(v, "magnetometer sample") for v in mag_samples]
            mag = tuple(sum(v[i] for v in vectors) / len(vectors) for i in range(3))
            if _norm(mag) <= 1e-12:
                raise CalibrationError("magnetometer field is too small; retry this face")
            proposed = dict(self.captures)
            proposed[face] = {"face": face, "timestamp_us": timestamp_us,
                              "accel": stationary["accel"],
                              "gyro_bias": stationary["gyro_bias"], "mag": mag}
            if len(proposed) == 3:
                mount = solve_sensor_to_body({key: value["accel"] for key, value in proposed.items()})
                first = next(iter(proposed.values()))
                final = next(reversed(proposed.values()))
                reference_accel_body = rotate(mount, first["accel"])
                reference_mag_body = rotate(mount, first["mag"])
                mag_reference = magnetic_reference_from_initial_pose(reference_accel_body, reference_mag_body)
                gyro_bias = tuple(sum(value["gyro_bias"][i] for value in proposed.values()) / 3.0
                                  for i in range(3))
                self.result = {"sensor_to_body": mount, "gyro_bias_sensor": gyro_bias,
                               "magnetic_reference_world": mag_reference,
                               # This latest stationary pose seeds the tracker after
                               # the wizard; heading remains tied to the first face.
                               "initial_accel_sensor": final["accel"],
                               "initial_mag_sensor": final["mag"],
                               "timestamp_us": final["timestamp_us"],
                               "reference_accel_sensor": first["accel"],
                               "reference_mag_sensor": first["mag"],
                               "captures": tuple(dict(value) for value in proposed.values())}
                self.phase = "done"
            else:
                self.phase = "select"
            self.captures = proposed
            self.selected_face = None
            self.deadline = None
            self.error = ""
            return self.result
        except CalibrationError as exc:
            self.phase = "select"
            self.selected_face = None
            self.deadline = None
            self.error = str(exc)
            raise


def _q_multiply(a, b):
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return (aw * bw - ax * bx - ay * by - az * bz,
            aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw)


def _q_normalize(q):
    n = math.sqrt(sum(float(x) * float(x) for x in q))
    if not math.isfinite(n) or n <= 1e-12:
        raise CalibrationError("attitude quaternion is invalid")
    return tuple(float(x) / n for x in q)


def _q_slerp(a, b, amount):
    b = tuple(-x for x in b) if sum(x * y for x, y in zip(a, b)) < 0.0 else b
    dot = max(-1.0, min(1.0, sum(x * y for x, y in zip(a, b))))
    if dot > 0.9995:
        return _q_normalize(tuple(x + amount * (y - x) for x, y in zip(a, b)))
    theta = math.acos(dot)
    sin_theta = math.sin(theta)
    a_scale = math.sin((1.0 - amount) * theta) / sin_theta
    b_scale = math.sin(amount * theta) / sin_theta
    return _q_normalize(tuple(a_scale * x + b_scale * y for x, y in zip(a, b)))


class AttitudeTracker:
    """Gyro-propagated body attitude with slow gravity/magnetic TRIAD correction.

    The correction is deliberately slow because this USB recorder's
    magnetometer has not had a hard/soft-iron calibration. It provides a smooth
    virtual view, not an attitude-control-grade estimate.
    """

    def __init__(self, sensor_to_body, gyro_bias_sensor, magnetic_reference_world,
                 initial_quaternion, initial_timestamp_us, correction_time_constant_s=1.5):
        self.sensor_to_body = sensor_to_body
        self.gyro_bias_sensor = _vec(gyro_bias_sensor, "gyro bias")
        self.magnetic_reference_world = _vec(magnetic_reference_world, "magnetic reference")
        self.quaternion = _q_normalize(initial_quaternion)
        self.timestamp_us = int(initial_timestamp_us)
        self.correction_time_constant_s = float(correction_time_constant_s)

    def update(self, timestamp_us, gyro_sensor, accel_sensor, mag_sensor=None):
        """Propagate on a new sensor timestamp; return the current wxyz pose."""
        timestamp_us = int(timestamp_us)
        if timestamp_us <= self.timestamp_us:
            return self.quaternion
        dt = (timestamp_us - self.timestamp_us) * 1e-6
        self.timestamp_us = timestamp_us
        if dt > 0.25:
            if mag_sensor is not None:
                try:
                    self.quaternion = estimate_attitude(
                        accel_sensor, mag_sensor, self.sensor_to_body, self.magnetic_reference_world)
                except CalibrationError:
                    pass
            return self.quaternion

        gyro_body = rotate(self.sensor_to_body,
                           tuple(_vec(gyro_sensor, "gyroscope")[i] - self.gyro_bias_sensor[i]
                                 for i in range(3)))
        rate = _norm(gyro_body)
        if rate > 1e-12:
            half_angle = 0.5 * rate * dt
            factor = math.sin(half_angle) / rate
            delta = (math.cos(half_angle), *(factor * value for value in gyro_body))
            self.quaternion = _q_normalize(_q_multiply(self.quaternion, delta))

        if mag_sensor is not None:
            try:
                measured = estimate_attitude(
                    accel_sensor, mag_sensor, self.sensor_to_body, self.magnetic_reference_world)
                tau = max(0.05, self.correction_time_constant_s)
                amount = min(0.1, 1.0 - math.exp(-dt / tau))
                self.quaternion = _q_slerp(self.quaternion, measured, amount)
            except CalibrationError:
                pass
        return self.quaternion
