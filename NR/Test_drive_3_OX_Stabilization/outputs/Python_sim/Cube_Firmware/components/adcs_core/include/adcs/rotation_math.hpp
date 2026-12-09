#pragma once

// Small 3D vector, matrix and quaternion helpers for the Sensing algorithms (S2+).
//
// Conventions (SHARED_CONTRACT_v0.2, Docs/dynamics/THREE_AXIS.md):
//   * Quaternion q = [w, x, y, z], Hamilton product, scalar first.
//   * q_WB rotates BODY vectors into WORLD coordinates: v_W = q (0, v_B) q*.
//   * Kinematics: q_dot = 0.5 * q (x) (0, omega_B)  (body rate on the right).
//   * Euler display only: R = Rz(yaw) Ry(pitch) Rx(roll).
// Pure functions on S1 value types. No allocation, I/O, clocks or globals.
// Nothing here silently normalizes a quaternion: normalization is explicit and
// reports failure for a zero / non-finite input (contract v0.2).

#include <array>
#include <cmath>
#include <cstddef>

#include "adcs/data_types.hpp"
#include "adcs/sample_validation.hpp"

namespace adcs {

// ---------------------------------------------------------------------------
// Vector3
// ---------------------------------------------------------------------------

[[nodiscard]] constexpr Vector3 add(const Vector3& a, const Vector3& b) noexcept {
    return {a.x + b.x, a.y + b.y, a.z + b.z};
}
[[nodiscard]] constexpr Vector3 sub(const Vector3& a, const Vector3& b) noexcept {
    return {a.x - b.x, a.y - b.y, a.z - b.z};
}
[[nodiscard]] constexpr Vector3 scale(const Vector3& a, double s) noexcept { return {a.x * s, a.y * s, a.z * s}; }
[[nodiscard]] constexpr double dot(const Vector3& a, const Vector3& b) noexcept {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}
[[nodiscard]] constexpr Vector3 cross(const Vector3& a, const Vector3& b) noexcept {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
[[nodiscard]] inline double norm(const Vector3& a) noexcept { return std::sqrt(dot(a, a)); }

// Component access by index 0..2 (x, y, z). Out-of-range indices return z.
[[nodiscard]] constexpr double component(const Vector3& v, int i) noexcept {
    return i == 0 ? v.x : (i == 1 ? v.y : v.z);
}
constexpr void set_component(Vector3& v, int i, double value) noexcept {
    if (i == 0) {
        v.x = value;
    } else if (i == 1) {
        v.y = value;
    } else {
        v.z = value;
    }
}

// Writes the unit vector and returns true only for a finite vector whose norm is
// above min_norm. On failure `out` is left unchanged.
[[nodiscard]] inline bool try_normalize(const Vector3& v, Vector3& out, double min_norm = 1e-12) noexcept {
    if (!is_finite(v)) {
        return false;
    }
    const double n = norm(v);
    if (!std::isfinite(n) || n <= min_norm) {
        return false;
    }
    out = scale(v, 1.0 / n);
    return true;
}

// ---------------------------------------------------------------------------
// Matrix3 (row major)
// ---------------------------------------------------------------------------

struct Matrix3 {
    std::array<std::array<double, 3>, 3> m{};

    [[nodiscard]] static constexpr Matrix3 identity() noexcept {
        Matrix3 r;
        r.m[0][0] = 1.0;
        r.m[1][1] = 1.0;
        r.m[2][2] = 1.0;
        return r;
    }
    [[nodiscard]] static constexpr Matrix3 diagonal(const Vector3& d) noexcept {
        Matrix3 r;
        r.m[0][0] = d.x;
        r.m[1][1] = d.y;
        r.m[2][2] = d.z;
        return r;
    }
};

[[nodiscard]] constexpr Vector3 mul(const Matrix3& a, const Vector3& v) noexcept {
    return {a.m[0][0] * v.x + a.m[0][1] * v.y + a.m[0][2] * v.z,
            a.m[1][0] * v.x + a.m[1][1] * v.y + a.m[1][2] * v.z,
            a.m[2][0] * v.x + a.m[2][1] * v.y + a.m[2][2] * v.z};
}

[[nodiscard]] constexpr Matrix3 mul(const Matrix3& a, const Matrix3& b) noexcept {
    Matrix3 r;
    for (std::size_t i = 0; i < 3; ++i) {
        for (std::size_t j = 0; j < 3; ++j) {
            r.m[i][j] = a.m[i][0] * b.m[0][j] + a.m[i][1] * b.m[1][j] + a.m[i][2] * b.m[2][j];
        }
    }
    return r;
}

[[nodiscard]] constexpr Matrix3 transpose(const Matrix3& a) noexcept {
    Matrix3 r;
    for (std::size_t i = 0; i < 3; ++i) {
        for (std::size_t j = 0; j < 3; ++j) {
            r.m[i][j] = a.m[j][i];
        }
    }
    return r;
}

// [v x] such that skew(v) * u == cross(v, u).
[[nodiscard]] constexpr Matrix3 skew(const Vector3& v) noexcept {
    Matrix3 r;
    r.m[0][1] = -v.z;
    r.m[0][2] = v.y;
    r.m[1][0] = v.z;
    r.m[1][2] = -v.x;
    r.m[2][0] = -v.y;
    r.m[2][1] = v.x;
    return r;
}

[[nodiscard]] inline bool is_finite(const Matrix3& a) noexcept {
    for (const auto& row : a.m) {
        for (const double v : row) {
            if (!std::isfinite(v)) {
                return false;
            }
        }
    }
    return true;
}

[[nodiscard]] constexpr double determinant(const Matrix3& a) noexcept {
    return a.m[0][0] * (a.m[1][1] * a.m[2][2] - a.m[1][2] * a.m[2][1]) -
           a.m[0][1] * (a.m[1][0] * a.m[2][2] - a.m[1][2] * a.m[2][0]) +
           a.m[0][2] * (a.m[1][0] * a.m[2][1] - a.m[1][1] * a.m[2][0]);
}

// ---------------------------------------------------------------------------
// Quaternion
// ---------------------------------------------------------------------------

[[nodiscard]] constexpr Quaternion multiply(const Quaternion& a, const Quaternion& b) noexcept {
    return {a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z, a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
            a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x, a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w};
}

[[nodiscard]] constexpr Quaternion conjugate(const Quaternion& q) noexcept { return {q.w, -q.x, -q.y, -q.z}; }

[[nodiscard]] constexpr double quaternion_dot(const Quaternion& a, const Quaternion& b) noexcept {
    return a.w * b.w + a.x * b.x + a.y * b.y + a.z * b.z;
}

[[nodiscard]] inline double quaternion_norm(const Quaternion& q) noexcept { return std::sqrt(quaternion_dot(q, q)); }

// Explicit normalization. Returns false (out unchanged) for a non-finite or
// near-zero quaternion: an invalid zero quaternion is never turned into a pose.
[[nodiscard]] inline bool try_normalize(const Quaternion& q, Quaternion& out, double min_norm = 1e-9) noexcept {
    if (!is_finite(q)) {
        return false;
    }
    const double n = quaternion_norm(q);
    if (!std::isfinite(n) || n <= min_norm) {
        return false;
    }
    out = {q.w / n, q.x / n, q.y / n, q.z / n};
    return true;
}

// Rotates v by unit q: q (0, v) q*. For q_WB this maps body -> world.
[[nodiscard]] constexpr Vector3 rotate(const Quaternion& q, const Vector3& v) noexcept {
    const Vector3 u{q.x, q.y, q.z};
    const Vector3 t = scale(cross(u, v), 2.0);
    return add(add(v, scale(t, q.w)), cross(u, t));
}

// Rotates v by q*: for q_WB this maps world -> body.
[[nodiscard]] constexpr Vector3 rotate_inverse(const Quaternion& q, const Vector3& v) noexcept {
    return rotate(conjugate(q), v);
}

// Rotation matrix R(q) with R * v == rotate(q, v).
[[nodiscard]] constexpr Matrix3 to_rotation_matrix(const Quaternion& q) noexcept {
    const double w = q.w;
    const double x = q.x;
    const double y = q.y;
    const double z = q.z;
    Matrix3 r;
    r.m[0][0] = 1.0 - 2.0 * (y * y + z * z);
    r.m[0][1] = 2.0 * (x * y - w * z);
    r.m[0][2] = 2.0 * (x * z + w * y);
    r.m[1][0] = 2.0 * (x * y + w * z);
    r.m[1][1] = 1.0 - 2.0 * (x * x + z * z);
    r.m[1][2] = 2.0 * (y * z - w * x);
    r.m[2][0] = 2.0 * (x * z - w * y);
    r.m[2][1] = 2.0 * (y * z + w * x);
    r.m[2][2] = 1.0 - 2.0 * (x * x + y * y);
    return r;
}

// Unit quaternion from a proper rotation matrix (Shepperd's method). The sign is
// chosen with w >= 0. Returns false for a non-finite matrix or a non-normalizable
// result; it does not orthonormalize a badly non-orthogonal input.
[[nodiscard]] inline bool try_quaternion_from_rotation_matrix(const Matrix3& r, Quaternion& out) noexcept {
    if (!is_finite(r)) {
        return false;
    }
    const double trace = r.m[0][0] + r.m[1][1] + r.m[2][2];
    Quaternion q;
    if (trace >= r.m[0][0] && trace >= r.m[1][1] && trace >= r.m[2][2]) {
        const double s = 2.0 * std::sqrt(1.0 + trace);
        q = {0.25 * s, (r.m[2][1] - r.m[1][2]) / s, (r.m[0][2] - r.m[2][0]) / s, (r.m[1][0] - r.m[0][1]) / s};
    } else if (r.m[0][0] >= r.m[1][1] && r.m[0][0] >= r.m[2][2]) {
        const double s = 2.0 * std::sqrt(1.0 + r.m[0][0] - r.m[1][1] - r.m[2][2]);
        q = {(r.m[2][1] - r.m[1][2]) / s, 0.25 * s, (r.m[0][1] + r.m[1][0]) / s, (r.m[0][2] + r.m[2][0]) / s};
    } else if (r.m[1][1] >= r.m[2][2]) {
        const double s = 2.0 * std::sqrt(1.0 + r.m[1][1] - r.m[0][0] - r.m[2][2]);
        q = {(r.m[0][2] - r.m[2][0]) / s, (r.m[0][1] + r.m[1][0]) / s, 0.25 * s, (r.m[1][2] + r.m[2][1]) / s};
    } else {
        const double s = 2.0 * std::sqrt(1.0 + r.m[2][2] - r.m[0][0] - r.m[1][1]);
        q = {(r.m[1][0] - r.m[0][1]) / s, (r.m[0][2] + r.m[2][0]) / s, (r.m[1][2] + r.m[2][1]) / s, 0.25 * s};
    }
    if (q.w < 0.0) {
        q = {-q.w, -q.x, -q.y, -q.z};
    }
    return try_normalize(q, out);
}

// Exponential map: rotation vector (axis * angle, rad) -> unit quaternion.
// Uses a series expansion near zero so tiny increments stay accurate.
[[nodiscard]] inline Quaternion quaternion_from_rotation_vector(const Vector3& rv) noexcept {
    const double angle = norm(rv);
    const double half = 0.5 * angle;
    double k = 0.0;  // sin(half) / angle
    if (angle < 1e-6) {
        k = 0.5 - angle * angle / 48.0;
    } else {
        k = std::sin(half) / angle;
    }
    return {std::cos(half), rv.x * k, rv.y * k, rv.z * k};
}

// Logarithm map of a unit quaternion: the shortest rotation vector (|angle| <= pi).
[[nodiscard]] inline Vector3 rotation_vector_from_quaternion(const Quaternion& q_in) noexcept {
    Quaternion q = q_in;
    if (q.w < 0.0) {
        q = {-q.w, -q.x, -q.y, -q.z};
    }
    const Vector3 v{q.x, q.y, q.z};
    const double s = norm(v);
    if (s < 1e-12) {
        return scale(v, 2.0);  // first-order, exact in the limit
    }
    const double angle = 2.0 * std::atan2(s, q.w);
    return scale(v, angle / s);
}

// Smallest rotation angle (rad, in [0, pi]) between two unit attitudes; q and -q
// are the same attitude.
[[nodiscard]] inline double rotation_angle_between(const Quaternion& a, const Quaternion& b) noexcept {
    const Quaternion d = multiply(conjugate(a), b);
    const double s = std::sqrt(d.x * d.x + d.y * d.y + d.z * d.z);
    return 2.0 * std::atan2(s, std::fabs(d.w));
}

// Spherical linear interpolation between unit quaternions along the shortest
// path, t in [0, 1]. The result is normalized only when the inputs are valid
// unit quaternions (callers check that first).
[[nodiscard]] inline Quaternion slerp(const Quaternion& a, const Quaternion& b_in, double t) noexcept {
    Quaternion b = b_in;
    double c = quaternion_dot(a, b);
    if (c < 0.0) {
        b = {-b.w, -b.x, -b.y, -b.z};
        c = -c;
    }
    double wa = 1.0 - t;
    double wb = t;
    if (c < 0.9995) {
        const double theta = std::acos(c > 1.0 ? 1.0 : c);
        const double s = std::sin(theta);
        wa = std::sin((1.0 - t) * theta) / s;
        wb = std::sin(t * theta) / s;
    }
    Quaternion r{wa * a.w + wb * b.w, wa * a.x + wb * b.x, wa * a.y + wb * b.y, wa * a.z + wb * b.z};
    Quaternion n;
    if (try_normalize(r, n)) {
        r = n;
    }
    return r;
}

// Display helpers: q_WB = Rz(yaw) Ry(pitch) Rx(roll), radians. Same formulas as
// simulator.dynamics.three_axis.quaternion_from_euler / euler_from_quaternion.
[[nodiscard]] inline Quaternion quaternion_from_euler(double roll, double pitch, double yaw) noexcept {
    const double cr = std::cos(roll / 2.0);
    const double sr = std::sin(roll / 2.0);
    const double cp = std::cos(pitch / 2.0);
    const double sp = std::sin(pitch / 2.0);
    const double cy = std::cos(yaw / 2.0);
    const double sy = std::sin(yaw / 2.0);
    return {cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy};
}

struct EulerAngles {
    double roll_rad = 0.0;
    double pitch_rad = 0.0;
    double yaw_rad = 0.0;
};

[[nodiscard]] inline EulerAngles euler_from_quaternion(const Quaternion& q) noexcept {
    double sp = 2.0 * (q.w * q.y - q.z * q.x);
    sp = sp > 1.0 ? 1.0 : (sp < -1.0 ? -1.0 : sp);
    return {std::atan2(2.0 * (q.w * q.x + q.y * q.z), 1.0 - 2.0 * (q.x * q.x + q.y * q.y)), std::asin(sp),
            std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))};
}

// Wraps an angle to [-pi, pi).
[[nodiscard]] inline double wrap_angle(double a) noexcept {
    if (!std::isfinite(a)) {
        return a;
    }
    double r = std::fmod(a + kPi, 2.0 * kPi);
    if (r < 0.0) {
        r += 2.0 * kPi;
    }
    r -= kPi;
    return r >= kPi ? r - 2.0 * kPi : r;
}

}  // namespace adcs
