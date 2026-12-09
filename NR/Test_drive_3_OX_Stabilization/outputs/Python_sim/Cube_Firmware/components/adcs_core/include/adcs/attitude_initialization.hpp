#pragma once

// Static attitude determination helpers (S3): TRIAD and gravity tilt.
// Pure functions; they refuse degenerate geometry instead of guessing.

#include <cmath>
#include <cstddef>

#include "adcs/data_types.hpp"
#include "adcs/rotation_math.hpp"

namespace adcs {

// TRIAD (Black 1964): attitude q_WB from two non-parallel vector pairs.
// b1/b2 are measured in BODY axes, r1/r2 are the same directions in WORLD axes.
// The primary pair (b1, r1) is matched exactly; the secondary only fixes the
// rotation about it. Returns false when either pair is closer to parallel than
// `min_sin_angle` or a vector is zero / non-finite.
[[nodiscard]] inline bool triad(const Vector3& b1, const Vector3& b2, const Vector3& r1, const Vector3& r2,
                                Quaternion& q_wb, double min_sin_angle = 0.1) noexcept {
    Vector3 tb1;
    Vector3 tr1;
    if (!try_normalize(b1, tb1) || !try_normalize(r1, tr1)) {
        return false;
    }
    Vector3 nb2;
    Vector3 nr2;
    if (!try_normalize(b2, nb2) || !try_normalize(r2, nr2)) {
        return false;
    }
    const Vector3 cb = cross(tb1, nb2);
    const Vector3 cr = cross(tr1, nr2);
    if (norm(cb) < min_sin_angle || norm(cr) < min_sin_angle) {
        return false;
    }
    Vector3 tb2;
    Vector3 tr2;
    if (!try_normalize(cb, tb2) || !try_normalize(cr, tr2)) {
        return false;
    }
    const Vector3 tb3 = cross(tb1, tb2);
    const Vector3 tr3 = cross(tr1, tr2);
    // R = [tr1 tr2 tr3] [tb1 tb2 tb3]^T maps body -> world.
    const Vector3 rb[3] = {tb1, tb2, tb3};
    const Vector3 rr[3] = {tr1, tr2, tr3};
    Matrix3 r;
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            double s = 0.0;
            for (int k = 0; k < 3; ++k) {
                s += component(rr[k], i) * component(rb[k], j);
            }
            r.m[static_cast<std::size_t>(i)][static_cast<std::size_t>(j)] = s;
        }
    }
    return try_quaternion_from_rotation_matrix(r, q_wb);
}

// Attitude whose body-frame "up" equals the measured specific force direction
// (at rest the accelerometer measures +g along world up), with the Euler yaw
// of Rz(yaw) Ry(pitch) Rx(roll) set to `yaw_rad`. Refuses a zero / non-finite
// vector. At pitch +-90 deg roll and yaw are not separable; the formulas then
// choose roll = atan2(u_y, u_z) deterministically.
[[nodiscard]] inline bool attitude_from_gravity(const Vector3& specific_force_body, double yaw_rad,
                                                Quaternion& q_wb) noexcept {
    Vector3 u;
    if (!try_normalize(specific_force_body, u) || !std::isfinite(yaw_rad)) {
        return false;
    }
    // R^T e_z = (-sin(pitch), sin(roll) cos(pitch), cos(roll) cos(pitch))
    const double pitch = std::atan2(-u.x, std::sqrt(u.y * u.y + u.z * u.z));
    const double roll = std::atan2(u.y, u.z);
    q_wb = quaternion_from_euler(roll, pitch, yaw_rad);
    return true;
}

}  // namespace adcs
