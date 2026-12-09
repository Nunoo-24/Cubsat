#pragma once

// Explicit legacy Yaw projection of the full attitude (S1, Sensing-owned).
//
// TMTC ICD 0.3: the legacy ATTITUDE_DATA payload is the Euler yaw of
// Rz(yaw) Ry(pitch) Rx(roll) and its derivative
//     yaw_rate = (q*sin(roll) + r*cos(roll)) / cos(pitch),   body rates (p,q,r)
// It is NOT a relabelled body-Z rate. It is ill-conditioned where
// |cos(pitch)| <= 1e-4 and is then unavailable, while the full quaternion stays
// usable there. Pure math: no time or age judgement (apply check_attitude to the
// result) and no normalization of the input.

#include <cmath>

#include "adcs/data_types.hpp"
#include "adcs/sample_validation.hpp"

namespace adcs {

inline constexpr double kLegacyYawSingularCosPitch = 1e-4;

// Result validity:
//   input Unavailable                          -> Unavailable
//   input Invalid / non-unit q / non-finite    -> Invalid
//   Euler singularity                          -> Unavailable (the 3D state is still fine)
//   otherwise                                  -> Valid, yaw in [-pi, pi)
// Other metadata (time, domain, source, epoch) is copied unchanged. Numeric fields of
// a non-Valid result are zero storage and must not be read as a measurement.
[[nodiscard]] inline AttitudeEstimate project_legacy_yaw(const Attitude3DEstimate& in) noexcept {
    AttitudeEstimate out;
    out.meta = in.meta;

    if (in.meta.validity == SampleValidity::Unavailable) {
        return out;
    }
    if (in.meta.validity != SampleValidity::Valid || !is_unit_quaternion(in.body_to_world) ||
        !is_finite(in.body_rate_rad_s)) {
        out.meta.validity = SampleValidity::Invalid;
        return out;
    }

    const double w = in.body_to_world.w;
    const double x = in.body_to_world.x;
    const double y = in.body_to_world.y;
    const double z = in.body_to_world.z;

    double sin_pitch = 2.0 * (w * y - z * x);
    sin_pitch = sin_pitch > 1.0 ? 1.0 : (sin_pitch < -1.0 ? -1.0 : sin_pitch);
    const double cos_pitch = std::cos(std::asin(sin_pitch));
    if (std::fabs(cos_pitch) <= kLegacyYawSingularCosPitch) {
        out.meta.validity = SampleValidity::Unavailable;
        return out;
    }

    const double roll = std::atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y));
    double yaw = std::atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z));
    if (yaw >= kPi) {  // atan2 may return +pi; the shared range is [-pi, pi)
        yaw -= 2.0 * kPi;
    }
    out.yaw_rad = yaw;
    out.body_yaw_rate_rad_s =
        (std::sin(roll) * in.body_rate_rad_s.y + std::cos(roll) * in.body_rate_rad_s.z) / cos_pitch;
    return out;
}

}  // namespace adcs
