#pragma once

// Explicit adapter from the persisted torque-domain PD profile to the
// existing attitude PD controller. For tau = Kp*theta - Kd*omega, the existing
// controller computes tau = rate_gain*(angle_gain*theta - omega). Therefore
// rate_gain = Kd and angle_gain = Kp/Kd; no rigid-body inertia is involved in
// this algebraic gain mapping.

#include "adcs/body_control.hpp"
#include "adcs/pid_configuration.hpp"

namespace adcs {

[[nodiscard]] inline bool pid_preset_to_body_control_gains(
    const PidConfiguration& preset, std::uint64_t attitude_max_age_us,
    BodyControlGains& out) noexcept {
    if (!pid_configuration_ok(preset) || preset.ki_nm_per_rad_s != 0.0 ||
        attitude_max_age_us == 0) return false;

    BodyControlGains candidate{};
    candidate.attitude_max_age_us = attitude_max_age_us;
    for (int axis = 0; axis < 3; ++axis) {
        // tau = Kd * ((Kp/Kd)*theta - omega)
        const double angle_gain = preset.kp_nm_rad / preset.kd_nm_s_rad;
        const double rate_gain = preset.kd_nm_s_rad;
        const double max_rate = preset.max_reference_rate_deg_s * kPi / 180.0;
        if (!std::isfinite(angle_gain) || !std::isfinite(rate_gain) ||
            !std::isfinite(max_rate) || angle_gain <= 0.0 || rate_gain <= 0.0)
            return false;
        set_component(candidate.angle_gain_s_inv, axis, angle_gain);
        set_component(candidate.rate_gain_nm_s, axis, rate_gain);
        set_component(candidate.max_rate_rad_s, axis, max_rate);
    }
    if (!body_control_gains_ok(candidate)) return false;
    out = candidate;
    return true;
}

}  // namespace adcs
