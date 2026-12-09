#pragma once

// Pure adapter from a persisted PID preset to the existing attitude-control
// application configuration. It never changes provenance, mounting, timing,
// references, or runtime/actuator state. Physical limits remain owned by the
// caller and are only narrowed by the preset's generic limits.

#include "adcs/control_application.hpp"
#include "adcs/pid_control_mapping.hpp"

#include <algorithm>

namespace adcs {

[[nodiscard]] inline bool pid_preset_to_control_application_config(
    const PidConfiguration& preset, const ControlApplicationConfig& base,
    ControlApplicationConfig& out) noexcept {
    // Refuse a bad base before copying or narrowing anything. In particular,
    // this adapter must not turn an invalid caller-supplied hard limit into a
    // seemingly valid configuration by taking a minimum with the preset.
    if (!control_application_config_ok(base)) return false;

    ControlApplicationConfig candidate = base;
    if (!pid_preset_to_body_control_gains(
            preset, base.body_gains.attitude_max_age_us, candidate.body_gains))
        return false;

    for (std::size_t i = 0; i < kWheelCount; ++i) {
        candidate.actuator.max_torque_nm[i] =
            std::min(base.actuator.max_torque_nm[i], preset.max_torque_nm);
        candidate.actuator.max_relative_speed_rad_s[i] =
            std::min(base.actuator.max_relative_speed_rad_s[i], preset.max_wheel_rad_s);
    }

    if (!control_application_config_ok(candidate)) return false;
    out = candidate;
    return true;
}

}  // namespace adcs
