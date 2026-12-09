#include "adcs/sensing_consumer.hpp"

namespace adcs {
namespace {
DataCheck source_check(DataCheck result, const SampleMeta& meta, DataSource expected) noexcept {
    if (result == DataCheck::Unavailable || result == DataCheck::InvalidData) {
        return result;
    }
    return is_declared(expected) && meta.source == expected ? result : DataCheck::InvalidData;
}
}  // namespace

SensingView make_sensing_view(const SensingInputs& in, const SensingPolicy& policy,
                             std::uint64_t now_us, std::uint64_t uptime_ms) noexcept {
    const auto context = [&](std::uint64_t age) {
        return TimeContext{now_us, policy.clock_domain, policy.epoch, age};
    };
    SensingView out;
    out.snapshot = make_telemetry_snapshot(uptime_ms, OperatingMode::Standby, in.attitude, in.wheels);
    out.battery = in.battery;
    out.pointing = in.pointing;
    out.attitude_check = source_check(check_attitude_3d(in.attitude, context(policy.attitude_max_age_us)),
                                      in.attitude.meta, policy.expected_source);
    out.wheels_check = source_check(check_wheel_speeds(in.wheels, context(policy.wheels_max_age_us)),
                                    in.wheels.meta, policy.expected_source);
    out.battery_check = source_check(check_battery(in.battery, context(policy.battery_max_age_us)),
                                     in.battery.meta, policy.expected_source);
    const auto& p = in.pointing;
    const bool pointing_ok = p.status == VisualPointingStatus::Ok &&
        (p.state == VisualTrackState::Tracking || p.state == VisualTrackState::Holding) &&
        is_unit_quaternion(p.body_to_world) && is_finite(p.target_world) &&
        std::fabs(norm(p.target_world) - 1.0) <= 1e-9 && is_finite(p.target_body) &&
        std::fabs(norm(p.target_body) - 1.0) <= 1e-9 && is_finite(p.reference_body) &&
        std::fabs(norm(p.reference_body) - 1.0) <= 1e-9 &&
        is_finite(p.error_rotation_body) && std::isfinite(p.azimuth_error_rad) &&
        std::isfinite(p.elevation_error_rad) && std::isfinite(p.angle_to_reference_rad);
    out.pointing_check = source_check(classify_sample(p.meta, pointing_ok,
                                      context(policy.pointing_max_age_us)), p.meta, policy.expected_source);
    return out;
}
}  // namespace adcs
