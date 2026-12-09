#include "adcs_runtime/features/motor_check/moteus_motor_check_output.hpp"
#include "motor_transport/moteus.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>

// Converts a reviewed motor-check request into bounded moteus commands and feedback checks.
namespace adcs_runtime {
namespace {
const char* bus_result_detail(motor_transport::BusResult result) noexcept {
    switch (result) {
        case motor_transport::BusResult::Ok: return "CAN_OK";
        case motor_transport::BusResult::Busy: return "CAN_SEND_BUSY";
        case motor_transport::BusResult::NotReady: return "CAN_BUS_NOT_READY";
        case motor_transport::BusResult::Invalid: return "CAN_FRAME_INVALID";
        case motor_transport::BusResult::IoError: return "CAN_IO_ERROR";
        case motor_transport::BusResult::Overflow: return "CAN_RX_OR_TX_OVERFLOW";
        case motor_transport::BusResult::Empty: return "CAN_EMPTY_UNEXPECTED";
    }
    return "CAN_RESULT_UNKNOWN";
}
}  // namespace

bool moteus_input_voltage_in_range(const MoteusMotorCheckProfile& profile,
                                   double voltage_v) noexcept {
    return std::isfinite(voltage_v) &&
        std::isfinite(profile.minimum_input_voltage_v) &&
        std::isfinite(profile.maximum_input_voltage_v) &&
        profile.minimum_input_voltage_v > 0.0 &&
        profile.maximum_input_voltage_v > profile.minimum_input_voltage_v &&
        profile.maximum_input_voltage_v <= 44.0 &&
        voltage_v >= profile.minimum_input_voltage_v &&
        voltage_v <= profile.maximum_input_voltage_v;
}

bool moteus_output_speed_in_range(const MoteusMotorCheckProfile& profile,
                                  double speed_rad_s) noexcept {
    return std::isfinite(speed_rad_s) &&
        std::isfinite(profile.maximum_output_speed_rad_s) &&
        profile.maximum_output_speed_rad_s > 0.0 &&
        std::abs(speed_rad_s) <= profile.maximum_output_speed_rad_s;
}

bool moteus_wheel_speed_in_range(const MoteusMotorCheckProfile& profile,
                                 double wheel_speed_rad_s) noexcept {
    if (!std::isfinite(wheel_speed_rad_s) ||
        !std::isfinite(profile.maximum_wheel_rpm) ||
        profile.maximum_wheel_rpm <= 0.0 || profile.maximum_wheel_rpm > 3000.0)
        return false;
    constexpr double kRadPerSecondToRpm = 60.0 / (2.0 * 3.14159265358979323846);
    const double measured_rpm = std::abs(wheel_speed_rad_s) * kRadPerSecondToRpm;
    return measured_rpm <= profile.maximum_wheel_rpm + 1e-9;
}

bool moteus_feedback_is_after(std::uint64_t sample_us,
                              std::uint64_t command_us) noexcept {
    return sample_us > command_us;
}

MotorCheckIo::Feedback validate_moteus_motor_check_feedback(
    const MoteusMotorCheckProfile& profile, bool preflight, std::uint8_t wheel,
    std::uint8_t expected_mode, std::uint64_t after_us, std::uint64_t now_us,
    const adcs::WheelSpeedSample& speeds,
    const adcs::MotorDiagnosticSample& diag, const char** detail) noexcept {
    if (detail) *detail = "FEEDBACK_HEALTHY";
    const auto waiting = [&](const char* why) {
        if (detail) *detail = why;
        return MotorCheckIo::Feedback::Waiting;
    };
    const auto fault = [&](const char* why) {
        if (detail) *detail = why;
        return MotorCheckIo::Feedback::Fault;
    };
    if (wheel >= adcs::kWheelCount || profile.commandable_wheel_mask == 0 ||
        (profile.commandable_wheel_mask & ~0x07U) != 0 ||
        speeds.meta.source != adcs::DataSource::Hardware ||
        diag.meta.source != adcs::DataSource::Hardware ||
        speeds.meta.clock_domain != adcs::ClockDomain::Monotonic ||
        diag.meta.clock_domain != adcs::ClockDomain::Monotonic ||
        speeds.meta.epoch != diag.meta.epoch || profile.feedback_max_age_us == 0)
        return waiting("FEEDBACK_PROFILE_SOURCE_OR_EPOCH_INVALID");

    const auto valid_wheel_values = [&](std::size_t i) {
        if (!speeds.sample_valid[i] || speeds.sample_timestamp_us[i] == 0)
            return waiting("X_SPEED_SAMPLE_MISSING");
        if (now_us < speeds.sample_timestamp_us[i]) return waiting("X_SPEED_SAMPLE_FROM_FUTURE");
        if (now_us - speeds.sample_timestamp_us[i] > profile.feedback_max_age_us)
            return waiting("X_SPEED_SAMPLE_STALE");
        if (!diag.sample_valid[i] || diag.sample_timestamp_us[i] == 0)
            return waiting("X_DIAGNOSTICS_SAMPLE_MISSING");
        if (now_us < diag.sample_timestamp_us[i])
            return waiting("X_DIAGNOSTICS_SAMPLE_FROM_FUTURE");
        if (now_us - diag.sample_timestamp_us[i] > profile.feedback_max_age_us)
            return waiting("X_DIAGNOSTICS_SAMPLE_STALE");
        if (!std::isfinite(speeds.relative_rad_s[i])) return waiting("X_SPEED_NONFINITE");
        if ((diag.valid_fields[i] & adcs::kMotorDiagQCurrentValid) == 0)
            return waiting("X_Q_CURRENT_FIELD_MISSING");
        if ((diag.valid_fields[i] & adcs::kMotorDiagVoltageValid) == 0)
            return waiting("X_BUS_VOLTAGE_FIELD_MISSING");
        if (!std::isfinite(diag.measured_q_current_a[i])) return waiting("X_Q_CURRENT_NONFINITE");
        if (!std::isfinite(diag.input_voltage_v[i])) return waiting("X_BUS_VOLTAGE_NONFINITE");
        if (!moteus_input_voltage_in_range(profile, diag.input_voltage_v[i]) || diag.fault[i] != 0)
            return fault(diag.fault[i] != 0 ? "X_CONTROLLER_FAULT_NONZERO" :
                                              "X_BUS_VOLTAGE_OUT_OF_PROFILE");
        return MotorCheckIo::Feedback::Healthy;
    };

    if (preflight) {
        for (std::size_t i = 0; i < adcs::kWheelCount; ++i) {
            if ((profile.commandable_wheel_mask & (1U << i)) == 0) continue;
            const auto valid = valid_wheel_values(i);
            if (valid != MotorCheckIo::Feedback::Healthy) return valid;
            if (diag.mode[i] != 0) return fault("X_CONTROLLER_MODE_NOT_IDLE");
            if (std::abs(speeds.relative_rad_s[i]) > profile.stop_speed_tolerance_rad_s)
                return fault("X_SPEED_NOT_SETTLED_FOR_PREFLIGHT");
            if (std::abs(diag.measured_q_current_a[i]) > profile.preflight_idle_current_limit_a)
                return fault("X_Q_CURRENT_NOT_IDLE_FOR_PREFLIGHT");
        }
        return MotorCheckIo::Feedback::Healthy;
    }

    if ((profile.commandable_wheel_mask & (1U << wheel)) == 0 ||
        (expected_mode != 0 && expected_mode != 9 && expected_mode != 10))
        return fault("REQUESTED_WHEEL_OR_EXPECTED_MODE_NOT_ALLOWED");
    if (!moteus_feedback_is_after(speeds.sample_timestamp_us[wheel], after_us) ||
        !moteus_feedback_is_after(diag.sample_timestamp_us[wheel], after_us))
        return waiting("X_FEEDBACK_NOT_NEWER_THAN_COMMAND");

    for (std::size_t i = 0; i < adcs::kWheelCount; ++i) {
        if ((profile.commandable_wheel_mask & (1U << i)) == 0) continue;
        const auto valid = valid_wheel_values(i);
        if (valid != MotorCheckIo::Feedback::Healthy) return valid;
        if (i == wheel) {
            if (expected_mode == 10 &&
                !moteus_wheel_speed_in_range(profile, speeds.relative_rad_s[i]))
                return fault("X_WHEEL_SPEED_LIMIT_EXCEEDED");
            if (expected_mode == 0 &&
                (std::abs(speeds.relative_rad_s[i]) > profile.stop_speed_tolerance_rad_s ||
                 std::abs(diag.measured_q_current_a[i]) >
                     profile.preflight_idle_current_limit_a))
                return waiting("X_STOP_FEEDBACK_NOT_SETTLED");
            if (expected_mode == 9 &&
                (std::abs(diag.measured_q_current_a[i]) > profile.safe_max_current_a[i] ||
                 !moteus_output_speed_in_range(profile, speeds.relative_rad_s[i])))
                return fault("X_CURRENT_OR_OUTPUT_SPEED_LIMIT_EXCEEDED");
            // A moteus mode transition can lag the first position/velocity
            // command. Keep validating fresh fields and speed above, then let
            // the runtime's bounded startup grace handle mode 0 -> 10.
            if (diag.mode[i] != expected_mode)
                return waiting("X_CONTROLLER_MODE_MISMATCH");
        } else if (diag.mode[i] != 0 ||
                   std::abs(speeds.relative_rad_s[i]) > profile.stop_speed_tolerance_rad_s ||
                   std::abs(diag.measured_q_current_a[i]) >
                       profile.preflight_idle_current_limit_a) {
            return waiting("OTHER_COMMANDABLE_WHEEL_NOT_IDLE");
        }
    }
    return MotorCheckIo::Feedback::Healthy;
}

MoteusMotorCheckOutput::MoteusMotorCheckOutput(const MoteusMotorCheckProfile& profile,
                                               MotorCheckCanOutput can) noexcept
    : profile_(profile), can_(can) {
    configured_ = profile_.profile_verified && profile_.mapping_verified &&
        profile_.output_limit_verified && profile_.stop_behavior_verified &&
        profile_.commandable_wheel_mask != 0 &&
        (profile_.commandable_wheel_mask & ~0x07U) == 0 &&
        can_.send && can_.feedback && can_.now_us && profile_.feedback_max_age_us > 0 &&
        profile_.feedback_max_age_us >= static_cast<std::uint64_t>(adcs::kMotorFeedbackTimeoutMinMs) * 1000ULL &&
        profile_.feedback_max_age_us <= static_cast<std::uint64_t>(adcs::kMotorFeedbackTimeoutMaxMs) * 1000ULL &&
        profile_.stop_confirmation_timeout_us > 0 &&
        profile_.stop_confirmation_dwell_us > 0 && can_.feedback_timestamp_us &&
        std::isfinite(profile_.preflight_idle_current_limit_a) &&
        profile_.preflight_idle_current_limit_a > 0.0 &&
        std::isfinite(profile_.stop_speed_tolerance_rad_s) &&
        profile_.stop_speed_tolerance_rad_s > 0.0 &&
        std::isfinite(profile_.minimum_input_voltage_v) &&
        profile_.minimum_input_voltage_v > 0.0 &&
        std::isfinite(profile_.maximum_input_voltage_v) &&
        profile_.maximum_input_voltage_v > profile_.minimum_input_voltage_v &&
        profile_.maximum_input_voltage_v <= 44.0 &&
        std::isfinite(profile_.maximum_output_speed_rad_s) &&
        profile_.maximum_output_speed_rad_s > 0.0 && profile_.host < 128;
    for (std::size_t i = 0; i < profile_.nodes.size(); ++i) {
        configured_ = configured_ && profile_.nodes[i] > 0 && profile_.nodes[i] < 128 &&
            profile_.nodes[i] != profile_.host && profile_.buses[i] < 3;
        for (std::size_t j = 0; j < i; ++j)
            configured_ = configured_ &&
                (profile_.nodes[i] != profile_.nodes[j] || profile_.buses[i] != profile_.buses[j]);
    }
    velocity_configured_ = configured_ && profile_.velocity_profile_verified &&
        std::isfinite(profile_.maximum_wheel_rpm) && profile_.maximum_wheel_rpm > 0.0 &&
        profile_.maximum_wheel_rpm <= 3000.0;
    for (std::size_t i = 0; i < profile_.nodes.size(); ++i) {
        const auto scale = profile_.wheel_radians_per_output_turn[i];
        const auto acceleration = profile_.velocity_acceleration_limit_turns_s2[i];
        const auto torque = profile_.velocity_torque_limit_nm[i];
        const bool torque_policy_valid = std::isnan(torque) ||
            (std::isfinite(torque) && torque > 0.0);
        velocity_configured_ = velocity_configured_ && std::isfinite(scale) && scale != 0.0 &&
            std::isfinite(acceleration) && acceleration > 0.0 &&
            torque_policy_valid;
    }
}

bool MoteusMotorCheckOutput::set_feedback_max_age_us(std::uint64_t age_us) noexcept {
    if (age_us < static_cast<std::uint64_t>(adcs::kMotorFeedbackTimeoutMinMs) * 1000ULL ||
        age_us > static_cast<std::uint64_t>(adcs::kMotorFeedbackTimeoutMaxMs) * 1000ULL)
        return false;
    profile_.feedback_max_age_us = age_us;
    return true;
}

MotorCheckConfig MoteusMotorCheckOutput::sequencer_config() const noexcept {
    return {velocity_configured_, velocity_configured_, velocity_configured_, velocity_configured_,
            configured_ ? profile_.safe_max_percent : static_cast<std::uint8_t>(0)};
}

MotorCheckIo MoteusMotorCheckOutput::io() noexcept {
    return {this, set_power, stop, preflight, feedback, profile_.feedback_max_age_us,
            profile_.stop_confirmation_timeout_us};
}

bool MoteusMotorCheckOutput::set_power(void* context, std::uint8_t wheel,
                                       std::uint8_t percent, std::uint32_t duration_us) {
    return static_cast<MoteusMotorCheckOutput*>(context)->set_power(wheel, percent, duration_us);
}

bool MoteusMotorCheckOutput::stop(void* context, std::uint8_t wheel) {
    return static_cast<MoteusMotorCheckOutput*>(context)->stop(wheel);
}

MotorCheckIo::Feedback MoteusMotorCheckOutput::preflight(void* context,
                                                          std::uint64_t now_us) {
    auto& self = *static_cast<MoteusMotorCheckOutput*>(context);
    if (!self.configured_ || !self.can_.feedback) return MotorCheckIo::Feedback::Fault;
    return self.can_.feedback(self.can_.context, self.profile_, true, 0, 0,
                              now_us, now_us);
}

MotorCheckIo::Feedback MoteusMotorCheckOutput::feedback(void* context,
                                                         std::uint8_t wheel,
                                                         std::uint8_t expected_mode,
                                                         std::uint64_t after_us,
                                                         std::uint64_t now_us) {
    auto& self = *static_cast<MoteusMotorCheckOutput*>(context);
    if (!self.configured_ || wheel >= self.profile_.nodes.size() ||
        !self.can_.feedback) return MotorCheckIo::Feedback::Fault;
    return self.slot_feedback(wheel, expected_mode, after_us, now_us);
}

bool MoteusMotorCheckOutput::set_power(std::uint8_t wheel, std::uint8_t percent,
                                       std::uint32_t duration_us) {
    if (!velocity_configured_ || !wheel_allowed(wheel) || !percent ||
        percent > profile_.safe_max_percent || !duration_us || duration_us > 100'000 ||
        !can_.send) return false;
    // The legacy percentage input is a fraction of the reviewed absolute RPM
    // ceiling (for example 10% of 3000 RPM = 300 RPM). The controller's
    // velocity loop chooses the torque required, subject to the configured
    // per-wheel torque bound and watchdog.
    const double target_rpm = profile_.maximum_wheel_rpm *
        (static_cast<double>(percent) / 100.0);
    reset_stop_dwell(wheel);
    return send_velocity_target(wheel, target_rpm, duration_us);
}

bool MoteusMotorCheckOutput::stop(std::uint8_t wheel) {
    if (!configured_ && !velocity_configured_) { last_output_detail_ = "STOP_PROFILE_NOT_CONFIGURED"; return false; }
    if (wheel >= profile_.nodes.size()) { last_output_detail_ = "STOP_WHEEL_INDEX_INVALID"; return false; }
    if (!can_.send) { last_output_detail_ = "STOP_CAN_CALLBACK_MISSING"; return false; }
    motor_transport::Frame frame;
    if (!motor_transport::stop(profile_.nodes[wheel], profile_.host, frame)) {
        last_output_detail_ = "STOP_FRAME_BUILD_FAILED";
        return false;
    }
    // The shared MotorPoller is the sole CAN RX owner. The sequencer waits for
    // its fresh mode/fault/speed telemetry before completing this wheel slot.
    const auto result = can_.send(can_.context, profile_.buses[wheel], frame);
    if (result != motor_transport::BusResult::Ok) {
        const auto* detail = can_.send_detail ? can_.send_detail(can_.context) : nullptr;
        last_output_detail_ = detail ? detail : bus_result_detail(result);
        return false;
    }
    last_output_detail_ = "STOP_SENT";
    last_stop_command_us_[wheel] = can_.now_us(can_.context);
    reset_stop_dwell(wheel);
    return true;
}

bool MoteusMotorCheckOutput::send_fixed_current(std::uint8_t wheel, double current_a,
                                                std::uint32_t watchdog_us) noexcept {
    if (!configured_ || !wheel_allowed(wheel) || !can_.send ||
        !std::isfinite(current_a) || current_a <= 0.0 ||
        current_a > profile_.safe_max_current_a[wheel] || !watchdog_us ||
        watchdog_us > 100'000) return false;
    motor_transport::Frame frame;
    const double watchdog_s = static_cast<double>(watchdog_us) / 1'000'000.0;
    if (!motor_transport::current(profile_.nodes[wheel], profile_.host, current_a,
                                  0.0, watchdog_s, frame)) return false;
    if (can_.send(can_.context, profile_.buses[wheel], frame) != motor_transport::BusResult::Ok)
        return false;
    last_power_command_us_[wheel] = can_.now_us(can_.context);
    reset_stop_dwell(wheel);
    return true;
}

bool MoteusMotorCheckOutput::send_velocity_target(std::uint8_t wheel, double target_rpm,
                                                  std::uint32_t watchdog_us) noexcept {
    last_output_detail_ = "none";
    if (!velocity_configured_) {
        last_output_detail_ = "VELOCITY_PROFILE_NOT_CONFIGURED";
        return false;
    }
    if (!wheel_allowed(wheel)) {
        last_output_detail_ = "REQUESTED_WHEEL_NOT_ENABLED_BY_PROFILE";
        return false;
    }
    if (!can_.send) {
        last_output_detail_ = "CAN_SEND_CALLBACK_MISSING";
        return false;
    }
    if (!watchdog_us || watchdog_us > 100'000) {
        last_output_detail_ = "CONTROLLER_WATCHDOG_INVALID";
        return false;
    }
    if (!std::isfinite(target_rpm) || std::abs(target_rpm) > profile_.maximum_wheel_rpm) {
        last_output_detail_ = "TARGET_NONFINITE_OR_ABOVE_PROFILE_LIMIT";
        return false;
    }
    const double radians_per_turn = profile_.wheel_radians_per_output_turn[wheel];
    double output_turns_s = 0.0;
    if (!motor_transport::wheel_rpm_to_output_turns_s(target_rpm, radians_per_turn,
                                                       output_turns_s)) {
        last_output_detail_ = "RPM_TO_CONTROLLER_UNITS_CONVERSION_FAILED";
        return false;
    }
    // The global profile ceiling validates the requested target. For each
    // command, also bound the controller-generated trajectory to the magnitude
    // of that target instead of always giving it the full 3000 RPM headroom.
    // This is a trajectory limit, not a physical-speed guarantee: measured
    // overspeed still faults/stops and controller-side speed limits need review.
    // A zero target is a real velocity reference, not the operator STOP
    // action. Moteus still requires a positive trajectory speed bound, so use
    // a one-RPM minimum envelope while its velocity loop targets 0 RPM.
    const double maximum_turns_s = std::max(std::abs(output_turns_s), 1.0 / 60.0);
    if (!std::isfinite(maximum_turns_s) || maximum_turns_s <= 0.0) {
        last_output_detail_ = "DERIVED_VELOCITY_LIMIT_INVALID";
        return false;
    }
    motor_transport::Frame frame;
    if (!motor_transport::velocity(profile_.nodes[wheel], profile_.host, output_turns_s,
            maximum_turns_s, profile_.velocity_acceleration_limit_turns_s2[wheel],
            profile_.velocity_torque_limit_nm[wheel],
            static_cast<double>(watchdog_us) / 1'000'000.0, frame)) {
        last_output_detail_ = "VELOCITY_FRAME_BUILD_FAILED";
        return false;
    }
    const auto result = can_.send(can_.context, profile_.buses[wheel], frame);
    if (result != motor_transport::BusResult::Ok) {
        const auto* detail = can_.send_detail ? can_.send_detail(can_.context) : nullptr;
        last_output_detail_ = detail ? detail : bus_result_detail(result);
        return false;
    }
    last_output_detail_ = "VELOCITY_FRAME_SENT";
    last_power_command_us_[wheel] = can_.now_us(can_.context);
    reset_stop_dwell(wheel);
    return true;
}

bool MoteusMotorCheckOutput::send_stop(std::uint8_t wheel) noexcept {
    return stop(wheel);
}

bool MoteusMotorCheckOutput::send_stop_all() noexcept {
    last_output_detail_ = "STOP_SENT";
    bool ok = true;
    bool failure_recorded = false;
    for (std::uint8_t wheel = 0; wheel < profile_.nodes.size(); ++wheel) {
        if (!wheel_allowed(wheel) || stop(wheel)) continue;
        ok = false;
        if (!failure_recorded) {
            std::snprintf(output_detail_buffer_, sizeof(output_detail_buffer_),
                          "wheel=%u %.64s", static_cast<unsigned>(wheel + 1),
                          last_output_detail_ ? last_output_detail_ : "STOP_FAILED");
            last_output_detail_ = output_detail_buffer_;
            failure_recorded = true;
        }
    }
    if (ok) last_output_detail_ = "STOP_SENT";
    else if (failure_recorded) last_output_detail_ = output_detail_buffer_;
    return ok;
}

MotorCheckIo::Feedback MoteusMotorCheckOutput::idle_feedback(std::uint64_t now_us) noexcept {
    return (configured_ || velocity_configured_) && can_.feedback ?
        can_.feedback(can_.context, profile_, true, 0, 0, now_us, now_us) :
        MotorCheckIo::Feedback::Fault;
}

const char* MoteusMotorCheckOutput::feedback_detail(bool preflight, std::uint8_t wheel,
        std::uint8_t expected_mode, std::uint64_t after_us,
        std::uint64_t now_us) const noexcept {
    if (!can_.feedback_detail) return "X_FEEDBACK_DETAIL_UNAVAILABLE";
    const auto* detail = can_.feedback_detail(can_.context, profile_, preflight, wheel,
                                               expected_mode, after_us, now_us);
    return detail ? detail : "X_FEEDBACK_DETAIL_UNAVAILABLE";
}

void MoteusMotorCheckOutput::reset_stop_dwell(std::uint8_t wheel) noexcept {
    if (wheel >= stop_dwell_active_.size()) return;
    stop_dwell_active_[wheel] = false;
    stop_dwell_started_us_[wheel] = 0;
    stop_last_sample_us_[wheel] = 0;
}

MotorCheckIo::Feedback MoteusMotorCheckOutput::apply_stop_dwell(
        std::uint8_t wheel, MotorCheckIo::Feedback result,
        std::uint64_t now_us) noexcept {
    if (result != MotorCheckIo::Feedback::Healthy) {
        reset_stop_dwell(wheel);
        return result;
    }
    const auto sample_us = can_.feedback_timestamp_us ?
        can_.feedback_timestamp_us(can_.context, wheel) : 0;
    if (!sample_us || sample_us > now_us ||
        now_us - sample_us > profile_.feedback_max_age_us) {
        reset_stop_dwell(wheel);
        return MotorCheckIo::Feedback::Waiting;
    }
    // Re-reading one cached frame must not count as additional stop evidence.
    if (stop_dwell_active_[wheel] && sample_us == stop_last_sample_us_[wheel])
        return MotorCheckIo::Feedback::Waiting;
    if (!stop_dwell_active_[wheel] || sample_us < stop_last_sample_us_[wheel] ||
        sample_us - stop_last_sample_us_[wheel] > profile_.feedback_max_age_us) {
        stop_dwell_started_us_[wheel] = sample_us;
        stop_dwell_active_[wheel] = true;
    }
    stop_last_sample_us_[wheel] = sample_us;
    if (sample_us < stop_dwell_started_us_[wheel] ||
        sample_us - stop_dwell_started_us_[wheel] < profile_.stop_confirmation_dwell_us)
        return MotorCheckIo::Feedback::Waiting;
    return MotorCheckIo::Feedback::Healthy;
}

MotorCheckIo::Feedback MoteusMotorCheckOutput::slot_feedback(
        std::uint8_t wheel, std::uint8_t expected_mode, std::uint64_t after_us,
        std::uint64_t now_us) noexcept {
    if ((!configured_ && !velocity_configured_) || wheel >= profile_.nodes.size() || !can_.feedback)
        return MotorCheckIo::Feedback::Fault;
    const auto command_us = expected_mode == 0 ? last_stop_command_us_[wheel] :
                                                 last_power_command_us_[wheel];
    const auto result = can_.feedback(can_.context, profile_, false, wheel, expected_mode,
                                      std::max(after_us, command_us), now_us);
    if (expected_mode != 0) {
        reset_stop_dwell(wheel);
        return result;
    }
    return apply_stop_dwell(wheel, result, now_us);
}

MotorCheckIo::Feedback MoteusMotorCheckOutput::target_feedback(
        std::uint8_t wheel, std::uint8_t expected_mode,
        std::uint64_t target_started_us, std::uint64_t now_us) noexcept {
    if ((!configured_ && !velocity_configured_) || wheel >= profile_.nodes.size() ||
        !can_.feedback) return MotorCheckIo::Feedback::Fault;
    // The Cube refreshes the same target locally to satisfy moteus' watchdog.
    // Those internal frames must not move the evidence boundary for a host
    // heartbeat: the current hardware sample only needs to postdate the host
    // target's start and remain within the configured freshness window.
    return can_.feedback(can_.context, profile_, false, wheel, expected_mode,
                         target_started_us, now_us);
}

}  // namespace adcs_runtime
