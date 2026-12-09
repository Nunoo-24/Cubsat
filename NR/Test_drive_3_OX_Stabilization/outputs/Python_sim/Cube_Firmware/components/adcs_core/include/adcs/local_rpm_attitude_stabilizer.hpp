#pragma once

// Cube-local attitude PID whose output is three wheel-speed references in
// RPM. The moteus velocity controller closes each motor's speed loop; this
// outer loop does not calculate or transmit torque.

#include "adcs/sample_validation.hpp"
#include "adcs/stabilization_command.hpp"
#include "adcs/target_attitude.hpp"
#include "adcs/actuator.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>

namespace adcs {

struct LocalRpmAttitudeStabilizerConfig {
    DataSource source = DataSource::Hardware;
    ClockDomain clock_domain = ClockDomain::Monotonic;
    std::uint32_t epoch = 0;
    std::uint64_t attitude_max_age_us = 100'000;
    std::uint64_t wheel_feedback_max_age_us = 500'000;
    std::uint64_t diagnostics_max_age_us = 500'000;
    std::uint64_t max_step_us = 100'000;
    double maximum_wheel_rpm = 0.0;
    double stable_error_rad = 0.0;
    double stable_rate_rad_s = 0.0;
    std::uint64_t stable_dwell_us = 0;
    bool output_profile_verified = false;
};

struct LocalRpmAttitudeStabilizerTick {
    StabilizationStatus status;
    Vector3 error_rotation_body_rad{};
    std::array<double, kWheelCount> requested_wheel_rpm{};
    std::uint8_t saturation_mask = 0;
    std::uint64_t elapsed_us = 0;
    bool command_enabled = false;
    bool stop_all = false;
};

[[nodiscard]] inline bool local_rpm_attitude_stabilizer_config_ok(
    const LocalRpmAttitudeStabilizerConfig& c) noexcept {
    const bool source_clock_match =
        (c.source == DataSource::Hardware && c.clock_domain == ClockDomain::Monotonic) ||
        (c.source == DataSource::Simulated && c.clock_domain == ClockDomain::Simulation);
    return source_clock_match &&
        c.attitude_max_age_us > 0 && c.wheel_feedback_max_age_us > 0 &&
        c.diagnostics_max_age_us > 0 && c.max_step_us > 0 &&
        std::isfinite(c.maximum_wheel_rpm) && c.maximum_wheel_rpm > 0.0 &&
        c.maximum_wheel_rpm <= 3000.0 && std::isfinite(c.stable_error_rad) &&
        c.stable_error_rad > 0.0 && c.stable_error_rad < kPi &&
        std::isfinite(c.stable_rate_rad_s) && c.stable_rate_rad_s > 0.0 &&
        c.stable_dwell_us > 0 && c.output_profile_verified;
}

[[nodiscard]] inline bool local_rpm_stabilizer_feedback_ok(
    const MotorFeedback& motors, std::uint64_t now_us,
    const LocalRpmAttitudeStabilizerConfig& config) noexcept {
    const TimeContext wheel_context{now_us, config.clock_domain, config.epoch,
                                    config.wheel_feedback_max_age_us};
    const TimeContext diagnostic_context{now_us, config.clock_domain, config.epoch,
                                         config.diagnostics_max_age_us};
    if (check_wheel_speeds(motors.speeds, wheel_context) != DataCheck::Usable ||
        motors.speeds.meta.source != config.source || !motors.faults_known ||
        motors.fault_mask != 0 ||
        check_motor_diagnostics(motors.diagnostics, diagnostic_context) != DataCheck::Usable ||
        motors.diagnostics.meta.source != config.source) return false;
    for (std::size_t i = 0; i < kWheelCount; ++i) {
        const auto speed_time = motors.speeds.sample_valid[i] ?
            motors.speeds.sample_timestamp_us[i] : motors.speeds.meta.timestamp_us;
        const auto diagnostic_time = motors.diagnostics.sample_timestamp_us[i];
        if (!motors.speeds.sample_valid[i] || speed_time > now_us ||
            now_us - speed_time > config.wheel_feedback_max_age_us ||
            !motors.diagnostics.sample_valid[i] || diagnostic_time > now_us ||
            now_us - diagnostic_time > config.diagnostics_max_age_us ||
            motors.diagnostics.fault[i] != 0) return false;
    }
    return true;
}

// Wheel speed is recorded for characterization but is not part of the outer
// attitude PID: the calibrated IMU supplies attitude/rate and the output is a
// wheel RPM reference. Any controller fault that is actually reported still
// aborts the run; absence of telemetry is represented separately in the log.
[[nodiscard]] inline bool local_rpm_stabilizer_controller_fault_present(
    const MotorFeedback& motors) noexcept {
    if (motors.faults_known && motors.fault_mask != 0) return true;
    for (std::size_t i = 0; i < kWheelCount; ++i) {
        if (motors.diagnostics.sample_valid[i] && motors.diagnostics.fault[i] != 0)
            return true;
    }
    return false;
}

class LocalRpmAttitudeStabilizer {
public:
    explicit LocalRpmAttitudeStabilizer(
        const LocalRpmAttitudeStabilizerConfig& config) noexcept
        : config_(config), configured_(local_rpm_attitude_stabilizer_config_ok(config)) {}

    [[nodiscard]] StabilizationRequestError start(
        const StabilizationRequest& request, bool calibration_applied,
        const PidConfiguration& active_preset, const Attitude3DEstimate& attitude,
        const MotorFeedback& motors, std::uint64_t now_us) noexcept {
        if (state_ == StabilizationExecutionState::Running ||
            state_ == StabilizationExecutionState::Stabilized ||
            state_ == StabilizationExecutionState::Fault)
            return StabilizationRequestError::InvalidIntent;
        if (request.intent != StabilizationIntent::Start || !stabilization_request_ok(request))
            return reject(request, StabilizationRequestError::InvalidIntent,
                          "Invalid stabilization START request");
        if (!configured_)
            return reject(request, StabilizationRequestError::ActuatorProfileUnverified,
                          "Verified RPM output profile required");
        if (!calibration_applied)
            return reject(request, StabilizationRequestError::CalibrationRequired,
                          "Cube attitude calibration is not applied");
        if (!pid_configuration_ok(active_preset) ||
            std::strncmp(request.pid_preset, active_preset.name,
                         kPidConfigurationNameCapacity) != 0)
            return reject(request, StabilizationRequestError::PresetNotActive,
                          "Requested RPM PID preset is not active");
        const TimeContext attitude_context{now_us, config_.clock_domain,
            config_.epoch, config_.attitude_max_age_us};
        if (check_attitude_3d(attitude, attitude_context) != DataCheck::Usable ||
            attitude.meta.source != config_.source)
            return reject(request, StabilizationRequestError::AttitudeUnavailable,
                          "Fresh calibrated hardware attitude unavailable");
        if (local_rpm_stabilizer_controller_fault_present(motors))
            return reject(request, StabilizationRequestError::ControllerFaultReported,
                          "A wheel controller reports a fault");
        if (!target_attitude_for_face(attitude.body_to_world,
                stabilization_signed_axis(request.face),
                stabilization_signed_axis(request.origin_axis), target_))
            return reject(request, StabilizationRequestError::AttitudeUnavailable,
                          "Current attitude cannot define the target");

        request_ = request;
        preset_ = active_preset;
        integral_error_rad_s_ = {};
        state_ = StabilizationExecutionState::Running;
        accepted_ = true;
        run_started_us_ = now_us;
        last_time_us_ = now_us;
        stable_since_us_ = 0;
        status_detail_ = "Cube-local RPM attitude PID running";
        return StabilizationRequestError::None;
    }

    [[nodiscard]] LocalRpmAttitudeStabilizerTick step(
        const Attitude3DEstimate& attitude, const MotorFeedback& motors,
        std::uint64_t now_us, std::uint64_t dt_us) noexcept {
        if (state_ != StabilizationExecutionState::Running &&
            state_ != StabilizationExecutionState::Stabilized) return snapshot(false);
        if (!dt_us || dt_us > config_.max_step_us || now_us <= last_time_us_ ||
            now_us - last_time_us_ > config_.max_step_us) {
            fail("RPM PID control timing invalid; stop requested");
            return snapshot(true);
        }
        last_time_us_ = now_us;
        const TimeContext attitude_context{now_us, config_.clock_domain,
            config_.epoch, config_.attitude_max_age_us};
        if (check_attitude_3d(attitude, attitude_context) != DataCheck::Usable ||
            attitude.meta.source != config_.source) {
            fail("Attitude invalid or stale; stop requested");
            return snapshot(true);
        }
        if (local_rpm_stabilizer_controller_fault_present(motors)) {
            fail("A wheel controller reports a fault; stop requested");
            return snapshot(true);
        }
        Vector3 error{};
        if (!attitude_error(target_, attitude.body_to_world, error)) {
            fail("Attitude error calculation failed; stop requested");
            return snapshot(true);
        }

        const double dt = static_cast<double>(dt_us) / 1'000'000.0;
        const double limit = config_.maximum_wheel_rpm;
        const Vector3 error_components = error;
        LocalRpmAttitudeStabilizerTick out;
        out.status = current_status();
        out.error_rotation_body_rad = error_components;
        out.elapsed_us = now_us >= run_started_us_ ? now_us - run_started_us_ : 0;
        for (std::size_t i = 0; i < kWheelCount; ++i) {
            const double e = component(error, static_cast<int>(i));
            const double rate = component(attitude.body_rate_rad_s, static_cast<int>(i));
            const double old_integral = component(integral_error_rad_s_, static_cast<int>(i));
            const double candidate_integral = old_integral + e * dt;
            const double p_d = preset_.kp_rpm_per_rad * e -
                               preset_.kd_rpm_s_per_rad * rate;
            double requested = -(p_d + preset_.ki_rpm_per_rad_s * candidate_integral);
            const bool saturated = std::abs(requested) > limit;
            // Conditional integration: do not accumulate error that pushes a
            // saturated wheel farther into the same output limit.
            if (saturated && requested * (-e) > 0.0) {
                requested = -(p_d + preset_.ki_rpm_per_rad_s * old_integral);
            } else {
                set_component(integral_error_rad_s_, static_cast<int>(i), candidate_integral);
            }
            if (!std::isfinite(requested)) {
                fail("RPM PID produced a non-finite target; stop requested");
                return snapshot(true);
            }
            const double clamped = std::clamp(requested, -limit, limit);
            if (clamped != requested) out.saturation_mask |= static_cast<std::uint8_t>(1U << i);
            // Reaction-wheel momentum is opposite the motor's body reaction:
            // positive desired body correction requires negative wheel RPM.
            out.requested_wheel_rpm[i] = clamped;
        }
        out.command_enabled = true;
        const double error_norm = norm(error);
        if (!std::isfinite(error_norm)) {
            fail("Attitude error norm is non-finite; stop requested");
            return snapshot(true);
        }
        if (error_norm <= config_.stable_error_rad &&
            norm(attitude.body_rate_rad_s) <= config_.stable_rate_rad_s) {
            if (!stable_since_us_) stable_since_us_ = now_us;
            if (now_us - stable_since_us_ >= config_.stable_dwell_us) {
                state_ = StabilizationExecutionState::Stabilized;
                status_detail_ = "+X/+OX target held within attitude and rate limits";
            }
        } else {
            stable_since_us_ = 0;
            state_ = StabilizationExecutionState::Running;
            status_detail_ = "Cube-local RPM attitude PID running";
        }
        out.status = current_status();
        return out;
    }

    [[nodiscard]] LocalRpmAttitudeStabilizerTick stop(
        const StabilizationRequest& request) noexcept {
        if (state_ == StabilizationExecutionState::Fault &&
            request.intent == StabilizationIntent::Stop && stabilization_request_ok(request))
            return snapshot(true);
        if (request.intent != StabilizationIntent::Stop || !stabilization_request_ok(request))
            return snapshot(false);
        request_ = request;
        state_ = StabilizationExecutionState::Stopped;
        accepted_ = true;
        stable_since_us_ = 0;
        status_detail_ = "Operator STOP accepted; explicit all-wheel stop required";
        return snapshot(true);
    }

    [[nodiscard]] StabilizationStatus status() const noexcept { return current_status(); }
    [[nodiscard]] const Quaternion& target() const noexcept { return target_; }
    void latch_fault(const char* detail) noexcept {
        fail(detail ? detail : "RPM output failed; all-wheel stop requested");
    }

private:
    static bool attitude_error(const Quaternion& target, const Quaternion& current,
                               Vector3& out) noexcept {
        Quaternion q = multiply(conjugate(current), target);
        if (!is_unit_quaternion(q)) return false;
        bool negate = q.w < 0.0;
        if (q.w == 0.0) {
            if (q.x != 0.0) negate = q.x < 0.0;
            else if (q.y != 0.0) negate = q.y < 0.0;
            else negate = q.z < 0.0;
        }
        if (negate)
            q = {-q.w, -q.x, -q.y, -q.z};
        out = rotation_vector_from_quaternion(q);
        return is_finite(out);
    }
    StabilizationRequestError reject(const StabilizationRequest& request,
        StabilizationRequestError error, const char* detail) noexcept {
        request_ = request;
        state_ = StabilizationExecutionState::Rejected;
        accepted_ = false;
        status_detail_ = detail;
        return error;
    }
    void fail(const char* detail) noexcept {
        state_ = StabilizationExecutionState::Fault;
        accepted_ = true;
        status_detail_ = detail;
        stable_since_us_ = 0;
    }
    StabilizationStatus current_status() const noexcept {
        StabilizationStatus result;
        result.state = state_;
        result.accepted = accepted_;
        result.stabilized = state_ == StabilizationExecutionState::Stabilized;
        result.intent = request_.intent;
        result.face = request_.face;
        result.origin_axis = request_.origin_axis;
        std::memcpy(result.pid_preset, request_.pid_preset, sizeof(result.pid_preset));
        result.detail = status_detail_;
        return result;
    }
    LocalRpmAttitudeStabilizerTick snapshot(bool stop_all) const noexcept {
        LocalRpmAttitudeStabilizerTick result;
        result.status = current_status();
        result.stop_all = stop_all;
        return result;
    }

    LocalRpmAttitudeStabilizerConfig config_{};
    PidConfiguration preset_{};
    StabilizationRequest request_{};
    Quaternion target_{};
    Vector3 integral_error_rad_s_{};
    StabilizationExecutionState state_ = StabilizationExecutionState::Idle;
    const char* status_detail_ = "No stabilization request";
    std::uint64_t run_started_us_ = 0;
    std::uint64_t last_time_us_ = 0;
    std::uint64_t stable_since_us_ = 0;
    bool configured_ = false;
    bool accepted_ = false;
};

}  // namespace adcs
