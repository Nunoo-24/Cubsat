#pragma once

// Cube-owned, deterministic attitude loop coordinator. This is a control
// application seam: it computes guarded wheel-torque requests but never writes
// to a motor bus. The runtime must provide a separately reviewed output driver
// and may instantiate it only with a verified physical profile.

#include "adcs/pid_application_mapping.hpp"
#include "adcs/sample_validation.hpp"
#include "adcs/stabilization_command.hpp"
#include "adcs/target_attitude.hpp"

#include <cmath>
#include <cstring>
#include <array>

namespace adcs {

// Stabilization-only measured electrical/thermal envelope. Values must come
// from reviewed controller configuration and motor limits; defaults keep the
// physical output path unavailable.
struct StabilizationMotorSafetyLimits {
    bool limits_verified = false;
    bool motor_temperature_sensor_verified = false;
    std::uint64_t diagnostics_max_age_us = 0;
    std::array<double, kWheelCount> max_abs_q_current_a{};
    std::array<double, kWheelCount> max_board_temperature_c{};
    std::array<double, kWheelCount> max_motor_temperature_c{};
};

[[nodiscard]] inline bool stabilization_motor_safety_limits_ok(
    const StabilizationMotorSafetyLimits& limits) noexcept {
    if (!limits.limits_verified || !limits.motor_temperature_sensor_verified ||
        !limits.diagnostics_max_age_us) return false;
    for (std::size_t i = 0; i < kWheelCount; ++i) {
        if (!(limits.max_abs_q_current_a[i] > 0.0) ||
            !std::isfinite(limits.max_abs_q_current_a[i]) ||
            !(limits.max_board_temperature_c[i] > 0.0) ||
            !std::isfinite(limits.max_board_temperature_c[i]) ||
            !(limits.max_motor_temperature_c[i] > 0.0) ||
            !std::isfinite(limits.max_motor_temperature_c[i])) return false;
    }
    return true;
}

[[nodiscard]] inline bool stabilization_motor_feedback_safe(
    const MotorFeedback& motors, const StabilizationMotorSafetyLimits& limits,
    const TimeContext& now, DataSource expected_source) noexcept {
    if (!stabilization_motor_safety_limits_ok(limits)) return false;
    auto context = now;
    context.max_age_us = limits.diagnostics_max_age_us;
    const auto& diagnostics = motors.diagnostics;
    if (check_motor_diagnostics(diagnostics, context) != DataCheck::Usable ||
        diagnostics.meta.source != expected_source) return false;

    constexpr auto required_fields = static_cast<std::uint8_t>(
        kMotorDiagQCurrentValid | kMotorDiagBoardTemperatureValid |
        kMotorDiagMotorTemperatureValid);
    for (std::size_t i = 0; i < kWheelCount; ++i) {
        const auto timestamp = diagnostics.sample_timestamp_us[i];
        if (!diagnostics.sample_valid[i] || timestamp > now.now_us ||
            now.now_us - timestamp > limits.diagnostics_max_age_us ||
            (diagnostics.valid_fields[i] & required_fields) != required_fields ||
            !std::isfinite(diagnostics.measured_q_current_a[i]) ||
            !std::isfinite(diagnostics.board_temperature_c[i]) ||
            !std::isfinite(diagnostics.motor_temperature_c[i]) ||
            std::abs(diagnostics.measured_q_current_a[i]) > limits.max_abs_q_current_a[i] ||
            diagnostics.board_temperature_c[i] > limits.max_board_temperature_c[i] ||
            diagnostics.motor_temperature_c[i] > limits.max_motor_temperature_c[i])
            return false;
    }
    return true;
}

struct LocalAttitudeStabilizerConfig {
    ControlApplicationConfig control;
    std::uint64_t max_step_us = 0;
    std::uint64_t stable_dwell_us = 0;
    double stable_error_rad = 0.0;
    double stable_rate_rad_s = 0.0;
    // Optional all-axis instability recovery. Defaults keep it disabled.
    // Both thresholds must be exceeded on every axis for the configured dwell.
    double recovery_error_axis_min_rad = 0.0;
    double recovery_rate_axis_min_rad_s = 0.0;
    std::uint64_t recovery_trigger_dwell_us = 0;
    bool recovery_enabled = false;
    StabilizationMotorSafetyLimits motor_safety;
    bool output_profile_verified = false;
};

struct LocalAttitudeStabilizerTick {
    StabilizationStatus status;
    WheelTorqueRequest request;
    AppliedActuation applied;
    double attitude_error_rad = 0.0;
    // The owner must translate this into an explicit all-wheel stop.
    bool stop_all = false;
};

[[nodiscard]] inline bool local_attitude_stabilizer_config_ok(
    const LocalAttitudeStabilizerConfig& config) noexcept {
    return control_application_config_ok(config.control) && config.max_step_us > 0 &&
        config.max_step_us <= config.control.max_step_us && config.stable_dwell_us > 0 &&
        std::isfinite(config.stable_error_rad) && config.stable_error_rad > 0.0 &&
        config.stable_error_rad < kPi && std::isfinite(config.stable_rate_rad_s) &&
        config.stable_rate_rad_s > 0.0 &&
        (!config.output_profile_verified ||
         stabilization_motor_safety_limits_ok(config.motor_safety)) &&
        (!config.recovery_enabled ||
         (std::isfinite(config.recovery_error_axis_min_rad) &&
          config.recovery_error_axis_min_rad > 0.0 &&
          config.recovery_error_axis_min_rad <= kPi &&
          std::isfinite(config.recovery_rate_axis_min_rad_s) &&
          config.recovery_rate_axis_min_rad_s > 0.0 &&
          config.recovery_trigger_dwell_us > 0));
}

enum class StabilizationRecoveryPhase : std::uint8_t {
    Disabled, PrimaryTarget, AligningRecoveryFace, ReturningToPrimary
};

class LocalAttitudeStabilizer {
public:
    explicit LocalAttitudeStabilizer(const LocalAttitudeStabilizerConfig& config) noexcept
        : config_(config), configured_(local_attitude_stabilizer_config_ok(config)) {}

    [[nodiscard]] StabilizationRequestError start(
        const StabilizationRequest& request, const StabilizationReadiness& readiness,
        const PidConfiguration& active_preset, const Attitude3DEstimate& attitude,
        const MotorFeedback& motors, std::uint64_t now_us) noexcept {
        if (state_ == StabilizationExecutionState::Running ||
            state_ == StabilizationExecutionState::Stabilized) {
            return StabilizationRequestError::InvalidIntent;
        }
        if (state_ == StabilizationExecutionState::Fault)
            return StabilizationRequestError::InvalidIntent;
        if (request.intent != StabilizationIntent::Start) {
            reject(request, "START intent required");
            return StabilizationRequestError::InvalidIntent;
        }
        if (!configured_ || !config_.output_profile_verified) {
            reject(request, "Verified actuator profile required");
            return StabilizationRequestError::ActuatorProfileUnverified;
        }

        StabilizationReadiness checked = readiness;
        checked.actuator_profile_verified = config_.output_profile_verified;
        checked.requested_preset_active = pid_configuration_ok(active_preset) &&
            std::strncmp(request.pid_preset, active_preset.name,
                         kPidConfigurationNameCapacity) == 0;
        const TimeContext context{now_us, config_.control.clock_domain,
                                  config_.control.epoch,
                                  config_.control.body_gains.attitude_max_age_us};
        checked.attitude_valid = check_attitude_3d(attitude, context) == DataCheck::Usable &&
                                 attitude.meta.source == config_.control.actuator.source;
        checked.attitude_age_us = attitude.meta.timestamp_us <= now_us ?
            now_us - attitude.meta.timestamp_us : UINT64_MAX;
        checked.max_attitude_age_us = config_.control.body_gains.attitude_max_age_us;
        WheelTorqueRequest zero;
        zero.enabled = true;
        zero.meta = {now_us, config_.control.clock_domain, config_.control.actuator.source,
                     SampleValidity::Valid, config_.control.epoch};
        TimeContext motor_context{now_us, config_.control.clock_domain,
                                  config_.control.epoch, 0};
        checked.wheel_feedback_valid = limit_motor_command(
            zero, motors, motor_context, config_.control.actuator).state == ActuatorState::Enabled &&
            stabilization_motor_feedback_safe(motors, config_.motor_safety,
                {now_us, config_.control.clock_domain, config_.control.epoch, 0},
                config_.control.actuator.source);

        const auto preflight = stabilization_preflight(request, checked);
        if (preflight != StabilizationRequestError::None) {
            reject(request, detail_for(preflight));
            return preflight;
        }
        ControlApplicationConfig applied_config{};
        if (!pid_preset_to_control_application_config(active_preset, config_.control,
                                                       applied_config)) {
            reject(request, "Active PID preset is not supported by this controller");
            return StabilizationRequestError::PresetNotActive;
        }
        Quaternion target{};
        if (!target_attitude_for_face(attitude.body_to_world,
                                      stabilization_signed_axis(request.face),
                                      stabilization_signed_axis(request.origin_axis), target)) {
            reject(request, "Current attitude cannot define the target");
            return StabilizationRequestError::AttitudeUnavailable;
        }

        request_ = request;
        target_ = target;
        recovery_phase_ = config_.recovery_enabled &&
            request.face == StabilizationFace::PosX &&
            request.origin_axis == StabilizationOriginAxis::PosOx
            ? StabilizationRecoveryPhase::PrimaryTarget
            : StabilizationRecoveryPhase::Disabled;
        recovery_since_us_ = 0;
        recovery_tracking_ = false;
        active_control_ = applied_config;
        state_ = StabilizationExecutionState::Running;
        accepted_ = true;
        last_time_us_ = now_us;
        stable_since_us_ = 0;
        status_detail_ = "Cube-local attitude loop running";
        return StabilizationRequestError::None;
    }

    [[nodiscard]] LocalAttitudeStabilizerTick step(
        const Attitude3DEstimate& attitude, const MotorFeedback& motors,
        std::uint64_t now_us, std::uint64_t dt_us) noexcept {
        if (state_ != StabilizationExecutionState::Running &&
            state_ != StabilizationExecutionState::Stabilized) return snapshot(false);
        if (!dt_us || dt_us > config_.max_step_us || now_us <= last_time_us_ ||
            now_us - last_time_us_ > config_.max_step_us) {
            fail("Control timing invalid; stop requested");
            return snapshot(true);
        }
        last_time_us_ = now_us;
        if (!stabilization_motor_feedback_safe(motors, config_.motor_safety,
                {now_us, active_control_.clock_domain, active_control_.epoch, 0},
                active_control_.actuator.source)) {
            fail("Motor current/thermal feedback invalid or outside verified limits; stop requested");
            return snapshot(true);
        }
        const TimeContext context{now_us, active_control_.clock_domain,
                                  active_control_.epoch, 0};
        AttitudeReference reference;
        reference.meta = {now_us, active_control_.clock_domain,
                          active_control_.actuator.source, SampleValidity::Valid,
                          active_control_.epoch};
        reference.enabled = true;
        reference.body_to_world = target_;
        auto controlled = control_attitude(reference, attitude, motors, context,
            active_control_.body_gains, active_control_.mounting, active_control_.actuator);
        const auto recovery_phase_before = recovery_phase_;
        update_recovery(attitude, controlled.error_rotation_body, now_us);
        if (state_ == StabilizationExecutionState::Fault) return snapshot(true);
        if (recovery_phase_ != recovery_phase_before) {
            reference.body_to_world = target_;
            controlled = control_attitude(reference, attitude, motors, context,
                active_control_.body_gains, active_control_.mounting,
                active_control_.actuator);
        }
        if (recovery_phase_ == StabilizationRecoveryPhase::AligningRecoveryFace &&
            recovery_target_stable(attitude, now_us)) {
            Quaternion primary{};
            if (!target_attitude_for_face(attitude.body_to_world, SignedAxis::PosX,
                                          SignedAxis::PosX, primary)) {
                fail("Cannot restore +X/+OX target after recovery; stop requested");
                return snapshot(true);
            }
            target_ = primary;
            recovery_phase_ = StabilizationRecoveryPhase::ReturningToPrimary;
            stable_since_us_ = 0;
            status_detail_ = "Recovery alignment held; returning to +X/+OX";
            reference.body_to_world = target_;
            controlled = control_attitude(reference, attitude, motors, context,
                active_control_.body_gains, active_control_.mounting,
                active_control_.actuator);
        }
        LocalAttitudeStabilizerTick out;
        out.status = current_status();
        out.request = controlled.request;
        out.applied = controlled.applied;
        out.attitude_error_rad = norm(controlled.error_rotation_body);
        if (controlled.applied.state != ActuatorState::Enabled ||
            !std::isfinite(out.attitude_error_rad)) {
            fail("Attitude or wheel feedback lost; stop requested");
            return snapshot(true);
        }
        // Publish only the limited values to the hardware adapter. The
        // controller's unsaturated request is intentionally not actionable.
        out.request.motor_torque_nm = controlled.applied.motor_torque_nm;
        if (out.attitude_error_rad <= config_.stable_error_rad &&
            norm(attitude.body_rate_rad_s) <= config_.stable_rate_rad_s) {
            if (!stable_since_us_) stable_since_us_ = now_us;
            if (now_us - stable_since_us_ >= config_.stable_dwell_us) {
                state_ = StabilizationExecutionState::Stabilized;
                status_detail_ = "+X/+OX target held within attitude and rate limits";
            }
        } else {
            stable_since_us_ = 0;
            state_ = StabilizationExecutionState::Running;
            if (recovery_phase_ == StabilizationRecoveryPhase::AligningRecoveryFace)
                status_detail_ = "Out-of-control recovery: aligning +Y with +OZ";
            else if (recovery_phase_ == StabilizationRecoveryPhase::ReturningToPrimary)
                status_detail_ = "Recovery alignment held; returning to +X/+OX";
            else
                status_detail_ = "Cube-local attitude loop running";
        }
        out.status = current_status();
        return out;
    }

    [[nodiscard]] LocalAttitudeStabilizerTick stop(
        const StabilizationRequest& request) noexcept {
        LocalAttitudeStabilizerTick out;
        if (state_ == StabilizationExecutionState::Fault &&
            request.intent == StabilizationIntent::Stop && stabilization_request_ok(request))
            return snapshot(true); // fault stays latched; repeat the stop request
        if (request.intent != StabilizationIntent::Stop || !stabilization_request_ok(request)) {
            if (state_ != StabilizationExecutionState::Running &&
                state_ != StabilizationExecutionState::Stabilized)
                reject(request, "Invalid stop request");
            return snapshot(false);
        }
        request_ = request;
        state_ = StabilizationExecutionState::Stopped;
        accepted_ = true;
        status_detail_ = "Operator stop accepted; all-wheel stop required";
        out = snapshot(true);
        return out;
    }

    // Fault clearing is deliberately separate from STOP and START. The runtime
    // should call this only after the underlying controller fault has cleared.
    [[nodiscard]] bool clear_fault(const StabilizationReadiness& readiness,
                                   const Attitude3DEstimate& attitude,
                                   const MotorFeedback& motors,
                                   std::uint64_t now_us) noexcept {
        if (state_ != StabilizationExecutionState::Fault || !configured_ ||
            !config_.output_profile_verified || !readiness.calibration_applied)
            return false;
        const TimeContext attitude_context{now_us, config_.control.clock_domain,
            config_.control.epoch, config_.control.body_gains.attitude_max_age_us};
        if (check_attitude_3d(attitude, attitude_context) != DataCheck::Usable ||
            attitude.meta.source != config_.control.actuator.source) return false;
        WheelTorqueRequest zero;
        zero.enabled = true;
        zero.meta = {now_us, config_.control.clock_domain, config_.control.actuator.source,
                     SampleValidity::Valid, config_.control.epoch};
        if (limit_motor_command(zero, motors,
                {now_us, config_.control.clock_domain, config_.control.epoch, 0},
                config_.control.actuator).state != ActuatorState::Enabled ||
            !stabilization_motor_feedback_safe(motors, config_.motor_safety,
                {now_us, config_.control.clock_domain, config_.control.epoch, 0},
                config_.control.actuator.source)) return false;
        request_ = {};
        target_ = {};
        state_ = StabilizationExecutionState::Idle;
        accepted_ = false;
        last_time_us_ = now_us;
        stable_since_us_ = 0;
        recovery_since_us_ = 0;
        recovery_tracking_ = false;
        recovery_phase_ = StabilizationRecoveryPhase::Disabled;
        status_detail_ = "Fault cleared after fresh sensor and wheel checks";
        return true;
    }

    [[nodiscard]] StabilizationStatus status() const noexcept { return current_status(); }
    [[nodiscard]] const Quaternion& target() const noexcept { return target_; }

    // Hardware adapters call this when a torque/stop write fails. The fault
    // remains latched until clear_fault() validates fresh feedback.
    void latch_fault(const char* detail) noexcept {
        fail(detail ? detail : "Actuator write failed; stop requested");
    }

private:
    [[nodiscard]] bool recovery_condition(const Vector3& error,
                                         const Vector3& rate) const noexcept {
        const double e = config_.recovery_error_axis_min_rad;
        const double r = config_.recovery_rate_axis_min_rad_s;
        return std::fabs(error.x) >= e && std::fabs(error.y) >= e &&
               std::fabs(error.z) >= e && std::fabs(rate.x) >= r &&
               std::fabs(rate.y) >= r && std::fabs(rate.z) >= r;
    }

    void update_recovery(const Attitude3DEstimate& attitude,
                         const Vector3& error, std::uint64_t now_us) noexcept {
        if (recovery_phase_ == StabilizationRecoveryPhase::Disabled ||
            recovery_phase_ == StabilizationRecoveryPhase::AligningRecoveryFace)
            return;
        if (!recovery_condition(error, attitude.body_rate_rad_s)) {
            recovery_since_us_ = 0;
            recovery_tracking_ = false;
            return;
        }
        if (!recovery_tracking_) {
            recovery_since_us_ = now_us;
            recovery_tracking_ = true;
        }
        if (now_us - recovery_since_us_ < config_.recovery_trigger_dwell_us) return;
        if (recovery_phase_ == StabilizationRecoveryPhase::ReturningToPrimary) {
            fail("All-axis instability recurred after recovery; stop requested");
            return;
        }
        Quaternion recovery_target{};
        if (!target_attitude_for_recovery(attitude.body_to_world, recovery_target)) {
            fail("Cannot define +Y/+OZ recovery target; stop requested");
            return;
        }
        target_ = recovery_target;
        recovery_phase_ = StabilizationRecoveryPhase::AligningRecoveryFace;
        recovery_since_us_ = 0;
        recovery_tracking_ = false;
        stable_since_us_ = 0;
        status_detail_ = "Out-of-control recovery: aligning +Y with +OZ";
    }

    [[nodiscard]] bool recovery_target_stable(const Attitude3DEstimate& attitude,
                                             std::uint64_t now_us) noexcept {
        const double error = rotation_angle_between(attitude.body_to_world, target_);
        const double rate = norm(attitude.body_rate_rad_s);
        if (std::isfinite(error) && std::isfinite(rate) &&
            error <= config_.stable_error_rad && rate <= config_.stable_rate_rad_s) {
            if (!stable_since_us_) stable_since_us_ = now_us;
            return now_us - stable_since_us_ >= config_.stable_dwell_us;
        }
        stable_since_us_ = 0;
        return false;
    }

    static const char* detail_for(StabilizationRequestError error) noexcept {
        switch (error) {
            case StabilizationRequestError::CalibrationRequired: return "Cube calibration required";
            case StabilizationRequestError::AttitudeUnavailable: return "Valid attitude unavailable";
            case StabilizationRequestError::AttitudeStale: return "Attitude sample stale";
            case StabilizationRequestError::WheelFeedbackUnavailable: return "Wheel feedback unavailable";
            case StabilizationRequestError::ControllerFaultReported: return "Wheel controller fault reported";
            case StabilizationRequestError::ActuatorProfileUnverified: return "Verified actuator profile required";
            case StabilizationRequestError::PresetNotActive: return "Requested PID preset is not active";
            case StabilizationRequestError::InvalidIntent: return "Invalid stabilization intent";
            case StabilizationRequestError::InvalidFace: return "Invalid cube face";
            case StabilizationRequestError::InvalidOriginAxis: return "Invalid origin axis";
            case StabilizationRequestError::InvalidPreset: return "Invalid PID preset name";
            case StabilizationRequestError::None: return "Ready";
        }
        return "Invalid stabilization request";
    }

    void reject(const StabilizationRequest& request, const char* detail) noexcept {
        request_ = request;
        state_ = StabilizationExecutionState::Rejected;
        accepted_ = false;
        status_detail_ = detail;
    }

    void fail(const char* detail) noexcept {
        state_ = StabilizationExecutionState::Fault;
        accepted_ = true;
        status_detail_ = detail;
        stable_since_us_ = 0;
    }

    [[nodiscard]] StabilizationStatus current_status() const noexcept {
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

    [[nodiscard]] LocalAttitudeStabilizerTick snapshot(bool stop_all) const noexcept {
        LocalAttitudeStabilizerTick result;
        result.status = current_status();
        result.stop_all = stop_all;
        return result;
    }

    LocalAttitudeStabilizerConfig config_{};
    ControlApplicationConfig active_control_{};
    StabilizationRequest request_{};
    Quaternion target_{};
    StabilizationRecoveryPhase recovery_phase_ = StabilizationRecoveryPhase::Disabled;
    StabilizationExecutionState state_ = StabilizationExecutionState::Idle;
    const char* status_detail_ = "No stabilization request";
    std::uint64_t last_time_us_ = 0;
    std::uint64_t stable_since_us_ = 0;
    std::uint64_t recovery_since_us_ = 0;
    bool recovery_tracking_ = false;
    bool configured_ = false;
    bool accepted_ = false;
};

}  // namespace adcs
