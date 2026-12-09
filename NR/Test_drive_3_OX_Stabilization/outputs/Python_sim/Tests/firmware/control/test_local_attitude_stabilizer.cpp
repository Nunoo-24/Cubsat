#include "adcs/local_attitude_stabilizer.hpp"

#include <cstdio>
#include <cstring>
#include <limits>

namespace {
using namespace adcs;

LocalAttitudeStabilizerConfig config(bool verified = true) {
    LocalAttitudeStabilizerConfig out;
    out.control.clock_domain = ClockDomain::Monotonic;
    out.control.epoch = 3;
    out.control.actuator.source = DataSource::Hardware;
    out.control.actuator.max_torque_nm = {0.05, 0.05, 0.05};
    out.control.actuator.max_relative_speed_rad_s = {100.0, 100.0, 100.0};
    out.control.actuator.command_max_age_us = 100'000;
    out.control.actuator.feedback_max_age_us = 200'000;
    out.control.mounting.axes_body = {{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}};
    out.control.wheel_gains.kp = {0.01, 0.01, 0.01};
    out.control.wheel_gains.ki = {0, 0, 0};
    out.control.wheel_gains.integral_limit_nm = {0, 0, 0};
    out.control.wheel_gains.max_dt_us = 10'000;
    out.control.body_gains.angle_gain_s_inv = {1, 1, 1};
    out.control.body_gains.rate_gain_nm_s = {0.05, 0.05, 0.05};
    out.control.body_gains.max_rate_rad_s = {1, 1, 1};
    out.control.body_gains.attitude_max_age_us = 100'000;
    out.control.max_step_us = 10'000;
    out.control.reference_timeout_us = 100'000;
    out.max_step_us = 10'000;
    out.stable_dwell_us = 10'000;
    out.stable_error_rad = 0.02;
    out.stable_rate_rad_s = 0.01;
    out.motor_safety.limits_verified = true;
    out.motor_safety.motor_temperature_sensor_verified = true;
    out.motor_safety.diagnostics_max_age_us = 200'000;
    out.motor_safety.max_abs_q_current_a = {5.0, 5.0, 5.0};
    out.motor_safety.max_board_temperature_c = {80.0, 80.0, 80.0};
    out.motor_safety.max_motor_temperature_c = {100.0, 100.0, 100.0};
    out.output_profile_verified = verified;
    return out;
}

PidConfiguration preset() {
    PidConfiguration out;
    std::strcpy(out.name, "Low power");
    out.kp_nm_rad = 0.08;
    out.ki_nm_per_rad_s = 0.0;
    out.kd_nm_s_rad = 0.06;
    out.max_torque_nm = 0.01;
    out.max_reference_rate_deg_s = 30.0;
    out.max_wheel_rad_s = 40.0;
    return out;
}

Attitude3DEstimate attitude(std::uint64_t now, Quaternion q = Quaternion::identity(),
                            Vector3 rate = {}) {
    Attitude3DEstimate out;
    out.meta = {now, ClockDomain::Monotonic, DataSource::Hardware,
                SampleValidity::Valid, 3};
    out.body_to_world = q;
    out.body_rate_rad_s = rate;
    return out;
}

MotorFeedback motors(std::uint64_t now) {
    MotorFeedback out;
    out.speeds.meta = {now, ClockDomain::Monotonic, DataSource::Hardware,
                       SampleValidity::Valid, 3};
    out.diagnostics.meta = {now, ClockDomain::Monotonic, DataSource::Hardware,
                            SampleValidity::Valid, 3};
    out.diagnostics.sample_timestamp_us.fill(now);
    out.diagnostics.sample_valid.fill(true);
    out.diagnostics.valid_fields.fill(static_cast<std::uint8_t>(
        kMotorDiagQCurrentValid | kMotorDiagBoardTemperatureValid |
        kMotorDiagMotorTemperatureValid));
    out.diagnostics.board_temperature_c.fill(25.0);
    out.diagnostics.motor_temperature_c.fill(30.0);
    out.faults_known = true;
    return out;
}

StabilizationRequest start_request(StabilizationFace face = StabilizationFace::PosZ,
                                   StabilizationOriginAxis axis = StabilizationOriginAxis::PosOx) {
    StabilizationRequest request;
    request.intent = StabilizationIntent::Start;
    request.face = face;
    request.origin_axis = axis;
    std::strcpy(request.pid_preset, "Low power");
    return request;
}
}

int main() {
    using namespace adcs;
    int failures = 0;
    auto check = [&](bool condition, const char* expression) {
        if (!condition) {
            std::fprintf(stderr, "failed: %s\n", expression);
            ++failures;
        }
    };

    const auto p = preset();
    StabilizationReadiness ready;
    ready.calibration_applied = true;
    ready.attitude_valid = true;
    ready.attitude_age_us = 0;
    ready.max_attitude_age_us = 100'000;
    ready.wheel_feedback_valid = true;
    ready.actuator_profile_verified = true;
    ready.requested_preset_active = true;

    LocalAttitudeStabilizer unavailable(config(false));
    check(unavailable.start(start_request(), ready, p, attitude(1'000), motors(1'000), 1'000) ==
              StabilizationRequestError::ActuatorProfileUnverified,
          "unverified motor profile prevents local stabilization start");
    check(!unavailable.status().accepted &&
              unavailable.status().state == StabilizationExecutionState::Rejected,
          "rejected command is not misreported as accepted");

    auto unreviewed_safety_config = config();
    unreviewed_safety_config.motor_safety.limits_verified = false;
    LocalAttitudeStabilizer unreviewed_safety(unreviewed_safety_config);
    check(unreviewed_safety.start(start_request(), ready, p, attitude(1'000),
                                  motors(1'000), 1'000) ==
              StabilizationRequestError::ActuatorProfileUnverified,
          "missing reviewed current/thermal limits prevent stabilization arming");
    auto unverified_sensor_config = config();
    unverified_sensor_config.motor_safety.motor_temperature_sensor_verified = false;
    LocalAttitudeStabilizer unverified_sensor(unverified_sensor_config);
    check(unverified_sensor.start(start_request(), ready, p, attitude(1'000),
                                 motors(1'000), 1'000) ==
              StabilizationRequestError::ActuatorProfileUnverified,
          "unverified motor-temperature sensing prevents stabilization arming");

    LocalAttitudeStabilizer stable(config());
    const auto request = start_request();
    check(stable.start(request, ready, p, attitude(1'000), motors(1'000), 1'000) ==
              StabilizationRequestError::None,
          "verified calibrated request with active preset starts");
    check(stable.status().state == StabilizationExecutionState::Running,
          "start reports running locally");
    check(stable.start(request, ready, p, attitude(2'000), motors(2'000), 2'000) ==
              StabilizationRequestError::InvalidIntent &&
              stable.status().state == StabilizationExecutionState::Running,
          "duplicate START cannot discard an active stabilization task");
    const auto invalid_stop = stable.stop(request);
    check(!invalid_stop.stop_all &&
              stable.status().state == StabilizationExecutionState::Running,
          "invalid STOP cannot silently cancel or overwrite an active task");
    const auto target_face = rotate(stable.target(), {0, 0, 1});
    check(dot(target_face, {1, 0, 0}) > 1.0 - 1e-12,
          "body face is mapped to the selected origin axis");
    auto tick = stable.step(attitude(10'000, stable.target()), motors(10'000), 10'000, 9'000);
    check(tick.applied.state == ActuatorState::Enabled && tick.request.enabled,
          "fresh feedback produces a guarded wheel request");
    check(std::abs(tick.request.motor_torque_nm[0]) <= 0.01 + 1e-12 &&
              std::abs(tick.request.motor_torque_nm[1]) <= 0.01 + 1e-12 &&
              std::abs(tick.request.motor_torque_nm[2]) <= 0.01 + 1e-12,
          "exposed hardware request uses the active preset's narrowed torque limit");
    check(tick.status.state == StabilizationExecutionState::Running,
          "stable dwell does not finish prematurely");

    for (std::size_t wheel = 0; wheel < kWheelCount; ++wheel) {
        for (unsigned failure = 0; failure < 9; ++failure) {
            auto guarded_config = config();
            if (failure == 4)
                guarded_config.motor_safety.diagnostics_max_age_us = 5'000;
            LocalAttitudeStabilizer guarded(guarded_config);
            check(guarded.start(request, ready, p, attitude(1'000),
                                motors(1'000), 1'000) ==
                      StabilizationRequestError::None,
                  "current/thermal failure case starts with safe feedback");
            auto unsafe = motors(10'000);
            switch (failure) {
                case 0:
                    unsafe.diagnostics.measured_q_current_a[wheel] = 5.01;
                    break;
                case 1:
                    unsafe.diagnostics.board_temperature_c[wheel] = 80.01;
                    break;
                case 2:
                    unsafe.diagnostics.motor_temperature_c[wheel] = 100.01;
                    break;
                case 3:
                    unsafe.diagnostics.valid_fields[wheel] &=
                        static_cast<std::uint8_t>(~kMotorDiagQCurrentValid);
                    break;
                case 4:
                    unsafe.diagnostics.sample_timestamp_us[wheel] = 1;
                    break;
                case 5:
                    unsafe.diagnostics.sample_valid[wheel] = false;
                    break;
                case 6:
                    unsafe.diagnostics.valid_fields[wheel] &=
                        static_cast<std::uint8_t>(~kMotorDiagBoardTemperatureValid);
                    break;
                case 7:
                    unsafe.diagnostics.valid_fields[wheel] &=
                        static_cast<std::uint8_t>(~kMotorDiagMotorTemperatureValid);
                    break;
                case 8:
                    unsafe.diagnostics.motor_temperature_c[wheel] =
                        std::numeric_limits<double>::quiet_NaN();
                    break;
            }
            tick = guarded.step(attitude(10'000), unsafe, 10'000, 9'000);
            check(tick.stop_all && tick.status.state == StabilizationExecutionState::Fault &&
                      !tick.request.enabled,
                  "each wheel current/thermal limit or validity failure requests all-wheel stop");
        }
    }
    tick = stable.step(attitude(20'000, stable.target()), motors(20'000), 20'000, 10'000);
    check(tick.status.state == StabilizationExecutionState::Stabilized &&
              tick.status.stabilized,
          "target is reported stabilized only after the configured dwell");

    StabilizationRequest stop_request;
    stop_request.intent = StabilizationIntent::Stop;
    tick = stable.stop(stop_request);
    check(tick.stop_all && tick.status.state == StabilizationExecutionState::Stopped &&
              tick.status.accepted,
          "STOP requests an explicit all-wheel stop");
    check(stabilization_status_ok(tick.status), "STOP status matches the wire contract");

    auto stale_config = config();
    stale_config.control.body_gains.attitude_max_age_us = 5'000;
    LocalAttitudeStabilizer stale(stale_config);
    check(stale.start(request, ready, p, attitude(1'000), motors(1'000), 1'000) ==
              StabilizationRequestError::None,
          "valid start accepted before freshness-loss case");
    tick = stale.step(attitude(1'000), motors(10'000), 10'000, 9'000);
    check(tick.stop_all && tick.status.state == StabilizationExecutionState::Fault &&
              !tick.request.enabled,
          "stale estimator/feedback transition faults and requests all-wheel stop");

    for (std::size_t wheel = 0; wheel < kWheelCount; ++wheel) {
        LocalAttitudeStabilizer wheel_fault(config());
        check(wheel_fault.start(request, ready, p, attitude(1'000), motors(1'000), 1'000) ==
                  StabilizationRequestError::None,
              "per-wheel fault case starts from fresh feedback");
        auto one_wheel_fault = motors(10'000);
        one_wheel_fault.fault_mask = static_cast<std::uint32_t>(1U << wheel);
        tick = wheel_fault.step(attitude(10'000), one_wheel_fault, 10'000, 9'000);
        check(tick.stop_all && tick.status.state == StabilizationExecutionState::Fault &&
                  !tick.request.enabled,
              "fault on each individual wheel faults the combined controller and requests stop");
    }

    LocalAttitudeStabilizer latched(config());
    check(latched.start(request, ready, p, attitude(1'000), motors(1'000), 1'000) ==
              StabilizationRequestError::None,
          "fault-latch case starts from valid state");
    tick = latched.step(attitude(20'000), motors(20'000), 20'000, 20'000);
    check(tick.stop_all && tick.status.state == StabilizationExecutionState::Fault,
          "invalid control cadence latches a fault and requests stop");
    tick = latched.stop(stop_request);
    check(tick.status.state == StabilizationExecutionState::Fault && tick.stop_all,
          "operator STOP repeats output stop without clearing the fault latch");
    check(latched.start(request, ready, p, attitude(21'000), motors(21'000), 21'000) ==
              StabilizationRequestError::InvalidIntent,
          "fault-latched controller cannot restart via START");
    check(latched.clear_fault(ready, attitude(22'000), motors(22'000), 22'000) &&
              latched.status().state == StabilizationExecutionState::Idle,
          "fault reset requires explicit fresh-sensor and fresh-wheel checks");

    auto recovery_config = config();
    recovery_config.recovery_enabled = true;
    recovery_config.recovery_error_axis_min_rad = 0.1;
    recovery_config.recovery_rate_axis_min_rad_s = 0.05;
    recovery_config.recovery_trigger_dwell_us = 10'000;
    LocalAttitudeStabilizer recovery(recovery_config);
    check(recovery.start(start_request(StabilizationFace::PosX,
                                       StabilizationOriginAxis::PosOx),
                         ready, p, attitude(1'000), motors(1'000), 1'000) ==
              StabilizationRequestError::None,
          "configured recovery policy starts the +X/+OX test");
    const Quaternion unstable = quaternion_from_rotation_vector({0.2, 0.2, 0.2});
    tick = recovery.step(attitude(10'000, unstable, {0.1, 0.1, 0.1}),
                         motors(10'000), 10'000, 9'000);
    check(tick.status.state == StabilizationExecutionState::Running &&
              rotation_angle_between(recovery.target(), Quaternion::identity()) < 1e-12,
          "all-axis recovery waits for its persistence dwell");
    tick = recovery.step(attitude(20'000, unstable, {0.1, 0.1, 0.1}),
                         motors(20'000), 20'000, 10'000);
    check(tick.status.state == StabilizationExecutionState::Running &&
              std::strstr(tick.status.detail, "aligning +Y with +OZ") != nullptr,
          "persistent high-amplitude error selects +Y/+OZ recovery");
    check(dot(rotate(recovery.target(), {0, 1, 0}), {0, 0, 1}) > 1.0 - 1e-12,
          "recovery phase aligns the Cube +Y axis to reference +Z");
    tick = recovery.step(attitude(30'000, recovery.target()), motors(30'000),
                         30'000, 10'000);
    tick = recovery.step(attitude(40'000, recovery.target()), motors(40'000),
                         40'000, 10'000);
    check(tick.status.state == StabilizationExecutionState::Running &&
              std::strstr(tick.status.detail, "returning to +X/+OX") != nullptr,
          "stable recovery face returns to the minimum-change +X/+OX target");
    check(dot(rotate(recovery.target(), {1, 0, 0}), {1, 0, 0}) > 1.0 - 1e-12,
          "return phase realigns Cube +X to reference +OX");

    LocalAttitudeStabilizer single_axis_recovery(recovery_config);
    check(single_axis_recovery.start(start_request(StabilizationFace::PosX,
                                                    StabilizationOriginAxis::PosOx),
                                     ready, p, attitude(1'000), motors(1'000), 1'000) ==
              StabilizationRequestError::None,
          "single-axis guard case starts");
    const Quaternion single_axis_error = quaternion_from_rotation_vector({0.2, 0.0, 0.0});
    for (std::uint64_t t = 10'000; t <= 40'000; t += 10'000)
        tick = single_axis_recovery.step(attitude(t, single_axis_error, {0.1, 0.0, 0.0}),
                                         motors(t), t, 10'000);
    check(tick.status.state == StabilizationExecutionState::Running &&
              rotation_angle_between(single_axis_recovery.target(), Quaternion::identity()) < 1e-12,
          "single-axis high amplitude does not trigger all-axis recovery");

    auto invalid_recovery_config = recovery_config;
    invalid_recovery_config.recovery_rate_axis_min_rad_s = 0.0;
    check(!local_attitude_stabilizer_config_ok(invalid_recovery_config),
          "recovery policy rejects a missing per-axis rate threshold");

    LocalAttitudeStabilizer no_calibration(config());
    ready.calibration_applied = false;
    check(no_calibration.start(request, ready, p, attitude(1'000), motors(1'000), 1'000) ==
              StabilizationRequestError::CalibrationRequired,
          "no physical attitude calibration prevents start");

    return failures ? 1 : 0;
}
