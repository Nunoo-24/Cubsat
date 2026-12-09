#include "adcs/local_rpm_attitude_stabilizer.hpp"

#include <cmath>
#include <cstdio>
#include <cstring>

namespace {
using namespace adcs;

LocalRpmAttitudeStabilizerConfig config() {
    LocalRpmAttitudeStabilizerConfig out;
    out.source = DataSource::Hardware;
    out.clock_domain = ClockDomain::Monotonic;
    out.epoch = 0;
    out.attitude_max_age_us = 100'000;
    out.wheel_feedback_max_age_us = 500'000;
    out.diagnostics_max_age_us = 500'000;
    out.max_step_us = 100'000;
    out.maximum_wheel_rpm = 3000.0;
    out.stable_error_rad = 0.017453292519943295;
    out.stable_rate_rad_s = 0.0005817764173314432;
    out.stable_dwell_us = 2'000'000;
    out.output_profile_verified = true;
    return out;
}

PidConfiguration preset(double kp = 100.0, double ki = 0.0, double kd = 0.0) {
    PidConfiguration out;
    std::strcpy(out.name, "BALANCED");
    out.kp_rpm_per_rad = kp;
    out.ki_rpm_per_rad_s = ki;
    out.kd_rpm_s_per_rad = kd;
    return out;
}

Attitude3DEstimate attitude(std::uint64_t t, Quaternion q = Quaternion::identity(),
                            Vector3 rate = {}) {
    Attitude3DEstimate out;
    out.meta = {t, ClockDomain::Monotonic, DataSource::Hardware,
                SampleValidity::Valid, 0};
    out.body_to_world = q;
    out.body_rate_rad_s = rate;
    return out;
}

MotorFeedback motors(std::uint64_t t) {
    MotorFeedback out;
    out.speeds.meta = {t, ClockDomain::Monotonic, DataSource::Hardware,
                       SampleValidity::Valid, 0};
    out.speeds.sample_timestamp_us.fill(t);
    out.speeds.sample_valid.fill(true);
    out.diagnostics.meta = {t, ClockDomain::Monotonic, DataSource::Hardware,
                            SampleValidity::Valid, 0};
    out.diagnostics.sample_timestamp_us.fill(t);
    out.diagnostics.sample_valid.fill(true);
    out.diagnostics.valid_fields.fill(kMotorDiagKnownMask);
    out.diagnostics.fault.fill(0);
    out.faults_known = true;
    return out;
}

StabilizationRequest start_request() {
    StabilizationRequest out;
    out.intent = StabilizationIntent::Start;
    out.face = StabilizationFace::PosX;
    out.origin_axis = StabilizationOriginAxis::PosOx;
    std::strcpy(out.pid_preset, "BALANCED");
    return out;
}
}

int main() {
    using namespace adcs;
    int failures = 0;
    auto check = [&](bool ok, const char* text) {
        if (!ok) { std::fprintf(stderr, "failed: %s\n", text); ++failures; }
    };

    constexpr std::uint64_t t0 = 1'000'000;
    auto c = config();
    auto p = preset();
    LocalRpmAttitudeStabilizer controller(c);
    check(controller.start(start_request(), true, p, attitude(t0), motors(t0), t0) ==
              StabilizationRequestError::None,
          "fresh calibrated +X to +OX start is accepted");
    auto tick = controller.step(attitude(t0 + 10'000), motors(t0 + 10'000),
                                t0 + 10'000, 10'000);
    check(tick.command_enabled && !tick.stop_all,
          "active PID emits a velocity reference, not explicit STOP");
    check(tick.requested_wheel_rpm == std::array<double, 3>{0.0, 0.0, 0.0},
          "zero PID gains yield three valid 0 RPM velocity targets");

    LocalRpmAttitudeStabilizer turned(c);
    p = preset(100.0);
    const auto yaw45 = quaternion_from_euler(0.0, 0.0, kPi / 4.0);
    check(turned.start(start_request(), true, p, attitude(t0, yaw45), motors(t0), t0) ==
              StabilizationRequestError::None,
          "nonzero +X/+OX initial error is accepted");
    tick = turned.step(attitude(t0 + 10'000, yaw45), motors(t0 + 10'000),
                       t0 + 10'000, 10'000);
    check(tick.command_enabled && tick.requested_wheel_rpm[2] > 0.0,
          "positive rotor RPM produces the body reaction toward +OX from +45 degree yaw");
    check(std::abs(tick.requested_wheel_rpm[2]) <= c.maximum_wheel_rpm,
          "RPM request respects the configured command ceiling");

    LocalRpmAttitudeStabilizer saturated(c);
    p = preset(6000.0);
    check(saturated.start(start_request(), true, p,
              attitude(t0, quaternion_from_euler(0.0, 0.0, kPi / 2.0)), motors(t0), t0) ==
              StabilizationRequestError::None,
          "high-gain fixture starts");
    tick = saturated.step(attitude(t0 + 10'000,
              quaternion_from_euler(0.0, 0.0, kPi / 2.0)), motors(t0 + 10'000),
              t0 + 10'000, 10'000);
    check(tick.command_enabled && (tick.saturation_mask & 0x04U) != 0 &&
              std::abs(tick.requested_wheel_rpm[2]) == c.maximum_wheel_rpm,
          "per-wheel PID output clamps and reports saturation");

    LocalRpmAttitudeStabilizer telemetry_missing(c);
    p = preset();
    const MotorFeedback no_motor_telemetry{};
    check(telemetry_missing.start(start_request(), true, p, attitude(t0),
                                  no_motor_telemetry, t0) ==
              StabilizationRequestError::None,
          "fresh calibrated IMU can start with wheel telemetry unavailable");
    tick = telemetry_missing.step(attitude(t0 + 10'000), no_motor_telemetry,
                                  t0 + 10'000, 10'000);
    check(tick.command_enabled && !tick.stop_all &&
              telemetry_missing.status().state == StabilizationExecutionState::Running,
          "wheel speed telemetry is diagnostic and does not gate the IMU-to-RPM loop");
    auto faulted_motors = no_motor_telemetry;
    faulted_motors.faults_known = true;
    faulted_motors.fault_mask = 0x02;
    tick = telemetry_missing.step(attitude(t0 + 20'000), faulted_motors,
                                  t0 + 20'000, 10'000);
    check(tick.stop_all && !tick.command_enabled &&
              telemetry_missing.status().state == StabilizationExecutionState::Fault,
          "a reported controller fault requests all-wheel STOP");

    c.output_profile_verified = false;
    LocalRpmAttitudeStabilizer unverified(c);
    check(unverified.start(start_request(), true, preset(), attitude(t0), motors(t0), t0) ==
              StabilizationRequestError::ActuatorProfileUnverified,
          "unreviewed output profile keeps hardware start disabled");
    return failures ? 1 : 0;
}
