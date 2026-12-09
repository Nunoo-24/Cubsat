#include "adcs/local_attitude_stabilizer.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstdio>
#include <cstring>
#include <utility>

namespace {
using namespace adcs;

constexpr std::uint64_t kDtUs = 10'000;
constexpr double kBodyInertia = 0.02;  // C5 hypothetical orthogonal fixture
constexpr double kWheelInertia = 0.001;
constexpr double kTestPi = 3.14159265358979323846;
constexpr double kUserTorqueCeilingNm = 0.05;

double max_abs_wheel_rate(const Vector3& wheel_rates) {
    return std::max({std::abs(wheel_rates.x), std::abs(wheel_rates.y),
                     std::abs(wheel_rates.z)});
}

LocalAttitudeStabilizerConfig make_config(bool recovery) {
    LocalAttitudeStabilizerConfig out;
    out.control.clock_domain = ClockDomain::Simulation;
    out.control.epoch = 7;
    out.control.actuator.source = DataSource::Simulated;
    out.control.actuator.max_torque_nm = {0.05, 0.05, 0.05};
    out.control.actuator.max_relative_speed_rad_s = {40.0, 40.0, 40.0};
    out.control.actuator.command_max_age_us = 100'000;
    out.control.actuator.feedback_max_age_us = 20'000;
    out.control.mounting.axes_body = {{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}};
    out.control.wheel_gains.kp = {0.01, 0.01, 0.01};
    out.control.wheel_gains.ki = {0.0, 0.0, 0.0};
    out.control.wheel_gains.integral_limit_nm = {0.0, 0.0, 0.0};
    out.control.wheel_gains.max_dt_us = kDtUs;
    out.control.body_gains.angle_gain_s_inv = {1.0, 1.0, 1.0};
    out.control.body_gains.rate_gain_nm_s = {0.06, 0.06, 0.06};
    out.control.body_gains.max_rate_rad_s = {1.0, 1.0, 1.0};
    out.control.body_gains.attitude_max_age_us = 20'000;
    out.control.max_step_us = kDtUs;
    out.control.reference_timeout_us = 100'000;
    out.max_step_us = kDtUs;
    out.stable_dwell_us = 2'000'000;
    out.stable_error_rad = kTestPi / 180.0;
    out.stable_rate_rad_s = (2.0 * kTestPi / 180.0) / 60.0;
    out.recovery_enabled = recovery;
    out.recovery_error_axis_min_rad = 30.0 * kTestPi / 180.0;
    out.recovery_rate_axis_min_rad_s = 0.3;
    out.recovery_trigger_dwell_us = 500'000;
    out.motor_safety.limits_verified = true;  // synthetic fixture only
    out.motor_safety.motor_temperature_sensor_verified = true;
    out.motor_safety.diagnostics_max_age_us = 20'000;
    out.motor_safety.max_abs_q_current_a = {100.0, 100.0, 100.0};
    out.motor_safety.max_board_temperature_c = {100.0, 100.0, 100.0};
    out.motor_safety.max_motor_temperature_c = {150.0, 150.0, 150.0};
    out.output_profile_verified = true;  // simulated actuator seam only
    return out;
}

PidConfiguration balanced_preset() {
    PidConfiguration out;
    std::strcpy(out.name, "BALANCED");
    out.kp_nm_rad = 0.08;
    out.ki_nm_per_rad_s = 0.0;
    out.kd_nm_s_rad = 0.06;
    out.max_torque_nm = 0.01;
    out.max_reference_rate_deg_s = 30.0;
    out.max_wheel_rad_s = 40.0;
    return out;
}

StabilizationRequest start_request(const char* preset_name = "BALANCED") {
    StabilizationRequest out;
    out.intent = StabilizationIntent::Start;
    out.face = StabilizationFace::PosX;
    out.origin_axis = StabilizationOriginAxis::PosOx;
    std::strncpy(out.pid_preset, preset_name, sizeof(out.pid_preset) - 1);
    return out;
}

struct Model {
    Quaternion attitude = Quaternion::identity();
    Vector3 rate{};
    Vector3 wheel_relative_rate{};
    Vector3 body_inertia{ kBodyInertia, kBodyInertia, kBodyInertia };
    Vector3 wheel_inertia{ kWheelInertia, kWheelInertia, kWheelInertia };
    Vector3 motor_torque_actual{};
    Vector3 external_body_torque_nm{};
    bool include_wheel_gyroscopic_coupling = false;
    std::uint64_t disturbance_start_us = 0;
    std::uint64_t disturbance_end_us = 0;
    double actuator_time_constant_s = 0.0;
    bool include_rigid_body_coupling = false;
    std::uint64_t sensor_delay_us = 0;
    double attitude_noise_rad = 0.0;
    Vector3 attitude_sensor_bias_rad{};
    double rate_noise_rad_s = 0.0;
    bool scheduler_jitter = false;
    std::uint64_t step_dt_us = kDtUs;
    std::uint64_t step_index = 0;
    Quaternion delayed_attitude = Quaternion::identity();
    Vector3 delayed_rate{};
    std::uint64_t delayed_timestamp_us = 0;
    std::uint32_t fault_mask = 0;
    bool faults_known = true;
    std::uint64_t extra_feedback_age_us = 0;
    bool force_timing_overrun = false;
    std::uint64_t now_us = 0;
};

Attitude3DEstimate estimate(const Model& model) {
    Attitude3DEstimate out;
    const bool use_previous = model.sensor_delay_us > kDtUs;
    const auto sample_time = model.now_us >= model.sensor_delay_us
        ? model.now_us - model.sensor_delay_us : 0;
    out.meta = {sample_time, ClockDomain::Simulation, DataSource::Simulated,
                SampleValidity::Valid, 7};
    const auto measured_attitude = use_previous ? model.delayed_attitude : model.attitude;
    const auto measured_rate = use_previous ? model.delayed_rate : model.rate;
    const double phase = static_cast<double>(sample_time % 100'000) /
                         100'000.0 * 2.0 * kTestPi;
    const Vector3 attitude_noise{
        model.attitude_noise_rad * std::sin(phase),
        model.attitude_noise_rad * std::sin(phase + 2.0 * kTestPi / 3.0),
        model.attitude_noise_rad * std::sin(phase + 4.0 * kTestPi / 3.0)};
    const auto sensor_error = add(model.attitude_sensor_bias_rad, attitude_noise);
    const auto noisy_attitude = multiply(
        measured_attitude, quaternion_from_rotation_vector(sensor_error));
    Quaternion normalized_attitude{};
    if (!try_normalize(noisy_attitude, normalized_attitude)) std::abort();
    out.body_to_world = normalized_attitude;
    out.body_rate_rad_s = {
        measured_rate.x + model.rate_noise_rad_s * std::sin(phase),
        measured_rate.y + model.rate_noise_rad_s * std::sin(phase + 2.0 * kTestPi / 3.0),
        measured_rate.z + model.rate_noise_rad_s * std::sin(phase + 4.0 * kTestPi / 3.0)};
    return out;
}

MotorFeedback feedback(const Model& model) {
    MotorFeedback out;
    const auto nominal_sample_time = model.now_us >= model.step_dt_us
        ? model.now_us - model.step_dt_us : 0;
    const auto sample_time = nominal_sample_time >= model.extra_feedback_age_us
        ? nominal_sample_time - model.extra_feedback_age_us : 0;
    out.speeds.meta = {sample_time, ClockDomain::Simulation, DataSource::Simulated,
                       SampleValidity::Valid, 7};
    out.speeds.relative_rad_s = {model.wheel_relative_rate.x,
                                 model.wheel_relative_rate.y,
                                 model.wheel_relative_rate.z};
    out.diagnostics.meta = {sample_time, ClockDomain::Simulation, DataSource::Simulated,
                            SampleValidity::Valid, 7};
    out.diagnostics.sample_timestamp_us.fill(sample_time);
    out.diagnostics.sample_valid.fill(true);
    out.diagnostics.valid_fields.fill(static_cast<std::uint8_t>(
        kMotorDiagQCurrentValid | kMotorDiagBoardTemperatureValid |
        kMotorDiagMotorTemperatureValid));
    out.diagnostics.board_temperature_c.fill(25.0);
    out.diagnostics.motor_temperature_c.fill(30.0);
    out.faults_known = model.faults_known;
    out.fault_mask = model.fault_mask;
    return out;
}

void advance(Model& model, const AppliedActuation& applied) {
    Vector3 alpha{};
    Vector3 relative_accel{};
    for (int axis = 0; axis < 3; ++axis) {
        const double command = applied.motor_torque_nm[axis];
        const double previous = component(model.motor_torque_actual, axis);
        const double dt = static_cast<double>(model.step_dt_us) / 1'000'000.0;
        const double lag_fraction = model.actuator_time_constant_s <= 0.0
            ? 1.0 : dt / (model.actuator_time_constant_s + dt);
        const double wheel_torque = previous + lag_fraction * (command - previous);
        set_component(model.motor_torque_actual, axis, wheel_torque);
        const double body_accel = -wheel_torque / component(model.body_inertia, axis);
        set_component(alpha, axis, body_accel);
        // Absolute rotor acceleration is torque / J; subtract body acceleration
        // to retain wheel speed relative to the body.
        set_component(relative_accel, axis,
                      wheel_torque / component(model.wheel_inertia, axis) - body_accel);
    }
    if (model.now_us >= model.disturbance_start_us &&
        model.now_us < model.disturbance_end_us) {
        for (int axis = 0; axis < 3; ++axis) {
            set_component(alpha, axis,
                          component(alpha, axis) +
                              component(model.external_body_torque_nm, axis) /
                                  component(model.body_inertia, axis));
        }
    }
    if (model.include_rigid_body_coupling) {
        const auto ix = model.body_inertia.x;
        const auto iy = model.body_inertia.y;
        const auto iz = model.body_inertia.z;
        const auto wx = model.rate.x;
        const auto wy = model.rate.y;
        const auto wz = model.rate.z;
        set_component(alpha, 0, component(alpha, 0) - (iz - iy) * wy * wz / ix);
        set_component(alpha, 1, component(alpha, 1) - (ix - iz) * wz * wx / iy);
        set_component(alpha, 2, component(alpha, 2) - (iy - ix) * wx * wy / iz);
    }
    if (model.include_wheel_gyroscopic_coupling) {
        // The spinning wheel momentum contributes an additional body-frame
        // gyroscopic reaction: -omega x H_w / I_body. H_w uses the absolute
        // rotor rate along each wheel axis: wheel-relative rate plus the
        // matching body-rate component. Wheel axes are orthogonal in this
        // synthetic fixture and J is the axial spin inertia only.
        const Vector3 wheel_momentum{
            model.wheel_inertia.x * (model.wheel_relative_rate.x + model.rate.x),
            model.wheel_inertia.y * (model.wheel_relative_rate.y + model.rate.y),
            model.wheel_inertia.z * (model.wheel_relative_rate.z + model.rate.z)};
        const Vector3 wheel_gyro = cross(model.rate, wheel_momentum);
        for (int axis = 0; axis < 3; ++axis) {
            set_component(alpha, axis,
                          component(alpha, axis) - component(wheel_gyro, axis) /
                              component(model.body_inertia, axis));
        }
    }
    const double dt = static_cast<double>(model.step_dt_us) / 1'000'000.0;
    model.delayed_attitude = model.attitude;
    model.delayed_rate = model.rate;
    model.delayed_timestamp_us = model.now_us >= model.step_dt_us
        ? model.now_us - model.step_dt_us : 0;
    const Vector3 midpoint_rate = add(model.rate, scale(alpha, 0.5 * dt));
    Quaternion next{};
    if (!try_normalize(multiply(model.attitude,
            quaternion_from_rotation_vector(scale(midpoint_rate, dt))), next))
        std::abort();
    model.attitude = next;
    model.rate = add(model.rate, scale(alpha, dt));
    model.wheel_relative_rate = add(model.wheel_relative_rate,
                                    scale(relative_accel, dt));
}

bool start(LocalAttitudeStabilizer& controller, Model& model,
           const PidConfiguration& preset = balanced_preset()) {
    StabilizationReadiness readiness;
    readiness.calibration_applied = true;
    readiness.attitude_valid = true;
    readiness.attitude_age_us = 0;
    readiness.max_attitude_age_us = 20'000;
    readiness.wheel_feedback_valid = true;
    readiness.actuator_profile_verified = true;
    readiness.requested_preset_active = true;
    model.delayed_attitude = model.attitude;
    model.delayed_rate = model.rate;
    model.delayed_timestamp_us = model.now_us;
    return controller.start(start_request(preset.name), readiness, preset,
                            estimate(model), feedback(model), model.now_us) ==
           StabilizationRequestError::None;
}

struct DisturbanceResult {
    std::uint64_t stable_us = 0;
    double peak_torque_nm = 0.0;
    double peak_wheel_rate_rad_s = 0.0;
    StabilizationExecutionState final_state = StabilizationExecutionState::Idle;
};

LocalAttitudeStabilizerTick step(LocalAttitudeStabilizer& controller, Model& model);

DisturbanceResult run_coupled_disturbance(const PidConfiguration& preset,
                                          double scale_nm,
                                          std::uint64_t duration_us) {
    Model model;
    model.attitude = quaternion_from_rotation_vector({0.35, 0.65, -0.25});
    model.rate = {0.4, -0.3, 0.35};
    model.body_inertia = {0.015, 0.020, 0.025};
    model.wheel_inertia = {0.00075, 0.001, 0.00125};
    model.actuator_time_constant_s = 0.010;
    model.include_rigid_body_coupling = true;
    model.include_wheel_gyroscopic_coupling = true;
    model.external_body_torque_nm = {0.002 * scale_nm, -0.0015 * scale_nm,
                                     0.001 * scale_nm};
    model.disturbance_start_us = 1'000'000;
    model.disturbance_end_us = model.disturbance_start_us + duration_us;
    LocalAttitudeStabilizer controller(make_config(false));
    if (!start(controller, model, preset)) return {};

    DisturbanceResult result;
    for (int i = 0; i < 2'000; ++i) {
        const auto tick = step(controller, model);
        result.final_state = tick.status.state;
        if (tick.stop_all || tick.applied.state != ActuatorState::Enabled) break;
        for (const double torque : tick.applied.motor_torque_nm)
            result.peak_torque_nm = std::max(result.peak_torque_nm, std::abs(torque));
        result.peak_wheel_rate_rad_s = std::max(
            result.peak_wheel_rate_rad_s, max_abs_wheel_rate(model.wheel_relative_rate));
        if (tick.status.state == StabilizationExecutionState::Stabilized) {
            result.stable_us = model.now_us;
            break;
        }
    }
    return result;
}

DisturbanceResult run_nominal_45deg(const PidConfiguration& preset) {
    Model model;
    model.attitude = quaternion_from_rotation_vector({0.0, kTestPi / 4.0, 0.0});
    LocalAttitudeStabilizer controller(make_config(false));
    if (!start(controller, model, preset)) return {};
    DisturbanceResult result;
    for (int i = 0; i < 1'000; ++i) {
        const auto tick = step(controller, model);
        result.final_state = tick.status.state;
        if (tick.stop_all || tick.applied.state != ActuatorState::Enabled) break;
        for (const double torque : tick.applied.motor_torque_nm)
            result.peak_torque_nm = std::max(result.peak_torque_nm, std::abs(torque));
        result.peak_wheel_rate_rad_s = std::max(
            result.peak_wheel_rate_rad_s, max_abs_wheel_rate(model.wheel_relative_rate));
        if (tick.status.state == StabilizationExecutionState::Stabilized) {
            result.stable_us = model.now_us;
            break;
        }
    }
    return result;
}

LocalAttitudeStabilizerTick step(LocalAttitudeStabilizer& controller, Model& model) {
    if (model.force_timing_overrun) {
        model.step_dt_us = kDtUs + 1'000;
        model.force_timing_overrun = false;
    } else if (model.scheduler_jitter) {
        constexpr std::uint64_t dt_pattern[] = {8'000, 10'000, 9'000, 7'000, 10'000, 9'000};
        model.step_dt_us = dt_pattern[model.step_index %
            (sizeof(dt_pattern) / sizeof(dt_pattern[0]))];
    } else {
        model.step_dt_us = kDtUs;
    }
    ++model.step_index;
    model.now_us += model.step_dt_us;
    auto tick = controller.step(estimate(model), feedback(model), model.now_us,
                                model.step_dt_us);
    if (tick.stop_all || tick.applied.state != ActuatorState::Enabled) return tick;
    for (const double torque : tick.applied.motor_torque_nm) {
        if (std::abs(torque) > kUserTorqueCeilingNm + 1e-12) return tick;
    }
    advance(model, tick.applied);
    return tick;
}

}  // namespace

int main() {
    int failures = 0;
    auto check = [&](bool condition, const char* message) {
        if (!condition) {
            std::fprintf(stderr, "failed: %s\n", message);
            ++failures;
        }
    };

    // Candidate acceptance: a 45-degree initial error reaches and holds within
    // one degree and the Level-2 drift-derived rate band.
    Model step_model;
    step_model.attitude = quaternion_from_rotation_vector({0.0, kTestPi / 4.0, 0.0});
    LocalAttitudeStabilizer step_controller(make_config(false));
    check(start(step_controller, step_model), "45-degree +Ox candidate starts");
    std::uint64_t stabilized_us = 0;
    std::uint64_t first_1deg_us = 0;
    std::uint64_t first_error_rate_band_us = 0;
    double peak_error_rad = 0.0;
    for (int i = 0; i < 1'000; ++i) {
        const auto tick = step(step_controller, step_model);
        if (tick.stop_all || tick.applied.state != ActuatorState::Enabled) break;
        const double error = rotation_angle_between(step_model.attitude,
                                                     step_controller.target());
        peak_error_rad = std::max(peak_error_rad, error);
        if (!first_1deg_us && error <= kTestPi / 180.0)
            first_1deg_us = step_model.now_us;
        if (!first_error_rate_band_us && error <= kTestPi / 180.0 &&
            norm(step_model.rate) <= (2.0 * kTestPi / 180.0) / 60.0)
            first_error_rate_band_us = step_model.now_us;
        if (tick.status.state == StabilizationExecutionState::Stabilized) {
            stabilized_us = step_model.now_us;
            break;
        }
    }
    const double final_error_deg = rotation_angle_between(
        step_model.attitude, step_controller.target()) * 180.0 / kTestPi;
    const double final_rate_deg_s = norm(step_model.rate) * 180.0 / kTestPi;
    const bool four_second_candidate_met = stabilized_us != 0 &&
                                            stabilized_us <= 4'000'000;
    std::printf("case=45deg_y_step first_1deg_s=%.3f first_error_rate_band_s=%.3f "
                "stable_time_including_dwell_s=%.3f "
                "candidate_4s=%s final_error_deg=%.4f final_rate_deg_s=%.6f "
                "peak_error_deg=%.3f\n",
                first_1deg_us / 1e6, first_error_rate_band_us / 1e6,
                stabilized_us / 1e6,
                four_second_candidate_met ? "PASS" : "FAIL",
                final_error_deg, final_rate_deg_s,
                peak_error_rad * 180.0 / kTestPi);
    check(stabilized_us != 0, "45-degree candidate meets error/rate bands and dwell");
    check(stabilized_us <= 20'000'000,
          "45-degree model scenario reaches stable dwell within the simulation horizon");
    check(final_error_deg <= 1.0 + 1e-9, "45-degree candidate ends within one degree");

    // This is a separate simulation-only candidate. Keep the existing
    // BALANCED preset unchanged: it misses the operator's 4-second project
    // criterion in this idealized fixture. This candidate uses the full
    // operator-approved simulation torque ceiling and requires later
    // parameter-range/actuator-lag evidence before any hardware consideration.
    PidConfiguration fast_candidate = balanced_preset();
    std::strcpy(fast_candidate.name, "MODEL_4S");
    fast_candidate.kp_nm_rad = 0.80;
    fast_candidate.kd_nm_s_rad = 0.25;
    fast_candidate.max_torque_nm = kUserTorqueCeilingNm;
    fast_candidate.max_reference_rate_deg_s = 90.0;
    Model candidate_model;
    candidate_model.attitude = quaternion_from_rotation_vector({0.0, kTestPi / 4.0, 0.0});
    LocalAttitudeStabilizer candidate_controller(make_config(false));
    check(start(candidate_controller, candidate_model, fast_candidate),
          "simulation-only MODEL_4S candidate starts");
    std::uint64_t candidate_stabilized_us = 0;
    double candidate_peak_torque_nm = 0.0;
    double candidate_peak_wheel_rate_rad_s = 0.0;
    for (int i = 0; i < 400; ++i) {
        const auto tick = step(candidate_controller, candidate_model);
        if (tick.stop_all || tick.applied.state != ActuatorState::Enabled) break;
        for (const double torque : tick.applied.motor_torque_nm) {
            candidate_peak_torque_nm = std::max(candidate_peak_torque_nm,
                                                std::abs(torque));
        }
        candidate_peak_wheel_rate_rad_s = std::max(
            candidate_peak_wheel_rate_rad_s,
            max_abs_wheel_rate(candidate_model.wheel_relative_rate));
        if (tick.status.state == StabilizationExecutionState::Stabilized) {
            candidate_stabilized_us = candidate_model.now_us;
            break;
        }
    }
    const double candidate_error_deg = rotation_angle_between(
        candidate_model.attitude, candidate_controller.target()) * 180.0 / kTestPi;
    const double candidate_rate_deg_s = norm(candidate_model.rate) * 180.0 / kTestPi;
    std::printf("case=MODEL_4S_simulation_only stable_time_s=%.3f peak_torque_nm=%.4f "
                "peak_wheel_rate_rad_s=%.3f final_error_deg=%.4f "
                "final_rate_deg_s=%.6f\n",
                candidate_stabilized_us / 1e6, candidate_peak_torque_nm,
                candidate_peak_wheel_rate_rad_s, candidate_error_deg,
                candidate_rate_deg_s);
    check(candidate_stabilized_us != 0 && candidate_stabilized_us <= 4'000'000,
          "MODEL_4S candidate meets the full four-second alignment, rate and dwell criterion");
    check(candidate_error_deg <= 1.0 + 1e-9,
          "MODEL_4S candidate ends inside the one-degree alignment band");
    check(candidate_rate_deg_s <= (2.0 / 60.0) + 1e-9,
          "MODEL_4S candidate ends inside the two-degrees-per-minute rate band");
    check(candidate_peak_torque_nm <= kUserTorqueCeilingNm + 1e-12,
          "MODEL_4S candidate stays within the approved torque ceiling");
    check(candidate_peak_wheel_rate_rad_s <= 40.0 + 1e-9,
          "MODEL_4S candidate stays within the simulated wheel-rate guard");

    // Search a narrow set of torque-domain gains and reference-rate limits
    // against the same combined lag/heavier-inertia scenario to locate whether
    // the 4-second miss is controller tuning or an actuator/plant limitation.
    struct GainTrial { double kp; double kd; double max_rate; };
    constexpr GainTrial gain_trials[] = {
        {0.90, 0.25, 40.0}, {0.90, 0.25, 50.0}, {0.90, 0.25, 60.0},
        {0.90, 0.28, 40.0}, {0.90, 0.28, 50.0}, {0.90, 0.28, 60.0},
    };
    for (const auto& gain_trial : gain_trials) {
        PidConfiguration trial_preset = fast_candidate;
        trial_preset.kp_nm_rad = gain_trial.kp;
        trial_preset.kd_nm_s_rad = gain_trial.kd;
        trial_preset.max_reference_rate_deg_s = gain_trial.max_rate;
        Model trial;
        trial.attitude = quaternion_from_rotation_vector({0.0, kTestPi / 4.0, 0.0});
        trial.body_inertia = {kBodyInertia * 1.25, kBodyInertia * 1.25,
                              kBodyInertia * 1.25};
        trial.wheel_inertia = {kWheelInertia * 1.25, kWheelInertia * 1.25,
                               kWheelInertia * 1.25};
        trial.actuator_time_constant_s = 0.020;
        LocalAttitudeStabilizer trial_controller(make_config(false));
        check(start(trial_controller, trial, trial_preset),
              "gain exploration starts");
        std::uint64_t trial_stable_us = 0;
        for (int i = 0; i < 1'000; ++i) {
            const auto tick = step(trial_controller, trial);
            if (tick.stop_all || tick.applied.state != ActuatorState::Enabled) break;
            if (tick.status.state == StabilizationExecutionState::Stabilized) {
                trial_stable_us = trial.now_us;
                break;
            }
        }
        std::printf("case=gain_search_body125_wheel125_lag20 kp=%.2f kd=%.2f "
                    "ref_rate=%.0f stable_time_s=%.3f pass_4s=%s\n",
                    gain_trial.kp, gain_trial.kd, gain_trial.max_rate,
                    trial_stable_us / 1e6,
                    trial_stable_us && trial_stable_us <= 4'000'000 ? "PASS" : "FAIL");
    }

    // Illustrative robustness sweep only. These variations are not asserted as
    // physical bounds because the assembled plant has not been measured. Each
    // case keeps the compiled controller and changes only plant inertia/lag.
    struct PlantCase { const char* name; double body_scale; double wheel_scale; double lag_s; };
    constexpr PlantCase plant_cases[] = {
        {"body_plus25pct", 1.25, 1.0, 0.0},
        {"body_minus25pct", 0.75, 1.0, 0.0},
        {"wheel_plus25pct", 1.0, 1.25, 0.0},
        {"wheel_minus25pct", 1.0, 0.75, 0.0},
        {"actuator_lag_10ms", 1.0, 1.0, 0.010},
        {"actuator_lag_20ms", 1.0, 1.0, 0.020},
        {"combined_slow_plant", 1.25, 1.25, 0.020},
    };
    for (const auto& plant_case : plant_cases) {
        Model varied;
        varied.attitude = quaternion_from_rotation_vector({0.0, kTestPi / 4.0, 0.0});
        varied.body_inertia = {kBodyInertia * plant_case.body_scale,
                               kBodyInertia * plant_case.body_scale,
                               kBodyInertia * plant_case.body_scale};
        varied.wheel_inertia = {kWheelInertia * plant_case.wheel_scale,
                                kWheelInertia * plant_case.wheel_scale,
                                kWheelInertia * plant_case.wheel_scale};
        varied.actuator_time_constant_s = plant_case.lag_s;
        LocalAttitudeStabilizer varied_controller(make_config(false));
        check(start(varied_controller, varied, fast_candidate),
              "robustness scenario starts with MODEL_4S");
        std::uint64_t varied_stable_us = 0;
        double varied_peak_torque_nm = 0.0;
        double varied_peak_wheel_rate_rad_s = 0.0;
        for (int i = 0; i < 1'000; ++i) {
            const auto tick = step(varied_controller, varied);
            if (tick.stop_all || tick.applied.state != ActuatorState::Enabled) break;
            for (const double torque : tick.applied.motor_torque_nm)
                varied_peak_torque_nm = std::max(varied_peak_torque_nm, std::abs(torque));
            varied_peak_wheel_rate_rad_s = std::max(varied_peak_wheel_rate_rad_s,
                max_abs_wheel_rate(varied.wheel_relative_rate));
            if (tick.status.state == StabilizationExecutionState::Stabilized) {
                varied_stable_us = varied.now_us;
                break;
            }
        }
        const double varied_error_deg = rotation_angle_between(
            varied.attitude, varied_controller.target()) * 180.0 / kTestPi;
        const double varied_rate_deg_s = norm(varied.rate) * 180.0 / kTestPi;
        const bool passed_4s = varied_stable_us != 0 && varied_stable_us <= 4'000'000;
        std::printf("case=MODEL_4S_robustness_%s stable_time_s=%.3f pass_4s=%s "
                    "peak_torque_nm=%.4f peak_wheel_rate_rad_s=%.3f "
                    "final_error_deg=%.4f final_rate_deg_s=%.6f\n",
                    plant_case.name, varied_stable_us / 1e6,
                    passed_4s ? "PASS" : "FAIL", varied_peak_torque_nm,
                    varied_peak_wheel_rate_rad_s, varied_error_deg, varied_rate_deg_s);
        check(varied_stable_us != 0,
              "MODEL_4S reaches hold in each illustrative plant variation");
        check(varied_peak_torque_nm <= kUserTorqueCeilingNm + 1e-12,
              "robustness scenario stays within the simulation torque ceiling");
        check(varied_peak_wheel_rate_rad_s <= 40.0 + 1e-9,
              "robustness scenario stays within the simulated wheel-rate guard");
    }

    // Enumerate all 64 corners of an illustrative per-axis uncertainty box:
    // body and wheel inertias vary independently by +/-25% on X/Y/Z, with a
    // 20 ms actuator time constant, rigid-body and wheel-spin coupling, and a
    // simultaneous bounded disturbance. This is a deterministic corner sweep,
    // not a probability distribution or identified physical envelope.
    std::uint32_t corner_cases_under_4s = 0;
    std::uint32_t corner_cases_held = 0;
    std::uint32_t corner_cases_faulted = 0;
    std::uint32_t worst_corner = 0;
    double worst_corner_time_s = 0.0;
    double corner_max_torque_nm = 0.0;
    double corner_max_wheel_rate_rad_s = 0.0;
    for (std::uint32_t corner = 0; corner < 64; ++corner) {
        Model varied;
        varied.attitude = quaternion_from_rotation_vector({0.35, 0.65, -0.25});
        varied.rate = {0.4, -0.3, 0.35};
        for (std::uint32_t axis = 0; axis < 3; ++axis) {
            const double body_scale = (corner & (1U << axis)) ? 1.25 : 0.75;
            const double wheel_scale = (corner & (1U << (axis + 3U))) ? 1.25 : 0.75;
            set_component(varied.body_inertia, static_cast<int>(axis),
                          kBodyInertia * body_scale);
            set_component(varied.wheel_inertia, static_cast<int>(axis),
                          kWheelInertia * wheel_scale);
        }
        varied.actuator_time_constant_s = 0.020;
        varied.include_rigid_body_coupling = true;
        varied.include_wheel_gyroscopic_coupling = true;
        varied.external_body_torque_nm = {0.002, -0.0015, 0.001};
        varied.disturbance_start_us = 1'000'000;
        varied.disturbance_end_us = 1'300'000;

        LocalAttitudeStabilizer corner_controller(make_config(false));
        check(start(corner_controller, varied, fast_candidate),
              "anisotropic uncertainty corner starts with MODEL_4S");
        std::uint64_t stable_us = 0;
        bool faulted = false;
        for (int tick_index = 0; tick_index < 3'000; ++tick_index) {
            const auto tick = step(corner_controller, varied);
            if (tick.stop_all || tick.applied.state != ActuatorState::Enabled) {
                faulted = true;
                break;
            }
            for (const double torque : tick.applied.motor_torque_nm)
                corner_max_torque_nm = std::max(corner_max_torque_nm, std::abs(torque));
            corner_max_wheel_rate_rad_s = std::max(corner_max_wheel_rate_rad_s,
                max_abs_wheel_rate(varied.wheel_relative_rate));
            if (tick.status.state == StabilizationExecutionState::Stabilized) {
                stable_us = varied.now_us;
                break;
            }
        }
        if (faulted) ++corner_cases_faulted;
        if (stable_us) {
            ++corner_cases_held;
            const double elapsed_s = stable_us / 1e6;
            if (elapsed_s <= 4.0) ++corner_cases_under_4s;
            if (elapsed_s > worst_corner_time_s) {
                worst_corner_time_s = elapsed_s;
                worst_corner = corner;
            }
        }
    }
    std::printf("case=MODEL_4S_anisotropic_64_corner_sweep held=%u faulted=%u "
                "pass_4s=%u worst_corner=%u worst_time_s=%.3f "
                "peak_torque_nm=%.4f peak_wheel_rate_rad_s=%.3f "
                "body_and_wheel_inertia_each_axis_pm25pct_lag_ms=20\n",
                corner_cases_held, corner_cases_faulted, corner_cases_under_4s,
                worst_corner, worst_corner_time_s, corner_max_torque_nm,
                corner_max_wheel_rate_rad_s);
    check(corner_max_torque_nm <= kUserTorqueCeilingNm + 1e-12,
          "anisotropic uncertainty sweep respects the simulated torque command ceiling");

    auto run_uncertainty_corner = [](std::uint32_t corner,
                                     const PidConfiguration& trial_preset) {
        Model varied;
        varied.attitude = quaternion_from_rotation_vector({0.35, 0.65, -0.25});
        varied.rate = {0.4, -0.3, 0.35};
        for (std::uint32_t axis = 0; axis < 3; ++axis) {
            const double body_scale = (corner & (1U << axis)) ? 1.25 : 0.75;
            const double wheel_scale = (corner & (1U << (axis + 3U))) ? 1.25 : 0.75;
            set_component(varied.body_inertia, static_cast<int>(axis),
                          kBodyInertia * body_scale);
            set_component(varied.wheel_inertia, static_cast<int>(axis),
                          kWheelInertia * wheel_scale);
        }
        varied.actuator_time_constant_s = 0.020;
        varied.include_rigid_body_coupling = true;
        varied.include_wheel_gyroscopic_coupling = true;
        varied.external_body_torque_nm = {0.002, -0.0015, 0.001};
        varied.disturbance_start_us = 1'000'000;
        varied.disturbance_end_us = 1'300'000;
        LocalAttitudeStabilizer controller(make_config(false));
        DisturbanceResult result;
        if (!start(controller, varied, trial_preset)) {
            result.final_state = StabilizationExecutionState::Rejected;
            return result;
        }
        for (int tick_index = 0; tick_index < 3'000; ++tick_index) {
            const auto tick = step(controller, varied);
            result.final_state = tick.status.state;
            if (tick.stop_all || tick.applied.state != ActuatorState::Enabled) break;
            for (const double torque : tick.applied.motor_torque_nm)
                result.peak_torque_nm = std::max(result.peak_torque_nm,
                                                  std::abs(torque));
            result.peak_wheel_rate_rad_s = std::max(result.peak_wheel_rate_rad_s,
                max_abs_wheel_rate(varied.wheel_relative_rate));
            if (tick.status.state == StabilizationExecutionState::Stabilized) {
                result.stable_us = varied.now_us;
                break;
            }
        }
        return result;
    };

    // Expanded minimax grid asks whether tuning can recover the four-second
    // requirement across the full deterministic corner set. The range is
    // exploratory and its winner remains a simulation candidate only.
    constexpr double corner_kp_values[] = {0.40, 0.60, 0.80, 1.00, 1.20, 1.60, 2.00};
    constexpr double corner_kd_values[] = {0.05, 0.10, 0.15, 0.20, 0.25, 0.30, 0.40, 0.50};
    constexpr double corner_reference_rates[] = {30.0, 45.0, 60.0, 75.0, 90.0, 120.0};
    double best_corner_worst_s = 1e9;
    double best_corner_kp = 0.0;
    double best_corner_kd = 0.0;
    double best_corner_reference_rate = 0.0;
    std::uint32_t corner_grid_full_passes = 0;
    std::uint32_t corner_grid_complete_candidates = 0;
    for (const double kp : corner_kp_values) {
        for (const double kd : corner_kd_values) {
            for (const double reference_rate : corner_reference_rates) {
                PidConfiguration trial = fast_candidate;
                trial.kp_nm_rad = kp;
                trial.kd_nm_s_rad = kd;
                trial.max_reference_rate_deg_s = reference_rate;
                double worst_s = 0.0;
                double peak_torque = 0.0;
                double peak_wheel_rate = 0.0;
                bool complete = true;
                for (std::uint32_t corner = 0; corner < 64; ++corner) {
                    const auto result = run_uncertainty_corner(corner, trial);
                    if (!result.stable_us ||
                        result.final_state != StabilizationExecutionState::Stabilized) {
                        complete = false;
                        break;
                    }
                    worst_s = std::max(worst_s, result.stable_us / 1e6);
                    peak_torque = std::max(peak_torque, result.peak_torque_nm);
                    peak_wheel_rate = std::max(peak_wheel_rate,
                                               result.peak_wheel_rate_rad_s);
                }
                if (!complete || peak_torque > kUserTorqueCeilingNm + 1e-12 ||
                    peak_wheel_rate > 40.0 + 1e-9) continue;
                ++corner_grid_complete_candidates;
                if (worst_s <= 4.0) ++corner_grid_full_passes;
                if (worst_s < best_corner_worst_s) {
                    best_corner_worst_s = worst_s;
                    best_corner_kp = kp;
                    best_corner_kd = kd;
                    best_corner_reference_rate = reference_rate;
                }
            }
        }
    }
    std::printf("case=MODEL_4S_64_corner_gain_grid complete=%u pass_all_4s=%u "
                "best_kp=%.2f best_kd=%.2f best_reference_rate_deg_s=%.0f "
                "best_worst_case_s=%.3f candidates=336\n",
                corner_grid_complete_candidates, corner_grid_full_passes,
                best_corner_kp, best_corner_kd, best_corner_reference_rate,
                best_corner_worst_s);

    // Characterize steady pointing bias under a constant synthetic external
    // torque. Ki is deliberately zero because the persisted PID-to-attitude
    // mapping is PD-only; this is sensitivity evidence, not justification to
    // add integral action without a measured Cube disturbance.
    for (const double bias_nm : {0.0, 0.001, 0.005, 0.010, 0.020}) {
        Model biased_plant;
        biased_plant.attitude = quaternion_from_rotation_vector({0.0, kTestPi / 4.0, 0.0});
        biased_plant.include_rigid_body_coupling = true;
        biased_plant.include_wheel_gyroscopic_coupling = true;
        biased_plant.external_body_torque_nm = {bias_nm, -0.75 * bias_nm,
                                                0.50 * bias_nm};
        biased_plant.disturbance_start_us = 0;
        biased_plant.disturbance_end_us = 31'000'000;
        LocalAttitudeStabilizer biased_controller(make_config(false));
        check(start(biased_controller, biased_plant, fast_candidate),
              "constant-bias sensitivity case starts with simulation-only PD preset");
        std::uint64_t stable_us = 0;
        double peak_torque_nm = 0.0;
        double peak_wheel_rate_rad_s = 0.0;
        for (int tick_index = 0; tick_index < 3'000; ++tick_index) {
            const auto tick = step(biased_controller, biased_plant);
            if (tick.stop_all || tick.applied.state != ActuatorState::Enabled) break;
            for (const double torque : tick.applied.motor_torque_nm)
                peak_torque_nm = std::max(peak_torque_nm, std::abs(torque));
            peak_wheel_rate_rad_s = std::max(peak_wheel_rate_rad_s,
                max_abs_wheel_rate(biased_plant.wheel_relative_rate));
            if (tick.status.state == StabilizationExecutionState::Stabilized) {
                if (!stable_us) stable_us = biased_plant.now_us;
                // Continue running so a constant disturbance is measured at
                // the end of the 30-second window, not at first STABILIZED.
            }
        }
        const double true_error_deg = rotation_angle_between(
            biased_plant.attitude, biased_controller.target()) * 180.0 / kTestPi;
        const double true_rate_deg_s = norm(biased_plant.rate) * 180.0 / kTestPi;
        const auto final_state = biased_controller.status().state;
        std::printf("case=MODEL_4S_constant_bias_torque_nm=%.3f "
                    "first_stable_s=%.3f final_state=%u true_error_deg=%.4f "
                    "true_rate_deg_s=%.6f peak_command_nm=%.4f "
                    "peak_wheel_rate_rad_s=%.3f ki=0\n",
                    bias_nm, stable_us / 1e6, static_cast<unsigned>(final_state),
                    true_error_deg, true_rate_deg_s, peak_torque_nm,
                    peak_wheel_rate_rad_s);
        check(peak_torque_nm <= kUserTorqueCeilingNm + 1e-12,
              "constant-bias PD sensitivity stays within the simulated torque ceiling");
        if (bias_nm <= 0.001) {
            check(final_state == StabilizationExecutionState::Stabilized &&
                      true_error_deg <= 1.0 && true_rate_deg_s <= 2.0 / 60.0,
                  "zero and low constant-bias cases retain the agreed simulated hold bands");
        } else {
            check(final_state != StabilizationExecutionState::Stabilized &&
                      peak_wheel_rate_rad_s >= 40.0,
                  "larger sustained bias eventually saturates wheel momentum and loses hold");
        }
    }

    // Estimator/scheduler stress: deliberately synthetic 10 ms measurement
    // age, small deterministic attitude/rate noise, and bounded 7-10 ms tick
    // variation. Values are exploratory until real estimator logs are measured.
    Model delayed_noisy_model;
    delayed_noisy_model.attitude = quaternion_from_rotation_vector({0.0, kTestPi / 4.0, 0.0});
    LocalAttitudeStabilizer delayed_noisy_controller(make_config(false));
    check(start(delayed_noisy_controller, delayed_noisy_model, fast_candidate),
          "delayed/noisy estimator scenario starts");
    delayed_noisy_model.sensor_delay_us = 10'000;
    delayed_noisy_model.attitude_noise_rad = 0.02 * kTestPi / 180.0;
    delayed_noisy_model.rate_noise_rad_s = 0.00005;
    delayed_noisy_model.scheduler_jitter = true;
    std::uint64_t delayed_noisy_stable_us = 0;
    for (int i = 0; i < 1'500; ++i) {
        const auto tick = step(delayed_noisy_controller, delayed_noisy_model);
        if (tick.stop_all || tick.applied.state != ActuatorState::Enabled) break;
        if (tick.status.state == StabilizationExecutionState::Stabilized) {
            delayed_noisy_stable_us = delayed_noisy_model.now_us;
            break;
        }
    }
    const double delayed_noisy_true_error_deg = rotation_angle_between(
        delayed_noisy_model.attitude, delayed_noisy_controller.target()) * 180.0 / kTestPi;
    const double delayed_noisy_true_rate_deg_s = norm(delayed_noisy_model.rate) * 180.0 / kTestPi;
    std::printf("case=MODEL_4S_delay10ms_noise_jitter stable_time_s=%.3f pass_4s=%s "
                "state=%u true_error_deg=%.4f true_rate_deg_s=%.6f\n",
                delayed_noisy_stable_us / 1e6,
                delayed_noisy_stable_us && delayed_noisy_stable_us <= 4'000'000 ? "PASS" : "FAIL",
                static_cast<unsigned>(delayed_noisy_controller.status().state),
                delayed_noisy_true_error_deg, delayed_noisy_true_rate_deg_s);
    check(delayed_noisy_stable_us != 0 && delayed_noisy_stable_us <= 4'000'000,
          "low-noise delayed/jittered scenario meets the four-second model criterion");
    check(delayed_noisy_controller.status().state == StabilizationExecutionState::Stabilized,
          "low-noise delayed/jittered scenario reaches STABILIZED");

    // Higher synthetic estimator noise demonstrates the limit of this preset:
    // do not declare STABILIZED while the measured rate/error stay outside the
    // configured hold band. This is not a claimed Cube noise level.
    Model high_noise_model;
    high_noise_model.attitude = quaternion_from_rotation_vector({0.0, kTestPi / 4.0, 0.0});
    LocalAttitudeStabilizer high_noise_controller(make_config(false));
    check(start(high_noise_controller, high_noise_model, fast_candidate),
          "high-noise estimator scenario starts");
    high_noise_model.sensor_delay_us = 10'000;
    high_noise_model.attitude_noise_rad = 0.10 * kTestPi / 180.0;
    high_noise_model.rate_noise_rad_s = 0.0002;
    high_noise_model.scheduler_jitter = true;
    std::uint64_t high_noise_stable_us = 0;
    for (int i = 0; i < 1'500; ++i) {
        const auto tick = step(high_noise_controller, high_noise_model);
        if (tick.stop_all || tick.applied.state != ActuatorState::Enabled) break;
        if (tick.status.state == StabilizationExecutionState::Stabilized) {
            high_noise_stable_us = high_noise_model.now_us;
            break;
        }
    }
    const double high_noise_true_rate_deg_s = norm(high_noise_model.rate) * 180.0 / kTestPi;
    std::printf("case=MODEL_4S_delay10ms_high_noise_jitter stable_time_s=%.3f "
                "state=%u true_rate_deg_s=%.6f\n",
                high_noise_stable_us / 1e6,
                static_cast<unsigned>(high_noise_controller.status().state),
                high_noise_true_rate_deg_s);
    check(high_noise_stable_us == 0 &&
              high_noise_controller.status().state == StabilizationExecutionState::Running,
          "higher estimator noise does not falsely assert STABILIZED");

    // A fixed two-degree cross-axis sensor alignment error can let the
    // estimator-referenced state become STABILIZED while the physical +X axis
    // still misses the world +Ox target. This demonstrates why calibration and
    // independent attitude truth remain acceptance requirements.
    Model biased_sensor_model;
    biased_sensor_model.attitude = quaternion_from_rotation_vector({0.0, kTestPi / 4.0, 0.0});
    biased_sensor_model.attitude_sensor_bias_rad = {0.0, 0.0, 2.0 * kTestPi / 180.0};
    LocalAttitudeStabilizer biased_sensor_controller(make_config(false));
    check(start(biased_sensor_controller, biased_sensor_model, fast_candidate),
          "biased sensor alignment scenario starts");
    std::uint64_t biased_sensor_stable_us = 0;
    for (int i = 0; i < 2'000; ++i) {
        const auto tick = step(biased_sensor_controller, biased_sensor_model);
        if (tick.stop_all || tick.applied.state != ActuatorState::Enabled) break;
        if (tick.status.state == StabilizationExecutionState::Stabilized) {
            biased_sensor_stable_us = biased_sensor_model.now_us;
            break;
        }
    }
    const auto true_x_world = rotate(biased_sensor_model.attitude, {1.0, 0.0, 0.0});
    const double true_pointing_error_deg = std::acos(std::clamp(true_x_world.x, -1.0, 1.0)) *
                                           180.0 / kTestPi;
    std::printf("case=MODEL_4S_sensor_alignment_bias_2deg stable_time_s=%.3f "
                "true_plus_x_error_deg=%.4f\n",
                biased_sensor_stable_us / 1e6, true_pointing_error_deg);
    check(biased_sensor_stable_us != 0,
          "biased estimator can reach its own configured hold state");
    check(true_pointing_error_deg > 1.0,
          "independent truth detects physical pointing error from sensor misalignment");

    // An estimator timestamp beyond configured freshness must fail closed.
    Model stale_model;
    stale_model.attitude = quaternion_from_rotation_vector({0.0, kTestPi / 4.0, 0.0});
    LocalAttitudeStabilizer stale_controller(make_config(false));
    check(start(stale_controller, stale_model, fast_candidate),
          "stale-estimator scenario starts before injecting stale data");
    for (int i = 0; i < 3; ++i) {
        const auto fresh_tick = step(stale_controller, stale_model);
        check(!fresh_tick.stop_all && fresh_tick.applied.state == ActuatorState::Enabled,
              "fresh estimator samples remain accepted before stale injection");
    }
    stale_model.sensor_delay_us = 30'000;
    const auto stale_tick = step(stale_controller, stale_model);
    check(stale_tick.stop_all && stale_tick.status.state == StabilizationExecutionState::Fault,
          "stale estimator data beyond the 20 ms limit requests fail-closed stop");

    // Stale wheel telemetry and a scheduler overrun must also fail the run
    // closed; neither path should leave the last three-axis torque request live.
    Model stale_feedback_model;
    stale_feedback_model.attitude = quaternion_from_rotation_vector({0.0, kTestPi / 4.0, 0.0});
    LocalAttitudeStabilizer stale_feedback_controller(make_config(false));
    check(start(stale_feedback_controller, stale_feedback_model, fast_candidate),
          "stale wheel-feedback scenario starts");
    bool fresh_feedback_ok = true;
    for (int i = 0; i < 3; ++i) {
        const auto fresh_feedback_tick = step(stale_feedback_controller, stale_feedback_model);
        fresh_feedback_ok = fresh_feedback_ok && !fresh_feedback_tick.stop_all;
    }
    check(fresh_feedback_ok,
          "fresh wheel feedback accepted before stale feedback injection");
    stale_feedback_model.extra_feedback_age_us = 30'000;
    const auto stale_feedback_tick = step(stale_feedback_controller, stale_feedback_model);
    std::printf("case=stale_three_wheel_feedback stop=%s state=%u\n",
                stale_feedback_tick.stop_all ? "YES" : "NO",
                static_cast<unsigned>(stale_feedback_tick.status.state));
    check(stale_feedback_tick.stop_all &&
              stale_feedback_tick.status.state == StabilizationExecutionState::Fault,
          "stale combined wheel feedback requests a fail-closed stop");

    Model overrun_model;
    overrun_model.attitude = quaternion_from_rotation_vector({0.0, kTestPi / 4.0, 0.0});
    LocalAttitudeStabilizer overrun_controller(make_config(false));
    check(start(overrun_controller, overrun_model, fast_candidate),
          "control-overrun scenario starts");
    overrun_model.force_timing_overrun = true;
    const auto overrun_tick = step(overrun_controller, overrun_model);
    std::printf("case=control_period_overrun stop=%s state=%u\n",
                overrun_tick.stop_all ? "YES" : "NO",
                static_cast<unsigned>(overrun_tick.status.state));
    check(overrun_tick.stop_all && overrun_tick.status.state == StabilizationExecutionState::Fault,
          "control period beyond the configured maximum requests fail-closed stop");

    // Inject each wheel's reported device fault independently after START.
    // Any one bad wheel must stop the coordinated three-wheel command path.
    for (int axis = 0; axis < 3; ++axis) {
        Model fault_model;
        fault_model.attitude = quaternion_from_rotation_vector({0.0, kTestPi / 4.0, 0.0});
        LocalAttitudeStabilizer fault_controller(make_config(false));
        check(start(fault_controller, fault_model, fast_candidate),
              "per-wheel fault scenario starts before fault injection");
        fault_model.fault_mask = static_cast<std::uint32_t>(1U << axis);
        const auto fault_tick = step(fault_controller, fault_model);
        std::printf("case=wheel_fault_axis_%d stop=%s state=%u\n", axis,
                    fault_tick.stop_all ? "YES" : "NO",
                    static_cast<unsigned>(fault_tick.status.state));
        check(fault_tick.stop_all &&
                  fault_tick.status.state == StabilizationExecutionState::Fault,
              "a fault from any wheel stops the combined control run");
    }

    // Coupled rigid-body scenario: anisotropic inertia, all-axis initial
    // attitude/rate error and a simple Euler gyroscopic coupling term. This is
    // still an illustrative model, not an identified Cube plant.
    Model coupled_model;
    coupled_model.attitude = quaternion_from_rotation_vector({0.35, 0.65, -0.25});
    coupled_model.rate = {0.4, -0.3, 0.35};
    coupled_model.body_inertia = {0.015, 0.020, 0.025};
    coupled_model.wheel_inertia = {0.00075, 0.001, 0.00125};
    coupled_model.actuator_time_constant_s = 0.010;
    coupled_model.include_rigid_body_coupling = true;
    coupled_model.include_wheel_gyroscopic_coupling = true;
    coupled_model.external_body_torque_nm = {0.002, -0.0015, 0.001};
    coupled_model.disturbance_start_us = 1'000'000;
    coupled_model.disturbance_end_us = 1'150'000;
    LocalAttitudeStabilizer coupled_controller(make_config(false));
    check(start(coupled_controller, coupled_model, fast_candidate),
          "anisotropic coupled three-axis scenario starts");
    std::uint64_t coupled_stable_us = 0;
    double coupled_peak_torque_nm = 0.0;
    double coupled_peak_wheel_rate_rad_s = 0.0;
    for (int i = 0; i < 3'000; ++i) {
        const auto tick = step(coupled_controller, coupled_model);
        if (tick.stop_all || tick.applied.state != ActuatorState::Enabled) break;
        for (const double torque : tick.applied.motor_torque_nm)
            coupled_peak_torque_nm = std::max(coupled_peak_torque_nm, std::abs(torque));
        coupled_peak_wheel_rate_rad_s = std::max(coupled_peak_wheel_rate_rad_s,
            max_abs_wheel_rate(coupled_model.wheel_relative_rate));
        if (tick.status.state == StabilizationExecutionState::Stabilized) {
            coupled_stable_us = coupled_model.now_us;
            break;
        }
    }
    const double coupled_error_deg = rotation_angle_between(
        coupled_model.attitude, coupled_controller.target()) * 180.0 / kTestPi;
    const double coupled_rate_deg_s = norm(coupled_model.rate) * 180.0 / kTestPi;
    std::printf("case=MODEL_4S_anisotropic_three_axis_coupled_disturbance "
                "stable_time_s=%.3f "
                "peak_torque_nm=%.4f peak_wheel_rate_rad_s=%.3f "
                "final_error_deg=%.4f final_rate_deg_s=%.6f pass_4s=%s\n",
                coupled_stable_us / 1e6, coupled_peak_torque_nm,
                coupled_peak_wheel_rate_rad_s, coupled_error_deg, coupled_rate_deg_s,
                coupled_stable_us && coupled_stable_us <= 4'000'000 ? "PASS" : "FAIL");
    check(coupled_stable_us != 0,
          "controller returns to hold after bounded three-axis external torque pulse");
    check(coupled_peak_torque_nm <= kUserTorqueCeilingNm + 1e-12,
          "coupled three-axis simulation stays within torque ceiling");
    check(coupled_peak_wheel_rate_rad_s <= 40.0 + 1e-9,
          "coupled three-axis simulation stays within wheel-rate guard");

    // Sensitivity sweep around the illustrative external-torque pulse. These
    // magnitudes are deliberately synthetic: the sweep characterizes model
    // response and does not define a Cube disturbance or safe hardware bound.
    for (const double scale_nm : {0.0, 0.5, 1.0, 2.0, 4.0}) {
        for (const std::uint64_t duration_us : {150'000ULL, 300'000ULL}) {
            const auto result = run_coupled_disturbance(fast_candidate, scale_nm,
                                                        duration_us);
            const bool met_four_seconds = result.stable_us != 0 &&
                                          result.stable_us <= 4'000'000;
            std::printf("case=MODEL_4S_disturbance_sweep scale=%.1f duration_ms=%llu "
                        "stable_time_s=%.3f pass_4s=%s peak_torque_nm=%.4f "
                        "peak_wheel_rate_rad_s=%.3f final_state=%u\n",
                        scale_nm,
                        static_cast<unsigned long long>(duration_us / 1'000ULL),
                        result.stable_us / 1e6,
                        met_four_seconds ? "PASS" : "FAIL",
                        result.peak_torque_nm, result.peak_wheel_rate_rad_s,
                        static_cast<unsigned>(result.final_state));
            check(result.stable_us != 0,
                  "disturbance sweep case returns to stable hold within 20 seconds");
            check(result.peak_torque_nm <= kUserTorqueCeilingNm + 1e-12,
                  "disturbance sweep stays within simulated torque command ceiling");
            check(result.peak_wheel_rate_rad_s <= 40.0 + 1e-9,
                  "disturbance sweep stays within simulated wheel-rate guard");
        }
    }

    // Coarse simulation-only gain search over the nominal and timing-sensitive
    // disturbance cases. The result is a research datum, never a hardware
    // preset; all physical gates stay closed.
    constexpr double kp_values[] = {0.60, 0.80, 1.00, 1.20, 1.40, 1.60};
    constexpr double kd_values[] = {0.10, 0.15, 0.20, 0.25, 0.30, 0.40, 0.50};
    constexpr double reference_rates[] = {30.0, 45.0, 60.0, 75.0,
                                          90.0, 120.0, 150.0};
    struct SearchResult {
        double kp = 0.0;
        double kd = 0.0;
        double reference_rate = 0.0;
        double worst_time_s = 1e9;
        double max_torque_nm = 0.0;
        double max_wheel_rate_rad_s = 0.0;
        double worst_pulse_scale = 0.0;
        std::uint64_t worst_pulse_duration_us = 0;
    } best_search;
    std::uint32_t all_case_4s_candidates = 0;
    for (const double kp : kp_values) {
        for (const double kd : kd_values) {
            for (const double reference_rate : reference_rates) {
                PidConfiguration trial = fast_candidate;
                trial.kp_nm_rad = kp;
                trial.kd_nm_s_rad = kd;
                trial.max_reference_rate_deg_s = reference_rate;
                double worst_time_s = 0.0;
                double max_torque_nm = 0.0;
                double max_wheel_rate_rad_s = 0.0;
                double worst_pulse_scale = 0.0;
                std::uint64_t worst_pulse_duration_us = 0;
                bool complete = true;
                const auto nominal = run_nominal_45deg(trial);
                if (!nominal.stable_us) continue;
                worst_time_s = nominal.stable_us / 1e6;
                max_torque_nm = nominal.peak_torque_nm;
                max_wheel_rate_rad_s = nominal.peak_wheel_rate_rad_s;
                for (const auto& scenario : {
                         std::pair<double, std::uint64_t>{0.0, 0},
                         {0.5, 150'000}, {0.5, 300'000},
                         {1.0, 150'000}, {1.0, 300'000},
                         {2.0, 150'000}, {2.0, 300'000},
                         {4.0, 150'000}, {4.0, 300'000}}) {
                    const auto result = run_coupled_disturbance(
                        trial, scenario.first, scenario.second);
                    if (!result.stable_us) {
                        complete = false;
                        break;
                    }
                    const double scenario_time_s = result.stable_us / 1e6;
                    if (scenario_time_s > worst_time_s) {
                        worst_time_s = scenario_time_s;
                        worst_pulse_scale = scenario.first;
                        worst_pulse_duration_us = scenario.second;
                    }
                    worst_time_s = std::max(worst_time_s, scenario_time_s);
                    max_torque_nm = std::max(max_torque_nm, result.peak_torque_nm);
                    max_wheel_rate_rad_s = std::max(max_wheel_rate_rad_s,
                                                    result.peak_wheel_rate_rad_s);
                }
                const bool bounded = max_torque_nm <= kUserTorqueCeilingNm + 1e-12 &&
                                     max_wheel_rate_rad_s <= 40.0 + 1e-9;
                if (!complete || !bounded) continue;
                if (worst_time_s <= 4.0) ++all_case_4s_candidates;
                if (worst_time_s < best_search.worst_time_s) {
                    best_search = {kp, kd, reference_rate, worst_time_s,
                                   max_torque_nm, max_wheel_rate_rad_s,
                                   worst_pulse_scale, worst_pulse_duration_us};
                }
            }
        }
    }
    std::printf("case=MODEL_4S_coarse_gain_search kp=%.2f kd=%.2f ref_rate=%.0f "
                "worst_case_time_s=%.3f worst_pulse=%.1fx_%llums pass_all_4s=%s "
                "peak_torque_nm=%.4f "
                "peak_wheel_rate_rad_s=%.3f all_case_4s_candidates=%u "
                "scenarios=nominal_45deg,no_pulse,"
                "0.5x,1x,2x,4x_150/300ms\n",
                best_search.kp, best_search.kd, best_search.reference_rate,
                best_search.worst_time_s,
                best_search.worst_pulse_scale,
                static_cast<unsigned long long>(best_search.worst_pulse_duration_us /
                                                1'000ULL),
                best_search.worst_time_s <= 4.0 ? "YES" : "NO",
                best_search.max_torque_nm, best_search.max_wheel_rate_rad_s,
                all_case_4s_candidates);
    check(best_search.kp > 0.0,
          "coarse gain search found at least one bounded candidate that stabilizes all cases");
    PidConfiguration tuned_candidate = fast_candidate;
    tuned_candidate.kp_nm_rad = best_search.kp;
    tuned_candidate.kd_nm_s_rad = best_search.kd;
    tuned_candidate.max_reference_rate_deg_s = best_search.reference_rate;
    const auto tuned_nominal = run_nominal_45deg(tuned_candidate);
    std::printf("case=MODEL_4S_tuned_nominal_45deg stable_time_s=%.3f pass_4s=%s "
                "kp=%.2f kd=%.2f ref_rate=%.0f\n",
                tuned_nominal.stable_us / 1e6,
                tuned_nominal.stable_us && tuned_nominal.stable_us <= 4'000'000
                    ? "PASS" : "FAIL",
                tuned_candidate.kp_nm_rad, tuned_candidate.kd_nm_s_rad,
                tuned_candidate.max_reference_rate_deg_s);
    check(tuned_nominal.stable_us != 0,
          "searched candidate returns to stable hold in the nominal model");
    for (const double scale_nm : {0.0, 0.5, 1.0, 2.0, 4.0}) {
        for (const std::uint64_t duration_us : {150'000ULL, 300'000ULL}) {
            const auto result = run_coupled_disturbance(tuned_candidate, scale_nm,
                                                        duration_us);
            std::printf("case=MODEL_4S_tuned_disturbance_sweep scale=%.1f "
                        "duration_ms=%llu stable_time_s=%.3f pass_4s=%s\n",
                        scale_nm,
                        static_cast<unsigned long long>(duration_us / 1'000ULL),
                        result.stable_us / 1e6,
                        result.stable_us && result.stable_us <= 4'000'000
                            ? "PASS" : "FAIL");
            check(result.stable_us != 0,
                  "searched candidate stabilizes each synthetic disturbance case");
            check(result.peak_torque_nm <= kUserTorqueCeilingNm + 1e-12,
                  "searched candidate respects the simulated torque ceiling");
            check(result.peak_wheel_rate_rad_s <= 40.0 + 1e-9,
                  "searched candidate respects the simulated wheel-rate guard");
        }
    }

    // Recovery candidate: a large simultaneous three-axis disturbance is
    // applied after START. The Cube-local controller has to see all-axis
    // attitude/rate thresholds continuously for 0.5 s before changing target.
    Model recovery_model;
    LocalAttitudeStabilizer recovery_controller(make_config(true));
    check(start(recovery_controller, recovery_model), "recovery candidate starts");
    recovery_model.attitude = quaternion_from_rotation_vector({1.0, 1.0, 1.0});
    recovery_model.rate = {0.8, 0.8, 0.8};
    std::uint64_t trigger_us = 0;
    std::uint64_t recovery_held_us = 0;
    std::uint64_t returned_us = 0;
    std::uint64_t final_stable_us = 0;
    double recovery_peak_error_rad = 0.0;
    for (int i = 0; i < 3'000; ++i) {
        const auto tick = step(recovery_controller, recovery_model);
        if (tick.stop_all || tick.applied.state != ActuatorState::Enabled) break;
        const auto detail = tick.status.detail;
        if (std::strstr(detail, "aligning +Y with +OZ")) {
            if (!trigger_us) trigger_us = recovery_model.now_us;
            recovery_peak_error_rad = std::max(recovery_peak_error_rad,
                                                tick.attitude_error_rad);
            const auto body_y_world = rotate(recovery_controller.target(), {0, 1, 0});
            check(dot(body_y_world, {0, 0, 1}) > 1.0 - 1e-9,
                  "recovery target aligns +Y with +OZ");
        }
        if (std::strstr(detail, "returning to +X/+OX")) {
            if (!returned_us) returned_us = recovery_model.now_us;
            const auto body_x_world = rotate(recovery_controller.target(), {1, 0, 0});
            check(dot(body_x_world, {1, 0, 0}) > 1.0 - 1e-9,
                  "post-recovery target returns +X to +OX");
        }
        if (tick.status.state == StabilizationExecutionState::Stabilized) {
            final_stable_us = recovery_model.now_us;
            break;
        }
    }
    if (trigger_us) recovery_held_us = trigger_us - kDtUs;
    const double recovery_final_error_deg = rotation_angle_between(
        recovery_model.attitude, recovery_controller.target()) * 180.0 / kTestPi;
    const double recovery_final_rate_deg_s = norm(recovery_model.rate) * 180.0 / kTestPi;
    std::printf("case=three_axis_recovery trigger_from_start_s=%.3f stable_time_s=%.3f "
                "final_error_deg=%.4f final_rate_deg_s=%.6f recovery_peak_error_deg=%.2f\n",
                trigger_us / 1e6, final_stable_us / 1e6, recovery_final_error_deg,
                recovery_final_rate_deg_s, recovery_peak_error_rad * 180.0 / kTestPi);
    check(trigger_us != 0, "all-axis candidate reaches the +Y/+OZ recovery phase");
    check(recovery_held_us >= 500'000,
          "all-axis thresholds persist for at least 0.5 seconds before recovery");
    check(returned_us != 0, "recovery holds before returning to +X/+OX");
    check(final_stable_us != 0, "recovery run re-stabilizes at +X/+OX");
    check(recovery_final_error_deg <= 1.0 + 1e-9,
          "recovery run finishes within one degree of +X/+OX");
    check(recovery_final_rate_deg_s <= (2.0 / 60.0) + 1e-9,
          "recovery run finishes within the drift-derived body-rate band");

    return failures ? 1 : 0;
}
