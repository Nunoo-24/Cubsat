#include "adcs/pid_application_mapping.hpp"

#include <cmath>
#include <cstdio>
#include <cstring>

namespace {
using namespace adcs;
int failures = 0;
#define CHECK(expr) do { if (!(expr)) { std::fprintf(stderr, "line %d: %s\n", __LINE__, #expr); ++failures; } } while (false)

ControlApplicationConfig base_config() {
    ControlApplicationConfig config;
    config.clock_domain = ClockDomain::Simulation;
    config.epoch = 7;
    config.actuator.source = DataSource::Simulated;
    config.actuator.max_torque_nm = {0.015, 0.05, 0.008};
    config.actuator.max_relative_speed_rad_s = {80.0, 10.0, 60.0};
    config.actuator.command_max_age_us = 12000;
    config.actuator.feedback_max_age_us = 18000;
    config.mounting.axes_body = {Vector3{1, 0, 0}, Vector3{0, 1, 0}, Vector3{0, 0, 1}};
    config.wheel_gains = {{1.1, 1.2, 1.3}, {0.1, 0.2, 0.3}, {0.4, 0.5, 0.6}, 20000};
    config.body_gains = {{1.5, 1.6, 1.7}, {0.11, 0.12, 0.13}, {0.8, 0.9, 1.0}, 22000};
    config.max_step_us = 20000;
    config.reference_timeout_us = 90000;
    return config;
}

PidConfiguration preset() {
    PidConfiguration value{};
    std::strcpy(value.name, "Lab PD");
    value.kp_nm_rad = 0.08;
    value.ki_nm_per_rad_s = 0.0;
    value.kd_nm_s_rad = 0.06;
    value.max_torque_nm = 0.01;
    value.max_reference_rate_deg_s = 30.0;
    value.max_wheel_rad_s = 40.0;
    return value;
}

void intersections_and_pd_mapping() {
    const auto base = base_config();
    ControlApplicationConfig mapped{};
    CHECK(pid_preset_to_control_application_config(preset(), base, mapped));
    CHECK((mapped.actuator.max_torque_nm == std::array<double, 3>{0.01, 0.01, 0.008}));
    CHECK((mapped.actuator.max_relative_speed_rad_s == std::array<double, 3>{40.0, 10.0, 40.0}));
    CHECK(std::abs(mapped.body_gains.angle_gain_s_inv.x - (0.08 / 0.06)) < 1e-12);
    CHECK(std::abs(mapped.body_gains.rate_gain_nm_s.y - 0.06) < 1e-12);
    CHECK(std::abs(mapped.body_gains.max_rate_rad_s.z - 30.0 * kPi / 180.0) < 1e-12);
}

void caller_configuration_is_preserved() {
    const auto base = base_config();
    ControlApplicationConfig mapped{};
    CHECK(pid_preset_to_control_application_config(preset(), base, mapped));
    CHECK(mapped.clock_domain == base.clock_domain);
    CHECK(mapped.epoch == base.epoch);
    CHECK(mapped.actuator.source == base.actuator.source);
    CHECK(mapped.actuator.command_max_age_us == base.actuator.command_max_age_us);
    CHECK(mapped.actuator.feedback_max_age_us == base.actuator.feedback_max_age_us);
    CHECK(mapped.mounting.axes_body[0].x == base.mounting.axes_body[0].x);
    CHECK(mapped.mounting.axes_body[1].y == base.mounting.axes_body[1].y);
    CHECK(mapped.mounting.axes_body[2].z == base.mounting.axes_body[2].z);
    CHECK(mapped.wheel_gains.kp == base.wheel_gains.kp);
    CHECK(mapped.wheel_gains.ki == base.wheel_gains.ki);
    CHECK(mapped.wheel_gains.kd == base.wheel_gains.kd);
    CHECK(mapped.wheel_gains.integral_limit_nm == base.wheel_gains.integral_limit_nm);
    CHECK(mapped.wheel_gains.max_dt_us == base.wheel_gains.max_dt_us);
    CHECK(mapped.body_gains.attitude_max_age_us == base.body_gains.attitude_max_age_us);
    CHECK(mapped.max_step_us == base.max_step_us);
    CHECK(mapped.reference_timeout_us == base.reference_timeout_us);
}

void invalid_inputs_leave_output_unchanged() {
    auto base = base_config();
    ControlApplicationConfig output = base_config();
    output.epoch = 123;
    const auto unchanged = output;

    base.max_step_us = base.wheel_gains.max_dt_us + 1;
    CHECK(!pid_preset_to_control_application_config(preset(), base, output));
    CHECK(output.epoch == unchanged.epoch);
    CHECK((output.actuator.max_torque_nm == unchanged.actuator.max_torque_nm));

    base = base_config();
    base.actuator.max_torque_nm[1] = 0.0;
    CHECK(!pid_preset_to_control_application_config(preset(), base, output));
    CHECK(output.epoch == unchanged.epoch);
    CHECK((output.actuator.max_torque_nm == unchanged.actuator.max_torque_nm));
}

void integral_gain_is_explicitly_rejected() {
    const auto base = base_config();
    auto with_integral = preset();
    with_integral.ki_nm_per_rad_s = 0.02;
    ControlApplicationConfig output = base_config();
    output.epoch = 456;
    const auto unchanged = output;
    CHECK(!pid_preset_to_control_application_config(with_integral, base, output));
    CHECK(output.epoch == unchanged.epoch);
    CHECK((output.actuator.max_torque_nm == unchanged.actuator.max_torque_nm));
}
}  // namespace

int main() {
    intersections_and_pd_mapping();
    caller_configuration_is_preserved();
    invalid_inputs_leave_output_unchanged();
    integral_gain_is_explicitly_rejected();
    return failures == 0 ? 0 : 1;
}
