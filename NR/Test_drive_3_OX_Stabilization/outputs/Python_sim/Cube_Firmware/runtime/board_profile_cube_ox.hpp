#pragma once

// Reconstructed all-axis profile for the Cube +OX progress image.
// Evidence, assumptions, and current commissioning limits are documented in
// Docs/integration/OX_CURRENT_STATUS.md. No network credentials are embedded;
// the runtime reuses the saved AP profile from NVS.
#include "adcs_runtime/board_profile.hpp"

namespace adcs_runtime {

inline BoardProfile make_board_profile() {
    BoardProfile profile;

    // Sensor and battery basis copied from the local sensor-capture profile.
    profile.read_sensors = true;
    profile.read_motors = true;
    profile.read_battery = true;
    profile.wifi_access_point = true;
    profile.wifi_ap_ssid = nullptr;
    profile.wifi_ap_password = nullptr;
    profile.battery_gpio = 1;
    profile.battery_samples = 16;
    profile.battery.gain = 1.8459822;
    profile.battery.clock_domain = adcs::ClockDomain::Monotonic;
    profile.battery.source = adcs::DataSource::Hardware;
    profile.sda = 5;
    profile.scl = 6;
    profile.i2c_hz = 400000;
    profile.imu.model = adcs::MpuModel::Mpu6500;
    profile.imu.address = adcs::mpu6050::kAddressAd0High;
    profile.mag.address = adcs::lis3mdl::kAddressSa1Low;
    profile.estimation.imu.timing = {
        adcs::DataSource::Hardware, adcs::ClockDomain::Monotonic, 0, 5000, 7500};
    profile.estimation.mag.timing = {
        adcs::DataSource::Hardware, adcs::ClockDomain::Monotonic, 0, 12500, 18750};
    profile.estimation.estimator = adcs::mpu6050_lis3mdl_starting_config(
        adcs::ClockDomain::Monotonic, 0);

    // Three-MCP board route from the local physical-hardware baseline:
    // CS 2/3/4, one controller (node 1) per bus.
    profile.spi = {7, 8, 9, 2, 1'000'000, 3};
    profile.additional_can_cs = {3, 4};
    profile.can_bus_count = 3;
    profile.can = {};
    profile.can.OscFreq = 40'000'000;
    profile.can.SysclkConfig = MCP251XFD_SYSCLK_IS_CLKIN;
    profile.can.ClkoPinConfig = MCP251XFD_CLKO_DivBy10;
    profile.can.NominalBitrate = 1'000'000;
    profile.can.DataBitrate = 5'000'000;
    profile.can.Bandwidth = MCP251XFD_NO_DELAY;
    profile.can.ControlFlags = static_cast<setMCP251XFD_CANCtrlFlags>(0);
    profile.can.GPIO0PinMode = MCP251XFD_PIN_AS_INT0_TX;
    profile.can.GPIO1PinMode = MCP251XFD_PIN_AS_INT1_RX;
    profile.can.INTsOutMode = MCP251XFD_PINS_PUSHPULL_OUT;
    profile.can.TXCANOutMode = MCP251XFD_PINS_PUSHPULL_OUT;
    profile.can.SysInterruptFlags = MCP251XFD_INT_NO_EVENT;

    constexpr double two_pi = 6.28318530717958647692;
    profile.motor.feedback.nodes = {1, 1, 1};
    profile.motor.feedback.host = 0;
    profile.motor.feedback.buses = {0, 1, 2};
    profile.motor.feedback.radians_per_turn = {two_pi, two_pi, two_pi};
    profile.motor.feedback.reply_timeout_us = 50'000;
    profile.motor.feedback.freshness_timeout_us = 500'000;
    profile.motor.feedback.epoch = 0;
    profile.motor.period_us = 100'000;
    profile.motor.timeout_retry_delay_us = 100'000;

    // Keep the advertised and enforced project ceiling at ±3000 RPM so the
    // Cube contract matches the Ground Station's supported commissioning
    // range. This is a command-path bound, not an independent moteus-side
    // speed clamp or motor rating. Torque command ceiling remains 0.05 N·m.
    auto& output = profile.motor_check_output;
    output.profile_verified = true;
    output.mapping_verified = true;
    output.output_limit_verified = true;
    output.stop_behavior_verified = true;
    output.velocity_profile_verified = true;
    output.nodes = {1, 1, 1};
    output.buses = {0, 1, 2};
    output.commandable_wheel_mask = 0x07;
    output.host = 0;
    output.feedback_max_age_us = 500'000;
    output.stop_confirmation_timeout_us = 5'000'000;
    output.stop_confirmation_dwell_us = 500'000;
    output.preflight_idle_current_limit_a = 0.6;
    output.stop_speed_tolerance_rad_s = 0.1;
    output.minimum_input_voltage_v = 21.0;
    output.maximum_input_voltage_v = 25.2;
    output.maximum_output_speed_rad_s = 314.1592653589793;
    output.wheel_radians_per_output_turn = {two_pi, two_pi, two_pi};
    output.velocity_acceleration_limit_turns_s2 = {50.0, 50.0, 50.0};
    output.velocity_torque_limit_nm = {0.05, 0.05, 0.05};
    output.maximum_wheel_rpm = 3000.0;
    profile.enable_wheel_rpm_control = true;
    profile.enable_three_axis_motor_check = false;

    // User-approved first +OX RPM-control commissioning configuration.
    // The torque value is only the existing moteus velocity command ceiling;
    // PID output remains a wheel RPM reference.
    profile.single_motor_pulse = {};
    auto& stabilize = profile.stabilization;
    stabilize.controller.source = adcs::DataSource::Hardware;
    stabilize.controller.clock_domain = adcs::ClockDomain::Monotonic;
    stabilize.controller.epoch = 0;
    stabilize.controller.attitude_max_age_us = 100'000;
    stabilize.controller.wheel_feedback_max_age_us = 500'000;
    stabilize.controller.diagnostics_max_age_us = 500'000;
    stabilize.controller.max_step_us = 100'000;
    stabilize.controller.maximum_wheel_rpm = 3000.0;
    stabilize.controller.stable_error_rad = 0.017453292519943295;
    stabilize.controller.stable_rate_rad_s = 0.0005817764173314432;
    stabilize.controller.stable_dwell_us = 2'000'000;
    stabilize.controller.output_profile_verified = true;
    stabilize.rpm_writer_verified = true;
    stabilize.feedback_path_verified = true;
    stabilize.stop_behavior_verified = true;

    auto& stop_profile = profile.stabilization_moteus_output;
    stop_profile.profile_verified = true;
    stop_profile.mapping_verified = true;
    stop_profile.torque_limit_verified = true;
    stop_profile.stop_behavior_verified = true;
    stop_profile.nodes = {1, 1, 1};
    stop_profile.buses = {0, 1, 2};
    stop_profile.host = 0;
    stop_profile.rated_max_torque_nm = {0.1, 0.1, 0.1};
    stop_profile.hard_torque_limit_nm = {0.05, 0.05, 0.05};
    stop_profile.wheel_radians_per_output_turn = {two_pi, two_pi, two_pi};
    stop_profile.stop_speed_tolerance_rad_s = 0.1;
    stop_profile.stop_confirmation_dwell_us = 500'000;
    stop_profile.command_watchdog_s = 0.05;
    stop_profile.command_max_age_us = 100'000;
    stop_profile.epoch = 0;
    // The existing MoteusStabilizationOutput adapter accepts at most 1 s.
    stop_profile.stop_confirm_timeout_us = 1'000'000;
    profile.stabilization_output = {};
    return profile;
}

} // namespace adcs_runtime
