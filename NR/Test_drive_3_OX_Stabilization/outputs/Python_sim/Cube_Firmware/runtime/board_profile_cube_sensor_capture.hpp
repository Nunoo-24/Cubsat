#pragma once

// Local, sensor-only commissioning profile for the currently identified Cube.
// Live I2C identity probes on 2026-12-01: 0x68 NACK, 0x69 ACK with
// WHO_AM_I=0x70, identifying an MPU-6500. This supersedes the BOM's MPU-6050
// label and the earlier recorder's unsuccessful probe. LIS3MDL and OV5640 are
// retained from live telemetry.
// No motor/CAN profile is configured here. Static sensor calibration is
// intentionally left invalid: firmware may stream raw sensor records, but it
// must not advertise a calibrated attitude estimate or enable control.
#include "adcs_runtime/board_profile.hpp"

namespace adcs_runtime {
inline BoardProfile make_board_profile() {
    BoardProfile profile;
    profile.read_sensors = true;
    profile.read_battery = true;
    profile.probe_mcp_spi = true; // read-only register probe; does not initialize CAN mode or send frames
    profile.battery_gpio = 1; // D0 / ADC1_CH0 from the supplied XIAO pinout
    profile.battery_samples = 16;
    // One-point pack calibration from the confirmed full 6S pack (6 x 4.20 V
    // = 25.20 V) and the live D0 sample (1570.5 mV). The nominal divider
    // model reported 13.6513 V, so gain brings this board's effective D0 path
    // to the measured pack reference. Recheck against a DMM at a second pack
    // voltage before treating this as a calibrated discharge curve.
    profile.battery.gain = 1.8459822;
    profile.battery.clock_domain = adcs::ClockDomain::Monotonic;
    profile.battery.source = adcs::DataSource::Hardware;
    // MCP2518FD supports SPI modes 0 and 3. This commissioning pass tests
    // mode 3 after mode 0 returned no RAM data; clock remains at 100 kHz.
    profile.spi = {7, 8, 9, 3, 100'000, 3};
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
    // Keep imu_calibration and mag_calibration invalid until measured values
    // are commissioned. Sensor acquisition and raw telemetry remain available.
    return profile;
}
} // namespace adcs_runtime
