#pragma once
// ESP-only local profile seam. Defaults initialize no peripheral.
#include "adcs_runtime/motor_poll.hpp"
#include "adcs_runtime/features/motor_check/moteus_motor_check_output.hpp"
#include "adcs_runtime/features/motor_pulse/single_motor_pulse.hpp"
#include "adcs_runtime/features/stabilization/moteus_stabilization_output.hpp"
#include "adcs_runtime/features/stabilization/stabilization_runtime.hpp"
#include "adcs_runtime/can_bus_profile.hpp"
#include "adcs/estimation_pipeline.hpp"
#include "adcs/mpu6050.hpp"
#include "adcs/lis3mdl.hpp"
#include "adcs/battery_monitor.hpp"
#include "sensing_drivers/battery/battery_adc.hpp"
#include "motor_transport/esp_spi.hpp"
#include <array>
namespace adcs_runtime {
struct StabilizationOutputCallbacks {
    void* context=nullptr;
    // Optional board-specific atomic three-wheel RPM writer. The standard
    // implementation routes through MotorCheckRuntime's existing velocity
    // sender; no torque PID/output is used for +OX stabilization.
    bool (*apply_rpm_targets)(void*,const std::array<double,adcs::kWheelCount>&)=nullptr;
    // Must explicitly stop every wheel and verify the command was accepted.
    bool (*stop_all)(void*)=nullptr;
};
struct BoardProfile {
    bool read_sensors=false, read_motors=false, read_battery=false, probe_mcp_spi=false;
    // Optional AP commissioning mode. It can use profile-local credentials or
    // reuse a saved ESP-IDF AP profile, without persisting runtime changes.
    bool wifi_access_point=false;
    // Local-only AP credentials for commissioning images. Leave both empty to
    // reuse an ESP-IDF AP profile already saved in NVS.
    const char* wifi_ap_ssid=nullptr;
    const char* wifi_ap_password=nullptr;
    int battery_gpio=1, battery_samples=16;
    // On the assembled project Cube, GPIO44 is the buzzer output confirmed
    // audible with this firmware's SOS task on 2026-12-04. The supplied drawing
    // labels GPIO2 instead; keep this per-board override explicit when needed.
    int buzzer_gpio=44;
    // Test-build only: request one SOS after buzzer initialization. Leave false
    // in normal profiles; never alter battery scaling to exercise the buzzer.
    bool test_buzzer_sos_on_boot=false;
    adcs::BatteryConfig battery;
    int sda=5, scl=6;
    std::uint32_t i2c_hz=0;
    adcs::Mpu6050Config imu;
    adcs::Lis3mdlConfig mag;
    adcs::EstimationPipelineConfig estimation;
    motor_transport::SpiPins spi;
    // `spi.cs` remains bus 0. Extra MCP2518FD CS lines are opt-in and carry
    // no board-specific defaults; valid counts are 1 through 3.
    std::array<int,2> additional_can_cs{{-1,-1}};
    std::uint8_t can_bus_count=1;
    // `can` remains the common fallback. A per-bus value is used only when
    // its matching override flag is true. Leave all overrides disabled until
    // each fitted MCP2518FD's clock and CAN timing are established from board
    // evidence; the array deliberately supplies no inferred hardware values.
    MCP251XFD_Config can{};
    std::array<MCP251XFD_Config,3> can_bus_overrides{};
    std::array<bool,3> can_bus_override_enabled{{false,false,false}};
    MotorPollConfig motor;
    MoteusMotorCheckProfile motor_check_output;
    bool enable_three_axis_motor_check=false;
    // RPM commands are advertised only when a separately reviewed velocity
    // conversion/acceleration/torque profile accompanies this switch.
    bool enable_wheel_rpm_control=false;
    SingleMotorPulseConfig single_motor_pulse;
    // Cube-local RPM stabilization remains unavailable unless its RPM writer,
    // three-wheel feedback path, stop behavior and PID/output limits are
    // configured for the assembled board.
    StabilizationRuntimeConfig stabilization;
    // Legacy torque-output adapter retained for older diagnostics/tests. The
    // +OX RPM controller does not call apply_torque; it reuses
    // motor_check_output's existing velocity command conversion.
    MoteusStabilizationProfile stabilization_moteus_output;
    StabilizationOutputCallbacks stabilization_output;
};
} // namespace adcs_runtime
