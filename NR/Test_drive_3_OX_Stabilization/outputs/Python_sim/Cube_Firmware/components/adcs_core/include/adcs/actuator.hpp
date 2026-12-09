#pragma once
// C3, Control-owned. Torque is ON THE WHEEL; body reaction is -A*u.
// No device or wire operations. No implicit hardware authorization.
#include "adcs/rotation_math.hpp"
#include <array>
#include <cstdint>

namespace adcs {
struct WheelMounting {
    // W1/W2/W3 axes are columns of A, in body coordinates.
    std::array<Vector3,kWheelCount> axes_body{};
};
struct WheelTorqueRequest {
    SampleMeta meta;
    bool enabled = false;
    std::array<double,kWheelCount> motor_torque_nm{};
};
struct MotorFeedback {
    WheelSpeedSample speeds;
    MotorDiagnosticSample diagnostics;
    // Valid feedback must include the device fault query, not only speed.
    bool faults_known = false;
    std::uint32_t fault_mask = 0;
};
struct ActuatorPolicy {
    DataSource source = DataSource::Fixture;
    std::array<double,kWheelCount> max_torque_nm{};
    std::array<double,kWheelCount> max_relative_speed_rad_s{};
    std::uint64_t command_max_age_us = 0;
    std::uint64_t feedback_max_age_us = 0;
};
enum class ActuatorState : std::uint8_t { Disabled, Enabled, InvalidConfig, InvalidCommand,
                                        FeedbackUnavailable, DeviceFault };
struct AppliedActuation {
    ActuatorState state = ActuatorState::Disabled;
    std::array<double,kWheelCount> motor_torque_nm{};
    std::uint8_t limited_mask = 0;
};
[[nodiscard]] bool mounting_ok(const WheelMounting&) noexcept;
// Allocation is atomic: on invalid input, out is unchanged. No saturation or
// gyro compensation here; these are separate controller/adapter operations.
[[nodiscard]] bool allocate_body_reaction(const WheelMounting&, const Vector3& body_torque_nm,
                                         std::array<double,kWheelCount>& out) noexcept;
[[nodiscard]] bool actuator_policy_ok(const ActuatorPolicy&) noexcept;
[[nodiscard]] AppliedActuation limit_motor_command(const WheelTorqueRequest&, const MotorFeedback&,
                                                   const TimeContext&, const ActuatorPolicy&) noexcept;
// Simulated adapter is deliberately unable to accept Hardware provenance.
[[nodiscard]] AppliedActuation simulate_actuator(const WheelTorqueRequest&, const MotorFeedback&,
                                                const TimeContext&, const ActuatorPolicy&) noexcept;
} // namespace adcs
