#pragma once
// Composes validated references, wheel/body control and actuator safety gates.
#include "adcs/body_control.hpp"
#include "adcs/operating_mode.hpp"
#include "adcs/telemetry_snapshot.hpp"
#include "adcs/wheel_speed_control.hpp"

namespace adcs {
struct ControlApplicationConfig {
    ClockDomain clock_domain = ClockDomain::Simulation;
    std::uint32_t epoch = 0;
    ActuatorPolicy actuator;
    WheelMounting mounting;
    WheelSpeedGains wheel_gains;
    BodyControlGains body_gains;
    std::uint64_t max_step_us = 0;
    std::uint64_t reference_timeout_us = 0;
};
struct ControlReference {
    SampleMeta meta;
    std::uint64_t sequence = 0;
    OperatingMode mode = OperatingMode::Standby;
    std::array<double, kWheelCount> wheel_rad_s{};
    Vector3 body_rate_rad_s;
    Quaternion body_to_world;
};
struct ControlInputs {
    Attitude3DEstimate attitude;
    MotorFeedback motor;
};
enum class ControlAction : std::uint8_t { None, SelectReference, Arm, Disarm, ClearFault };
enum class ControlReply : std::uint8_t { None, Accepted, InvalidReference, OldSequence, Denied, FaultLatched };
enum class ControlStop : std::uint8_t {
    None, OperatorDisarm, InvalidConfig, HardwareDisabled, ReferenceExpired,
    WheelFeedback, AttitudeFeedback, DriverFault, Timing, ControllerRejected
};
struct ControlOutput {
    // Guarded command for a simulated actuator, not measured motor response.
    WheelTorqueRequest request;
    AppliedActuation applied;
    TelemetrySnapshot snapshot;
    std::array<double, kWheelCount> integral_nm{};
    OperatingMode selected_mode = OperatingMode::Standby;
    ControlReply reply = ControlReply::None;
    ControlStop stop = ControlStop::None;
    bool armed = false;
    bool fault_latched = false;
};
[[nodiscard]] bool control_application_config_ok(const ControlApplicationConfig&) noexcept;
class ControlApplication {
public:
    explicit ControlApplication(const ControlApplicationConfig& config) noexcept;
    // New epoch only. Clears references, sequences, integrals, faults and timing.
    [[nodiscard]] bool reset(std::uint32_t new_epoch) noexcept;
    // Single serialized opportunity at the start of [now,now+dt). No clocks,
    // allocation or devices. Calls must meet the previous interval's end.
    [[nodiscard]] ControlOutput step(const ControlInputs&, std::uint64_t now_us,
                                     std::uint64_t dt_us, std::uint64_t uptime_ms,
                                     ControlAction action = ControlAction::None,
                                     const ControlReference& reference = {}) noexcept;
private:
    bool valid_reference(const ControlReference&, std::uint64_t now) const noexcept;
    bool same_goal(const ControlReference&) const noexcept;
    ControlStop preflight(const ControlInputs&, OperatingMode, std::uint64_t now) const noexcept;
    void stop(ControlStop reason, bool latch) noexcept;
    ControlApplicationConfig config_;
    WheelSpeedController wheel_;
    ControlReference reference_;
    OperatingMode fault_mode_ = OperatingMode::WheelSpeed;
    std::uint64_t next_us_ = 0, last_sequence_ = 0;
    ControlStop stop_ = ControlStop::None;
    bool configured_ = false, has_time_ = false, clock_poisoned_ = false;
    bool has_reference_ = false, has_sequence_ = false, armed_ = false, fault_latched_ = false;
};
} // namespace adcs
