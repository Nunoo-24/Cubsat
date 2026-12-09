#pragma once

#include <cstdint>

namespace adcs_runtime {

// A deliberately separate one-shot actuator path. The selected slot is a
// configuration index (1..3), not an axis name. Every physical verification
// flag and the current setpoint must come from a reviewed board profile.
struct SingleMotorPulseConfig {
    bool profile_verified = false;
    bool mapping_verified = false;
    bool battery_verified = false;
    bool output_limit_verified = false;
    bool stop_behavior_verified = false;
    std::uint8_t configured_slot = 0;
    double q_current_a = 0.0;
    double minimum_battery_voltage_v = 0.0;
    double maximum_battery_voltage_v = 0.0;
    std::uint64_t battery_max_age_us = 0;
    std::uint64_t feedback_timeout_us = 0;
    std::uint64_t stop_confirmation_timeout_us = 0;
};

struct SingleMotorPulseIo {
    void* context = nullptr;
    bool (*all_idle)(void*, std::uint64_t now_us) = nullptr;
    bool (*start_fixed_current)(void*, std::uint8_t slot, double q_current_a,
                                std::uint32_t watchdog_us) = nullptr;
    bool (*stop_selected)(void*, std::uint8_t slot) = nullptr;
    bool (*stop_all)(void*) = nullptr;
    // Must use fresh records from the existing CAN receive owner and confirm
    // all three outputs remain idle except the selected slot while running.
    enum class Feedback : std::uint8_t { Waiting, RunningHealthy, StoppedHealthy, Fault };
    Feedback (*feedback)(void*, std::uint8_t slot, bool expect_stopped,
                         std::uint64_t after_us, std::uint64_t now_us) = nullptr;
};

enum class SingleMotorPulseState : std::uint8_t {
    Disabled, Idle, Running, Stopping, Complete, Aborted, Fault
};

enum class SingleMotorPulseFault : std::uint8_t {
    None, InvalidProfile, Clock, Preflight, Output, Feedback, Stop, LinkLost
};

class SingleMotorPulse {
public:
    SingleMotorPulse(const SingleMotorPulseConfig&, SingleMotorPulseIo) noexcept;
    bool start(std::uint64_t now_us) noexcept;
    void poll(std::uint64_t now_us) noexcept;
    void abort() noexcept;
    void link_lost() noexcept;

    SingleMotorPulseState state() const noexcept { return state_; }
    SingleMotorPulseFault fault() const noexcept { return fault_; }
    bool stop_confirmed() const noexcept { return stop_confirmed_; }
    bool stop_unconfirmed() const noexcept { return stop_unconfirmed_; }
    std::uint8_t configured_slot() const noexcept { return config_.configured_slot; }
    double q_current_a() const noexcept { return config_.q_current_a; }

private:
    void begin_stop(SingleMotorPulseState terminal, SingleMotorPulseFault reason,
                    std::uint64_t now_us) noexcept;
    void fail(SingleMotorPulseFault, std::uint64_t now_us) noexcept;

    SingleMotorPulseConfig config_;
    SingleMotorPulseIo io_;
    SingleMotorPulseState state_ = SingleMotorPulseState::Disabled;
    SingleMotorPulseState stop_result_ = SingleMotorPulseState::Fault;
    SingleMotorPulseFault fault_ = SingleMotorPulseFault::None;
    std::uint64_t start_us_ = 0;
    std::uint64_t stop_us_ = 0;
    std::uint64_t last_feedback_us_ = 0;
    std::uint64_t last_poll_us_ = 0;
    std::uint64_t last_command_us_ = 0;
    bool seen_time_ = false;
    bool started_once_ = false;
    bool stop_confirmed_ = false;
    bool stop_unconfirmed_ = false;
};

}  // namespace adcs_runtime
