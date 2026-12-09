#pragma once

#include <cstdint>

namespace adcs_runtime {

// This config is deliberately invalid by default. The three verification flags
// must only be set by a reviewed hardware profile that has confirmed the
// wheel/bus/node map, command units, output ceiling, and stop behavior.
struct MotorCheckConfig {
    bool profile_verified = false;
    bool mapping_verified = false;
    bool output_limit_verified = false;
    bool stop_behavior_verified = false;
    std::uint8_t safe_max_percent = 0;
};

struct MotorCheckIo {
    void* context = nullptr;
    // The actuator adapter must translate duration_us into a controller-side
    // watchdog, so a stalled runtime cannot leave an output energized.
    bool (*set_power_percent)(void*, std::uint8_t wheel, std::uint8_t percent,
                              std::uint32_t duration_us) = nullptr;
    bool (*stop_wheel)(void*, std::uint8_t wheel) = nullptr;
    enum class Feedback : std::uint8_t { Waiting, Healthy, Fault };
    // Preflight must validate fresh idle feedback for all wheels. The active
    // callback validates fresh feedback for the commanded wheel and receives
    // mode 0 after a stop; it must report Waiting until the sample timestamp
    // is later than after_us.
    Feedback (*preflight)(void*, std::uint64_t now_us) = nullptr;
    Feedback (*feedback)(void*, std::uint8_t wheel, std::uint8_t expected_mode,
                         std::uint64_t after_us, std::uint64_t now_us) = nullptr;
    std::uint64_t feedback_timeout_us = 0;
    // Reviewed coast-down window, separate from active-command feedback age.
    // A stop is confirmed only by fresh mode-0, current and speed feedback.
    std::uint64_t stop_confirmation_timeout_us = 0;
};

enum class MotorCheckState : std::uint8_t { Disabled, Idle, Running, Stopping, Complete, Aborted, Fault };
enum class MotorCheckFault : std::uint8_t {
    None, InvalidConfig, InvalidPower, Clock, Output, Stop, Controller, Feedback
};

// A check energizes one wheel at a time for exactly one second. It has no
// implicit startup or retry behavior; an explicit start is required per run.
class MotorCheck {
public:
    MotorCheck(const MotorCheckConfig&, MotorCheckIo) noexcept;
    bool start(std::uint8_t power_percent, std::uint64_t now_us) noexcept;
    void poll(std::uint64_t now_us) noexcept;
    void abort() noexcept;
    void link_lost() noexcept { abort(); }
    // Called by the adapter when feedback reports a controller fault.
    void controller_fault() noexcept {
        if (state_ == MotorCheckState::Running || state_ == MotorCheckState::Stopping)
            fail(MotorCheckFault::Controller);
    }
    bool set_feedback_timeout_us(std::uint64_t timeout_us) noexcept {
        if ((state_ != MotorCheckState::Idle && state_ != MotorCheckState::Complete &&
             state_ != MotorCheckState::Aborted) || timeout_us == 0) return false;
        io_.feedback_timeout_us = timeout_us;
        return true;
    }

    MotorCheckState state() const noexcept { return state_; }
    MotorCheckFault fault() const noexcept { return fault_; }
    bool stop_confirmed() const noexcept { return stop_confirmed_; }
    bool stop_unconfirmed() const noexcept { return stop_unconfirmed_; }
    std::uint32_t completed_runs() const noexcept { return completed_runs_; }
    std::uint8_t power_percent() const noexcept { return power_percent_; }
    std::uint8_t active_wheel() const noexcept { return active_wheel_; }

private:
    bool stop_all() noexcept;
    void fail(MotorCheckFault) noexcept;

    MotorCheckConfig config_;
    MotorCheckIo io_;
    MotorCheckState state_ = MotorCheckState::Disabled;
    MotorCheckFault fault_ = MotorCheckFault::None;
    std::uint64_t deadline_us_ = 0;
    std::uint64_t last_time_us_ = 0;
    std::uint64_t last_command_us_ = 0;
    std::uint64_t command_started_us_ = 0;
    std::uint64_t last_feedback_us_ = 0;
    std::uint64_t stop_started_us_ = 0;
    std::uint32_t completed_runs_ = 0;
    std::uint8_t last_successful_power_percent_ = 0;
    std::uint8_t power_percent_ = 0;
    std::uint8_t active_wheel_ = 0;
    bool seen_time_ = false;
    bool abort_pending_ = false;
    bool fault_pending_ = false;
    bool stop_confirmed_ = false;
    bool stop_unconfirmed_ = false;
};

}  // namespace adcs_runtime
