#include "adcs_runtime/features/motor_check/motor_check.hpp"

#include <limits>

// Sequences three time-bounded wheel checks and enforces abort/watchdog behavior.
namespace adcs_runtime {
namespace {
constexpr std::uint64_t kWheelSlotUs = 1'000'000;
constexpr std::uint64_t kRefreshUs = 50'000;
constexpr std::uint32_t kWatchdogUs = 100'000;
constexpr std::uint8_t kFirstPowerLimit = 10;
constexpr std::uint8_t kAbsolutePowerLimit = 50;
}

MotorCheck::MotorCheck(const MotorCheckConfig& config, MotorCheckIo io) noexcept
    : config_(config), io_(io) {
    const bool verified = config.profile_verified && config.mapping_verified &&
        config.output_limit_verified && config.stop_behavior_verified;
    if (verified && config.safe_max_percent > 0 && config.safe_max_percent <= kAbsolutePowerLimit &&
        io.set_power_percent && io.stop_wheel && io.preflight && io.feedback &&
        io.feedback_timeout_us > 0 && io.stop_confirmation_timeout_us > 0) {
        state_ = MotorCheckState::Idle;
    } else {
        state_ = MotorCheckState::Disabled;
        fault_ = MotorCheckFault::InvalidConfig;
    }
}

bool MotorCheck::start(std::uint8_t power, std::uint64_t now) noexcept {
    if (state_ != MotorCheckState::Idle && state_ != MotorCheckState::Complete &&
        state_ != MotorCheckState::Aborted) return false;
    const std::uint32_t progressive_limit = completed_runs_ == 0
        ? kFirstPowerLimit
        : static_cast<std::uint32_t>(last_successful_power_percent_) + kFirstPowerLimit;
    const auto allowed = static_cast<std::uint8_t>(
        progressive_limit < config_.safe_max_percent ? progressive_limit : config_.safe_max_percent);
    if (!power || power > allowed) {
        fault_ = MotorCheckFault::InvalidPower;
        return false;
    }
    if (seen_time_ && now < last_time_us_) {
        fail(MotorCheckFault::Clock);
        return false;
    }
    if (now > std::numeric_limits<std::uint64_t>::max() - kWheelSlotUs ||
        now > std::numeric_limits<std::uint64_t>::max() - kWatchdogUs ||
        now > std::numeric_limits<std::uint64_t>::max() - io_.feedback_timeout_us ||
        now > std::numeric_limits<std::uint64_t>::max() - io_.stop_confirmation_timeout_us) {
        fail(MotorCheckFault::Clock);
        return false;
    }
    if (io_.preflight(io_.context, now) != MotorCheckIo::Feedback::Healthy) {
        fault_ = MotorCheckFault::Feedback;
        return false;
    }
    seen_time_ = true;
    last_time_us_ = now;
    deadline_us_ = now + kWheelSlotUs;
    last_command_us_ = now;
    command_started_us_ = now;
    last_feedback_us_ = now;
    power_percent_ = power;
    active_wheel_ = 0;
    abort_pending_ = false;
    fault_pending_ = false;
    stop_confirmed_ = false;
    stop_unconfirmed_ = false;
    fault_ = MotorCheckFault::None;
    state_ = MotorCheckState::Running;
    if (!io_.set_power_percent(io_.context, active_wheel_, power_percent_, kWatchdogUs)) {
        fail(MotorCheckFault::Output);
        return false;
    }
    return true;
}

void MotorCheck::poll(std::uint64_t now) noexcept {
    if (state_ != MotorCheckState::Running && state_ != MotorCheckState::Stopping) return;
    if (now < last_time_us_) { fail(MotorCheckFault::Clock); return; }
    last_time_us_ = now;
    const bool stopping = state_ == MotorCheckState::Stopping;
    // The sequential commissioning check uses the controller's velocity
    // loop. Torque/current modes remain reserved for a separately reviewed
    // future feature.
    const auto feedback = io_.feedback(io_.context, active_wheel_, stopping ? 0 : 10,
                                       stopping ? stop_started_us_ : command_started_us_, now);
    if (feedback == MotorCheckIo::Feedback::Fault) {
        fail(stopping ? MotorCheckFault::Stop : MotorCheckFault::Feedback);
        return;
    }
    if (feedback == MotorCheckIo::Feedback::Healthy) last_feedback_us_ = now;
    if (feedback == MotorCheckIo::Feedback::Waiting &&
        (stopping ? now < stop_started_us_ ||
                        now - stop_started_us_ >= io_.stop_confirmation_timeout_us
                  : now < last_feedback_us_ ||
                        now - last_feedback_us_ >= io_.feedback_timeout_us)) {
        fail(stopping ? MotorCheckFault::Stop : MotorCheckFault::Feedback);
        return;
    }
    if (stopping) {
        if (feedback != MotorCheckIo::Feedback::Healthy) return;
        stop_confirmed_ = true;
        if (fault_pending_) {
            fault_pending_ = false;
            state_ = MotorCheckState::Fault;
            return;
        }
        if (abort_pending_) {
            abort_pending_ = false;
            state_ = MotorCheckState::Aborted;
            return;
        }
        if (active_wheel_ == 2) {
            last_successful_power_percent_ = power_percent_;
            ++completed_runs_;
            state_ = MotorCheckState::Complete;
            return;
        }
        ++active_wheel_;
        if (now > std::numeric_limits<std::uint64_t>::max() - kWheelSlotUs ||
            now > std::numeric_limits<std::uint64_t>::max() - kWatchdogUs) {
            fail(MotorCheckFault::Clock);
            return;
        }
        command_started_us_ = now;
        last_command_us_ = now;
        last_feedback_us_ = now;
        deadline_us_ = now + kWheelSlotUs;
        state_ = MotorCheckState::Running;
        if (!io_.set_power_percent(io_.context, active_wheel_, power_percent_, kWatchdogUs))
            fail(MotorCheckFault::Output);
        return;
    }
    if (now >= deadline_us_) {
        if (!io_.stop_wheel(io_.context, active_wheel_)) { fail(MotorCheckFault::Stop); return; }
        if (now > std::numeric_limits<std::uint64_t>::max() - io_.stop_confirmation_timeout_us) {
            fail(MotorCheckFault::Clock);
            return;
        }
        stop_started_us_ = now;
        last_feedback_us_ = now;
        state_ = MotorCheckState::Stopping;
        return;
    }
    if (now - last_command_us_ < kRefreshUs) return;
    // Never refresh after the moteus controller's watchdog could have expired.
    // A late scheduler fails closed instead of re-energizing a timed-out wheel.
    if (now - last_command_us_ >= kWatchdogUs) { fail(MotorCheckFault::Clock); return; }
    if (!io_.set_power_percent(io_.context, active_wheel_, power_percent_, kWatchdogUs)) {
        fail(MotorCheckFault::Output);
        return;
    }
    last_command_us_ = now;
}

bool MotorCheck::stop_all() noexcept {
    bool ok = true;
    for (std::uint8_t wheel = 0; wheel < 3; ++wheel)
        if (!io_.stop_wheel || !io_.stop_wheel(io_.context, wheel)) ok = false;
    return ok;
}

void MotorCheck::fail(MotorCheckFault fault) noexcept {
    if (state_ == MotorCheckState::Fault) return;
    // A second fault while confirming a previous fault cannot establish idle.
    // Keep the original cause and report the stop as unconfirmed separately.
    if (fault_pending_) {
        stop_unconfirmed_ = true;
        state_ = MotorCheckState::Fault;
        return;
    }
    if (state_ == MotorCheckState::Stopping && fault == MotorCheckFault::Stop) {
        fault_ = fault;
        stop_all(); // best effort if the original stop did not take effect
        stop_unconfirmed_ = true;
        state_ = MotorCheckState::Fault;
        return;
    }
    fault_ = fault;
    stop_confirmed_ = false;
    abort_pending_ = false;
    if (!stop_all() || fault == MotorCheckFault::Clock) {
        stop_unconfirmed_ = true;
        state_ = MotorCheckState::Fault;
        return;
    }
    // A stop frame is only a request. Preserve the fault cause while waiting
    // for a sample newer than this all-stop command.
    stop_started_us_ = last_time_us_;
    last_feedback_us_ = last_time_us_;
    fault_pending_ = true;
    state_ = MotorCheckState::Stopping;
}

void MotorCheck::abort() noexcept {
    if (state_ != MotorCheckState::Running && state_ != MotorCheckState::Stopping) return;
    if (abort_pending_) return;
    // A transmitted stop frame is a request. The poll path must see fresh idle
    // feedback from the selected wheel and all other controllers before ABORTED.
    if (!stop_all()) { fail(MotorCheckFault::Stop); return; }
    stop_started_us_ = last_time_us_;
    last_feedback_us_ = last_time_us_;
    stop_confirmed_ = false;
    abort_pending_ = true;
    state_ = MotorCheckState::Stopping;
}

}  // namespace adcs_runtime
