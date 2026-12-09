#include "adcs_runtime/features/motor_pulse/single_motor_pulse.hpp"

#include <cmath>
#include <limits>

namespace adcs_runtime {
namespace {
constexpr std::uint64_t kPulseDurationUs = 1'000'000;
constexpr std::uint64_t kRefreshPeriodUs = 50'000;
constexpr std::uint32_t kControllerWatchdogUs = 100'000;
constexpr double kCurrentCeilingA = 2.5;
}

SingleMotorPulse::SingleMotorPulse(const SingleMotorPulseConfig& config,
                                   SingleMotorPulseIo io) noexcept
    : config_(config), io_(io) {
    const bool valid = config.profile_verified && config.mapping_verified && config.battery_verified &&
        config.output_limit_verified && config.stop_behavior_verified &&
        config.configured_slot >= 1 && config.configured_slot <= 3 &&
        std::isfinite(config.q_current_a) && config.q_current_a > 0.0 &&
        config.q_current_a <= kCurrentCeilingA &&
        std::isfinite(config.minimum_battery_voltage_v) && config.minimum_battery_voltage_v > 0.0 &&
        std::isfinite(config.maximum_battery_voltage_v) &&
        config.maximum_battery_voltage_v > config.minimum_battery_voltage_v &&
        config.battery_max_age_us > 0 &&
        config.feedback_timeout_us > 0 && config.stop_confirmation_timeout_us > 0 &&
        io.all_idle && io.start_fixed_current && io.stop_selected && io.stop_all && io.feedback;
    if (valid) state_ = SingleMotorPulseState::Idle;
    else {
        state_ = SingleMotorPulseState::Disabled;
        fault_ = SingleMotorPulseFault::InvalidProfile;
    }
}

bool SingleMotorPulse::start(std::uint64_t now) noexcept {
    if (state_ != SingleMotorPulseState::Idle || started_once_) return false;
    if (now > std::numeric_limits<std::uint64_t>::max() - kPulseDurationUs ||
        now > std::numeric_limits<std::uint64_t>::max() - config_.feedback_timeout_us ||
        now > std::numeric_limits<std::uint64_t>::max() - config_.stop_confirmation_timeout_us ||
        (seen_time_ && now < last_poll_us_)) {
        fail(SingleMotorPulseFault::Clock, now);
        return false;
    }
    if (!io_.all_idle(io_.context, now)) {
        fault_ = SingleMotorPulseFault::Preflight;
        return false;
    }
    start_us_ = last_feedback_us_ = last_poll_us_ = last_command_us_ = now;
    stop_confirmed_ = stop_unconfirmed_ = false;
    fault_ = SingleMotorPulseFault::None;
    seen_time_ = true;
    started_once_ = true;
    state_ = SingleMotorPulseState::Running;
    if (!io_.start_fixed_current(io_.context, config_.configured_slot,
                                 config_.q_current_a,
                                 static_cast<std::uint32_t>(
                                     kControllerWatchdogUs < kPulseDurationUs ?
                                     kControllerWatchdogUs : kPulseDurationUs))) {
        fail(SingleMotorPulseFault::Output, now);
        return false;
    }
    return true;
}

void SingleMotorPulse::poll(std::uint64_t now) noexcept {
    if (state_ != SingleMotorPulseState::Running &&
        state_ != SingleMotorPulseState::Stopping) return;
    if (now < last_poll_us_) {
        fail(SingleMotorPulseFault::Clock, last_poll_us_);
        return;
    }
    last_poll_us_ = now;

    const bool stopping = state_ == SingleMotorPulseState::Stopping;
    const auto feedback = io_.feedback(io_.context, config_.configured_slot,
                                       stopping, stopping ? stop_us_ : start_us_, now);
    if (feedback == SingleMotorPulseIo::Feedback::Fault) {
        fail(stopping ? SingleMotorPulseFault::Stop : SingleMotorPulseFault::Feedback, now);
        return;
    }
    if ((!stopping && feedback == SingleMotorPulseIo::Feedback::RunningHealthy) ||
        (stopping && feedback == SingleMotorPulseIo::Feedback::StoppedHealthy))
        last_feedback_us_ = now;

    if (stopping) {
        if (feedback == SingleMotorPulseIo::Feedback::StoppedHealthy) {
            stop_confirmed_ = true;
            state_ = stop_result_;
            return;
        }
        if (now < stop_us_ || now - stop_us_ >= config_.stop_confirmation_timeout_us) {
            stop_unconfirmed_ = true;
            state_ = SingleMotorPulseState::Fault;
            if (fault_ == SingleMotorPulseFault::None) fault_ = SingleMotorPulseFault::Stop;
        }
        return;
    }

    if (feedback == SingleMotorPulseIo::Feedback::Waiting &&
        (now < last_feedback_us_ || now - last_feedback_us_ >= config_.feedback_timeout_us)) {
        fail(SingleMotorPulseFault::Feedback, now);
        return;
    }

    if (now - start_us_ >= kPulseDurationUs) {
        begin_stop(SingleMotorPulseState::Complete, SingleMotorPulseFault::None, now);
        return;
    }

    if (now - last_feedback_us_ >= config_.feedback_timeout_us) {
        fail(SingleMotorPulseFault::Feedback, now);
        return;
    }
    if (now - last_command_us_ < kRefreshPeriodUs) return;
    // Keep an independent moteus watchdog alive while the Cube task is healthy.
    // A missed refresh fails closed; it is never caught up with a late command.
    const std::uint64_t since_command = now - last_command_us_;
    if (since_command >= kControllerWatchdogUs) {
        fail(SingleMotorPulseFault::Clock, now);
        return;
    }
    const std::uint64_t elapsed_pulse = now - start_us_;
    const std::uint64_t remaining_pulse = kPulseDurationUs - elapsed_pulse;
    const auto watchdog_us = static_cast<std::uint32_t>(
        remaining_pulse < kControllerWatchdogUs ? remaining_pulse : kControllerWatchdogUs);
    if (watchdog_us == 0) {
        begin_stop(SingleMotorPulseState::Complete, SingleMotorPulseFault::None, now);
        return;
    }
    if (!io_.start_fixed_current(io_.context, config_.configured_slot,
                                 config_.q_current_a, watchdog_us))
        fail(SingleMotorPulseFault::Output, now);
    else
        last_command_us_ = now;
}

void SingleMotorPulse::begin_stop(SingleMotorPulseState terminal,
                                  SingleMotorPulseFault reason,
                                  std::uint64_t now) noexcept {
    fault_ = reason;
    stop_confirmed_ = false;
    stop_unconfirmed_ = false;
    if (!io_.stop_selected(io_.context, config_.configured_slot) ||
        now > std::numeric_limits<std::uint64_t>::max() - config_.stop_confirmation_timeout_us) {
        io_.stop_all(io_.context);
        stop_unconfirmed_ = true;
        state_ = SingleMotorPulseState::Fault;
        if (fault_ == SingleMotorPulseFault::None) fault_ = SingleMotorPulseFault::Stop;
        return;
    }
    stop_us_ = now;
    last_poll_us_ = now;
    stop_result_ = terminal;
    state_ = SingleMotorPulseState::Stopping;
}

void SingleMotorPulse::fail(SingleMotorPulseFault reason, std::uint64_t now) noexcept {
    if (state_ == SingleMotorPulseState::Fault) return;
    if (state_ == SingleMotorPulseState::Stopping) {
        fault_ = reason;
        io_.stop_all(io_.context);
        stop_unconfirmed_ = true;
        state_ = SingleMotorPulseState::Fault;
        return;
    }
    begin_stop(SingleMotorPulseState::Fault, reason, now);
}

void SingleMotorPulse::abort() noexcept {
    if (state_ == SingleMotorPulseState::Stopping) {
        stop_result_ = SingleMotorPulseState::Aborted;
        return;
    }
    if (state_ != SingleMotorPulseState::Running) return;
    begin_stop(SingleMotorPulseState::Aborted, SingleMotorPulseFault::None, last_poll_us_);
}

void SingleMotorPulse::link_lost() noexcept {
    if (state_ != SingleMotorPulseState::Running &&
        state_ != SingleMotorPulseState::Stopping) return;
    fault_ = SingleMotorPulseFault::LinkLost;
    if (!io_.stop_all(io_.context)) {
        stop_unconfirmed_ = true;
        state_ = SingleMotorPulseState::Fault;
        return;
    }
    stop_us_ = last_poll_us_;
    stop_result_ = SingleMotorPulseState::Fault;
    state_ = SingleMotorPulseState::Stopping;
}

}  // namespace adcs_runtime
