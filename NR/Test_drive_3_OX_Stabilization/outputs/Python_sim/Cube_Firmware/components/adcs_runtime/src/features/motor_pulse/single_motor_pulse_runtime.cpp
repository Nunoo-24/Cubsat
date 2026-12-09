#include "adcs_runtime/features/motor_pulse/single_motor_pulse_runtime.hpp"
#include "adcs_runtime/features/motor_check/motor_check_runtime.hpp"

#include <cmath>

namespace adcs_runtime {
namespace {
SingleMotorPulseConfig verified_config(const SingleMotorPulseConfig& requested,
                                       const MoteusMotorCheckOutput& output,
                                       bool battery_reader_available) {
    auto config = requested;
    config.profile_verified = config.profile_verified && output.configured();
    config.mapping_verified = config.mapping_verified && output.configured();
    config.output_limit_verified = config.output_limit_verified && output.configured() &&
        config.configured_slot >= 1 && config.configured_slot <= 3 &&
        std::isfinite(config.q_current_a) && config.q_current_a > 0.0 &&
        config.q_current_a <= output.safe_current_for_slot(config.configured_slot - 1);
    config.stop_behavior_verified = config.stop_behavior_verified && output.configured();
    config.battery_verified = config.battery_verified && battery_reader_available;
    return config;
}

const char* detail_for(const SingleMotorPulse& pulse) {
    switch (pulse.state()) {
        case SingleMotorPulseState::Disabled: return "One-shot hardware profile disabled";
        case SingleMotorPulseState::Idle: return "Ready; no pulse sent";
        case SingleMotorPulseState::Running: return "Configured slot pulse running";
        case SingleMotorPulseState::Stopping: return "Pulse ended; awaiting fresh stop feedback";
        case SingleMotorPulseState::Complete: return "One-second pulse complete; stop feedback confirmed";
        case SingleMotorPulseState::Aborted: return "Pulse aborted; stop feedback confirmed";
        case SingleMotorPulseState::Fault:
            return pulse.stop_unconfirmed() ? "Pulse fault; stop is unconfirmed" :
                pulse.stop_confirmed() ? "Pulse fault; stop feedback confirmed" : "Pulse fault";
    }
    return "Pulse state unavailable";
}
}

SingleMotorPulseRuntime::SingleMotorPulseRuntime(
        const SingleMotorPulseConfig& requested, MoteusMotorCheckOutput& output,
        std::atomic<bool>& link_lost, SemaphoreHandle_t output_lock,
        SemaphoreHandle_t state_lock, SemaphoreHandle_t stabilization_lock,
        std::uint64_t (*clock)(void*), void* clock_context,
        bool (*battery_ok)(void*, const SingleMotorPulseConfig&, std::uint64_t),
        void* battery_context)
    : config_(verified_config(requested, output, battery_ok != nullptr)), output_(output),
      sequencer_(config_, SingleMotorPulseIo{this, all_idle_cb, start_current_cb, stop_cb,
                                             stop_all_cb, feedback_cb}),
      link_lost_(link_lost), output_lock_(output_lock), state_lock_(state_lock),
      stabilization_lock_(stabilization_lock), clock_now_us_(clock),
      clock_context_(clock_context), battery_ok_(battery_ok), battery_context_(battery_context) {}

adcs_tmtc::MotorPulseHandler SingleMotorPulseRuntime::handler() {
    if (sequencer_.state() == SingleMotorPulseState::Disabled) return {};
    return {this, start_cb, abort_cb, status_cb, link_lost_cb};
}

void SingleMotorPulseRuntime::set_motor_check_runtime(MotorCheckRuntime* runtime) noexcept {
    motor_check_ = runtime;
}

void SingleMotorPulseRuntime::set_stabilization_runtime(StabilizationRuntime* runtime) noexcept {
    stabilization_ = runtime;
}

bool SingleMotorPulseRuntime::busy_unlocked() const noexcept {
    return sequencer_.state() == SingleMotorPulseState::Running ||
           sequencer_.state() == SingleMotorPulseState::Stopping;
}

bool SingleMotorPulseRuntime::actuator_busy() {
    if (!state_lock_ || xSemaphoreTake(state_lock_, pdMS_TO_TICKS(5)) != pdTRUE) return true;
    const bool busy = busy_unlocked() || (motor_check_ && motor_check_->busy_unlocked());
    xSemaphoreGive(state_lock_);
    return busy;
}

void SingleMotorPulseRuntime::poll(std::uint64_t now) {
    if (critical_latched_.load() && !critical_stop_complete_.load())
        (void)critical_shutdown();
    if (!state_lock_ || xSemaphoreTake(state_lock_, 0) != pdTRUE) return;
    if (critical_latched_.load()) {
        if (output_lock_ && xSemaphoreTake(output_lock_, 0) == pdTRUE) {
            if (sequencer_.state() == SingleMotorPulseState::Stopping)
                sequencer_.poll(now);
            const auto state = sequencer_.state();
            const bool stopped = state != SingleMotorPulseState::Running &&
                state != SingleMotorPulseState::Stopping &&
                state != SingleMotorPulseState::Fault &&
                (state == SingleMotorPulseState::Disabled ||
                 state == SingleMotorPulseState::Idle || sequencer_.stop_confirmed());
            if (battery_safe_.load() && critical_stop_complete_.load() && stopped) {
                critical_stop_complete_.store(false);
                critical_latched_.store(false);
            }
            xSemaphoreGive(output_lock_);
        }
        xSemaphoreGive(state_lock_);
        return;
    }
    const bool running = busy_unlocked();
    if (running && link_lost_.load() && sequencer_.state() == SingleMotorPulseState::Running) {
        if (output_lock_ && xSemaphoreTake(output_lock_, pdMS_TO_TICKS(5)) == pdTRUE) {
            sequencer_.link_lost();
            xSemaphoreGive(output_lock_);
        }
    }
    if (busy_unlocked() && output_lock_ && xSemaphoreTake(output_lock_, 0) == pdTRUE) {
        sequencer_.poll(now);
        xSemaphoreGive(output_lock_);
    }
    xSemaphoreGive(state_lock_);
}

bool SingleMotorPulseRuntime::critical_shutdown() noexcept {
    critical_latched_.store(true);
    battery_safe_.store(false);
    if (critical_stop_complete_.load()) return true;
    if (sequencer_.state() == SingleMotorPulseState::Disabled) {
        critical_stop_complete_.store(true);
        return true;
    }
    if (!state_lock_ || xSemaphoreTake(state_lock_, pdMS_TO_TICKS(20)) != pdTRUE) return false;
    if (!output_lock_ || xSemaphoreTake(output_lock_, pdMS_TO_TICKS(20)) != pdTRUE) {
        xSemaphoreGive(state_lock_);
        return false;
    }
    if (busy_unlocked()) sequencer_.abort();
    const bool stopped = output_.send_stop_all();
    critical_stop_complete_.store(stopped);
    xSemaphoreGive(output_lock_);
    xSemaphoreGive(state_lock_);
    return stopped;
}

bool SingleMotorPulseRuntime::start_cb(void* context, adcs_tmtc::MotorCheckStatus& status,
                                       adcs_tmtc::CommandReject& reject) {
    auto& self = *static_cast<SingleMotorPulseRuntime*>(context);
    if (self.critical_latched_.load()) {
        reject = adcs_tmtc::CommandReject::NotAllowedNow;
        return false;
    }
    if (!self.battery_safe_.load()) {
        reject = adcs_tmtc::CommandReject::NotAllowedNow;
        return false;
    }
    if (!self.stabilization_lock_ ||
        xSemaphoreTake(self.stabilization_lock_, pdMS_TO_TICKS(10)) != pdTRUE) {
        reject = adcs_tmtc::CommandReject::NotAllowedNow; return false;
    }
    if (self.stabilization_ && self.stabilization_->active_while_locked()) {
        xSemaphoreGive(self.stabilization_lock_);
        reject = adcs_tmtc::CommandReject::NotAllowedNow; return false;
    }
    if (!self.state_lock_ || xSemaphoreTake(self.state_lock_, pdMS_TO_TICKS(10)) != pdTRUE) {
        xSemaphoreGive(self.stabilization_lock_);
        reject = adcs_tmtc::CommandReject::NotAllowedNow; return false;
    }
    if ((self.motor_check_ && self.motor_check_->busy_unlocked()) ||
        !self.output_lock_ || xSemaphoreTake(self.output_lock_, pdMS_TO_TICKS(10)) != pdTRUE) {
        xSemaphoreGive(self.state_lock_); xSemaphoreGive(self.stabilization_lock_);
        reject = adcs_tmtc::CommandReject::NotAllowedNow; return false;
    }
    const bool was_link_lost = self.link_lost_.exchange(false);
    const bool started = self.clock_now_us_ &&
        self.sequencer_.start(self.clock_now_us_(self.clock_context_));
    if (!started && was_link_lost) self.link_lost_ = true;
    self.fill_status(status);
    xSemaphoreGive(self.output_lock_); xSemaphoreGive(self.state_lock_);
    xSemaphoreGive(self.stabilization_lock_);
    reject = started ? adcs_tmtc::CommandReject::None : adcs_tmtc::CommandReject::NotAllowedNow;
    return started;
}

bool SingleMotorPulseRuntime::abort_cb(void* context, adcs_tmtc::MotorCheckStatus& status,
                                       adcs_tmtc::CommandReject& reject) {
    auto& self = *static_cast<SingleMotorPulseRuntime*>(context);
    if (!self.state_lock_ || xSemaphoreTake(self.state_lock_, pdMS_TO_TICKS(10)) != pdTRUE) {
        reject = adcs_tmtc::CommandReject::NotAllowedNow; return false;
    }
    if (!self.busy_unlocked() || !self.output_lock_ ||
        xSemaphoreTake(self.output_lock_, pdMS_TO_TICKS(10)) != pdTRUE) {
        self.fill_status(status); xSemaphoreGive(self.state_lock_);
        reject = adcs_tmtc::CommandReject::NotAllowedNow; return false;
    }
    self.sequencer_.abort(); self.fill_status(status);
    xSemaphoreGive(self.output_lock_); xSemaphoreGive(self.state_lock_);
    reject = adcs_tmtc::CommandReject::None; return true;
}

bool SingleMotorPulseRuntime::status_cb(void* context, adcs_tmtc::MotorCheckStatus& status) {
    auto& self = *static_cast<SingleMotorPulseRuntime*>(context);
    if (!self.state_lock_ || xSemaphoreTake(self.state_lock_, pdMS_TO_TICKS(10)) != pdTRUE) return false;
    self.fill_status(status); xSemaphoreGive(self.state_lock_); return true;
}

void SingleMotorPulseRuntime::link_lost_cb(void* context) {
    auto& self = *static_cast<SingleMotorPulseRuntime*>(context);
    self.link_lost_ = true;
    if (!self.state_lock_ || xSemaphoreTake(self.state_lock_, pdMS_TO_TICKS(10)) != pdTRUE) return;
    if (self.busy_unlocked() && self.output_lock_ &&
        xSemaphoreTake(self.output_lock_, pdMS_TO_TICKS(10)) == pdTRUE) {
        self.sequencer_.link_lost(); xSemaphoreGive(self.output_lock_);
    }
    xSemaphoreGive(self.state_lock_);
}

bool SingleMotorPulseRuntime::all_idle_cb(void* context, std::uint64_t now) {
    auto& self = *static_cast<SingleMotorPulseRuntime*>(context);
    return self.output_.idle_feedback(now) == MotorCheckIo::Feedback::Healthy &&
        self.battery_ok_ && self.battery_ok_(self.battery_context_, self.config_, now);
}

bool SingleMotorPulseRuntime::start_current_cb(void* context, std::uint8_t slot,
                                               double current, std::uint32_t watchdog) {
    auto& self = *static_cast<SingleMotorPulseRuntime*>(context);
    return slot >= 1 && slot <= 3 &&
        self.output_.send_fixed_current(slot - 1, current, watchdog);
}

bool SingleMotorPulseRuntime::stop_cb(void* context, std::uint8_t slot) {
    auto& self = *static_cast<SingleMotorPulseRuntime*>(context);
    return slot >= 1 && slot <= 3 && self.output_.send_stop(slot - 1);
}

bool SingleMotorPulseRuntime::stop_all_cb(void* context) {
    return static_cast<SingleMotorPulseRuntime*>(context)->output_.send_stop_all();
}

SingleMotorPulseIo::Feedback SingleMotorPulseRuntime::feedback_cb(
        void* context, std::uint8_t slot, bool stopped, std::uint64_t after, std::uint64_t now) {
    auto& self = *static_cast<SingleMotorPulseRuntime*>(context);
    if (slot < 1 || slot > 3) return SingleMotorPulseIo::Feedback::Fault;
    const auto result = self.output_.slot_feedback(slot - 1, stopped ? 0 : 9, after, now);
    if (result == MotorCheckIo::Feedback::Fault) return SingleMotorPulseIo::Feedback::Fault;
    if (result == MotorCheckIo::Feedback::Waiting) return SingleMotorPulseIo::Feedback::Waiting;
    return stopped ? SingleMotorPulseIo::Feedback::StoppedHealthy :
                     SingleMotorPulseIo::Feedback::RunningHealthy;
}

void SingleMotorPulseRuntime::fill_status(adcs_tmtc::MotorCheckStatus& status) const {
    const auto state = sequencer_.state();
    status.state = (state == SingleMotorPulseState::Running || state == SingleMotorPulseState::Stopping) ?
        adcs_tmtc::MotorCheckWireState::Running :
        state == SingleMotorPulseState::Complete ? adcs_tmtc::MotorCheckWireState::Complete :
        state == SingleMotorPulseState::Aborted ? adcs_tmtc::MotorCheckWireState::Aborted :
        state == SingleMotorPulseState::Fault || state == SingleMotorPulseState::Disabled ?
            adcs_tmtc::MotorCheckWireState::Fault : adcs_tmtc::MotorCheckWireState::Idle;
    status.motor_number = (state == SingleMotorPulseState::Running ||
                           state == SingleMotorPulseState::Stopping) ? sequencer_.configured_slot() : 0;
    status.power_percent = 0;
    status.detail = detail_for(sequencer_);
}

}  // namespace adcs_runtime
