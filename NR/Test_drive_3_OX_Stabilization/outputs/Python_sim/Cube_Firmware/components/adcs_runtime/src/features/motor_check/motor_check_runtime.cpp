#include "adcs_runtime/features/motor_check/motor_check_runtime.hpp"
#include "adcs_runtime/features/motor_pulse/single_motor_pulse_runtime.hpp"

#include "freertos/FreeRTOS.h"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>

namespace adcs_runtime {
namespace {
constexpr std::uint64_t kRpmCommandRefreshUs = 50'000;
constexpr std::uint64_t kRpmHostLeaseUs = 300'000;
constexpr std::uint32_t kRpmControllerWatchdogUs = 100'000;
std::uint64_t deadline_after(std::uint64_t start, std::uint64_t duration) noexcept {
    return start > std::numeric_limits<std::uint64_t>::max() - duration ?
        std::numeric_limits<std::uint64_t>::max() : start + duration;
}
const char* fault_status_detail(MotorCheckFault fault, bool stop_confirmed) {
    switch (fault) {
        case MotorCheckFault::Clock:
            return stop_confirmed ? "Clock fault; idle feedback confirmed" :
                "Clock fault; stop not confirmed";
        case MotorCheckFault::Output:
            return stop_confirmed ? "Output fault; idle feedback confirmed" :
                "Output fault; stop not confirmed";
        case MotorCheckFault::Stop:
            return "Stop fault; stop not confirmed";
        case MotorCheckFault::Controller:
            return stop_confirmed ? "Controller fault; idle feedback confirmed" :
                "Controller fault; stop not confirmed";
        case MotorCheckFault::Feedback:
            return stop_confirmed ? "Feedback fault; idle feedback confirmed" :
                "Feedback fault; stop not confirmed";
        default:
            return stop_confirmed ? "Motor check fault; idle feedback confirmed" :
                "Motor check fault; stop not confirmed";
    }
}
}  // namespace

MotorCheckRuntime::MotorCheckRuntime(const MoteusMotorCheckProfile& profile,
                                    MotorCheckCanOutput can, std::atomic<bool>& link_lost,
                                    SemaphoreHandle_t output_lock, SemaphoreHandle_t state_lock,
                                    SemaphoreHandle_t stabilization_lock,
                                    bool enable_motor_check, bool enable_wheel_rpm)
    : output(profile, can), sequencer(output.sequencer_config(), output.io()),
      clock_(can), link_lost_(link_lost), output_lock_(output_lock),
      state_lock_(state_lock), stabilization_lock_(stabilization_lock),
      enable_motor_check_(enable_motor_check), enable_wheel_rpm_(enable_wheel_rpm) {}

adcs_tmtc::MotorCheckHandler MotorCheckRuntime::handler() {
    if (!enable_motor_check_ || !output.velocity_configured()) return {};
    return {this, output.safe_max_percent(), start_cb, abort_cb, status_cb, link_lost_cb};
}

adcs_tmtc::WheelRpmHandler MotorCheckRuntime::wheel_rpm_handler() {
    if (!enable_wheel_rpm_ || !output.velocity_configured()) return {};
    adcs_tmtc::WheelRpmHandler handler;
    handler.context = this;
    handler.maximum_rpm = output.maximum_wheel_rpm();
    handler.commandable_wheel_mask = output.commandable_wheel_mask();
    handler.set_target = wheel_rpm_set_cb;
    handler.stop_all = wheel_rpm_stop_cb;
    handler.link_lost = wheel_rpm_link_lost_cb;
    handler.minimum_feedback_timeout_ms = adcs::kMotorFeedbackTimeoutMinMs;
    handler.maximum_feedback_timeout_ms = adcs::kMotorFeedbackTimeoutMaxMs;
    handler.get_feedback_timeout = wheel_feedback_timeout_get_cb;
    handler.set_feedback_timeout = wheel_feedback_timeout_set_cb;
    handler.last_rejection_detail = wheel_rpm_rejection_detail_cb;
    return handler;
}

void MotorCheckRuntime::set_stabilization_runtime(StabilizationRuntime* runtime) noexcept {
    stabilization_ = runtime;
}

void MotorCheckRuntime::set_single_motor_pulse_runtime(SingleMotorPulseRuntime* runtime) noexcept {
    single_pulse_ = runtime;
}

bool MotorCheckRuntime::busy_unlocked() const noexcept {
    const bool own_busy = sequencer.state() == MotorCheckState::Running ||
                          sequencer.state() == MotorCheckState::Stopping;
    return own_busy || direct_rpm_active_ || direct_rpm_stopping_ ||
           (single_pulse_ && single_pulse_->busy_unlocked());
}

bool MotorCheckRuntime::actuator_busy() {
    if (!state_lock_ || xSemaphoreTake(state_lock_, pdMS_TO_TICKS(5)) != pdTRUE) return true;
    const bool busy = busy_unlocked();
    xSemaphoreGive(state_lock_);
    return busy;
}

void MotorCheckRuntime::poll(std::uint64_t now) {
    // This poll is called from both the observation and network tasks. Either
    // caller may capture its timestamp, then be delayed while another task
    // accepts a new RPM command. Never compare that older caller timestamp to
    // the command's start time: doing so falsely looks like a clock rollback
    // and trips the active-feedback stale stop immediately.
    if (clock_.now_us) {
        const auto current_now = clock_.now_us(clock_.context);
        if (current_now > now) now = current_now;
    }
    if (critical_latched_.load()) {
        if (!critical_stop_complete_.load()) (void)critical_shutdown();
        if (xSemaphoreTake(state_lock_, 0) != pdTRUE) return;
        bool output_locked = false;
        if (xSemaphoreTake(output_lock_, 0) == pdTRUE) {
            output_locked = true;
            if (sequencer.state() == MotorCheckState::Stopping) sequencer.poll(now);
            if (direct_rpm_stopping_) {
                const auto stopped = output.slot_feedback(direct_rpm_wheel_, 0,
                                                           direct_rpm_stop_started_us_, now);
                if (stopped == MotorCheckIo::Feedback::Healthy) {
                    confirm_direct_rpm_stop();
                } else if (stopped == MotorCheckIo::Feedback::Fault ||
                           now >= direct_rpm_feedback_deadline_us_) {
                    direct_rpm_stopping_ = false;
                    latch_direct_rpm_fault(stopped == MotorCheckIo::Feedback::Fault ?
                        output.feedback_detail(false, direct_rpm_wheel_, 0,
                            direct_rpm_stop_started_us_, now) : "STOP_CONFIRMATION_TIMEOUT");
                    (void)output.send_stop_all();
                }
            }
            xSemaphoreGive(output_lock_);
        }
        if (output_locked) rearm_after_critical_if_stopped();
        xSemaphoreGive(state_lock_);
        return;
    }
    if (xSemaphoreTake(state_lock_, 0) != pdTRUE) return;
    if (critical_latched_.load()) {
        xSemaphoreGive(state_lock_);
        if (!critical_stop_complete_.load()) (void)critical_shutdown();
        return;
    }
    if (link_lost_.load()) {
        if (sequencer.state() == MotorCheckState::Running &&
            xSemaphoreTake(output_lock_, pdMS_TO_TICKS(5)) == pdTRUE) {
            sequencer.link_lost();
            xSemaphoreGive(output_lock_);
        }
        // Never refresh current after disconnect. Keep reading the existing
        // snapshot while stopping so the result can be confirmed or faulted.
        if (sequencer.state() == MotorCheckState::Stopping &&
            xSemaphoreTake(output_lock_, 0) == pdTRUE) {
            sequencer.poll(now);
            xSemaphoreGive(output_lock_);
        }
        if (direct_rpm_active_ && xSemaphoreTake(output_lock_, 0) == pdTRUE) {
            (void)output.send_stop_all();
            direct_rpm_active_ = false;
            direct_rpm_target_ = 0.0;
            direct_rpm_stopping_ = true;
            direct_rpm_stop_started_us_ = clock_.now_us(clock_.context);
            direct_rpm_feedback_deadline_us_ = deadline_after(
                direct_rpm_stop_started_us_, output.stop_confirmation_timeout_us());
            xSemaphoreGive(output_lock_);
        }
        if (direct_rpm_stopping_ && xSemaphoreTake(output_lock_, 0) == pdTRUE) {
            const auto stopped = output.slot_feedback(direct_rpm_wheel_, 0,
                                                       direct_rpm_stop_started_us_, now);
            if (stopped == MotorCheckIo::Feedback::Healthy) {
                confirm_direct_rpm_stop();
            } else if (stopped == MotorCheckIo::Feedback::Fault ||
                       now >= direct_rpm_feedback_deadline_us_) {
                direct_rpm_stopping_ = false;
                latch_direct_rpm_fault(stopped == MotorCheckIo::Feedback::Fault ?
                    output.feedback_detail(false, direct_rpm_wheel_, 0,
                        direct_rpm_stop_started_us_, now) : "STOP_CONFIRMATION_TIMEOUT");
                (void)output.send_stop_all();
            }
            xSemaphoreGive(output_lock_);
        }
        xSemaphoreGive(state_lock_);
        return;
    }
    if (!critical_latched_.load() && (sequencer.state() == MotorCheckState::Running ||
         sequencer.state() == MotorCheckState::Stopping) &&
        xSemaphoreTake(output_lock_, 0) == pdTRUE) {
        sequencer.poll(now);
        xSemaphoreGive(output_lock_);
    }
    if (!critical_latched_.load() && (direct_rpm_active_ || direct_rpm_stopping_) &&
        xSemaphoreTake(output_lock_, 0) == pdTRUE) {
        if (direct_rpm_stopping_) {
            const auto stopped = output.slot_feedback(direct_rpm_wheel_, 0,
                                                       direct_rpm_stop_started_us_, now);
            if (stopped == MotorCheckIo::Feedback::Healthy) {
                confirm_direct_rpm_stop();
            } else if (stopped == MotorCheckIo::Feedback::Fault ||
                       now >= direct_rpm_feedback_deadline_us_) {
                direct_rpm_stopping_ = false;
                latch_direct_rpm_fault(stopped == MotorCheckIo::Feedback::Fault ?
                    output.feedback_detail(false, direct_rpm_wheel_, 0,
                        direct_rpm_stop_started_us_, now) : "STOP_CONFIRMATION_TIMEOUT");
                (void)output.send_stop_all();
            }
        } else {
            const auto feedback = output.slot_feedback(direct_rpm_wheel_, 10, 0, now);
            const auto sample_us = clock_.feedback_timestamp_us ?
                clock_.feedback_timestamp_us(clock_.context, direct_rpm_wheel_) :
                (feedback == MotorCheckIo::Feedback::Healthy ? now : 0);
            if (feedback == MotorCheckIo::Feedback::Healthy && sample_us > 0) {
                direct_rpm_feedback_seen_ = true;
                direct_rpm_last_feedback_timestamp_us_ = sample_us;
                direct_rpm_feedback_deadline_us_ = deadline_after(
                    sample_us, output.feedback_max_age_us());
            }
            const bool lease_expired = now >= direct_rpm_lease_until_us_;
            const bool stale_feedback = feedback == MotorCheckIo::Feedback::Waiting &&
                (now < direct_rpm_started_us_ ||
                 (!direct_rpm_feedback_seen_ &&
                  now - direct_rpm_started_us_ > output.feedback_max_age_us()) ||
                 (direct_rpm_feedback_seen_ && now > direct_rpm_feedback_deadline_us_));
            if (feedback == MotorCheckIo::Feedback::Fault || stale_feedback || lease_expired) {
                if (feedback == MotorCheckIo::Feedback::Fault || stale_feedback)
                    latch_direct_rpm_fault(feedback == MotorCheckIo::Feedback::Fault ?
                        output.feedback_detail(false, direct_rpm_wheel_, 10, 0, now) :
                        "ACTIVE_RPM_FEEDBACK_STALE");
                (void)output.send_stop_all();
                direct_rpm_active_ = false;
                direct_rpm_target_ = 0.0;
                direct_rpm_stopping_ = true;
                direct_rpm_stop_started_us_ = clock_.now_us(clock_.context);
                direct_rpm_feedback_deadline_us_ = deadline_after(
                    direct_rpm_stop_started_us_, output.stop_confirmation_timeout_us());
            } else if (now >= direct_rpm_last_command_us_ &&
                       now - direct_rpm_last_command_us_ >= kRpmCommandRefreshUs) {
                if (!output.send_velocity_target(direct_rpm_wheel_, direct_rpm_target_,
                                                 kRpmControllerWatchdogUs)) {
                    latch_direct_rpm_fault(output.last_output_detail());
                    (void)output.send_stop_all();
                    direct_rpm_active_ = false;
                    direct_rpm_target_ = 0.0;
                    direct_rpm_stopping_ = true;
                    direct_rpm_stop_started_us_ = clock_.now_us(clock_.context);
                    direct_rpm_feedback_deadline_us_ = deadline_after(
                        direct_rpm_stop_started_us_, output.stop_confirmation_timeout_us());
                } else {
                    direct_rpm_last_command_us_ = clock_.now_us(clock_.context);
                }
            }
        }
        xSemaphoreGive(output_lock_);
    }
    xSemaphoreGive(state_lock_);
}

bool MotorCheckRuntime::critical_shutdown() noexcept {
    critical_latched_.store(true);
    battery_safe_.store(false);
    if (critical_stop_complete_.load()) return true;
    if (!output.configured() && !output.velocity_configured()) {
        critical_stop_complete_.store(true);
        return true;
    }
    if (!state_lock_ || xSemaphoreTake(state_lock_, pdMS_TO_TICKS(20)) != pdTRUE) return false;
    if (!output_lock_ || xSemaphoreTake(output_lock_, pdMS_TO_TICKS(20)) != pdTRUE) {
        xSemaphoreGive(state_lock_);
        return false;
    }
    // Preserve an unrelated motor/feedback fault. Battery recovery may clear
    // only the fault introduced by this battery stop, never a stop/feedback
    // fault that was already present.
    if (!direct_rpm_faulted_) latch_direct_rpm_fault("CRITICAL_BATTERY_SHUTDOWN");
    direct_rpm_active_ = false;
    direct_rpm_target_ = 0.0;
    direct_rpm_stopping_ = true;
    direct_rpm_stop_started_us_ = clock_.now_us(clock_.context);
    direct_rpm_feedback_deadline_us_ = deadline_after(
        direct_rpm_stop_started_us_, output.stop_confirmation_timeout_us());
    if (sequencer.state() == MotorCheckState::Running ||
        sequencer.state() == MotorCheckState::Stopping) sequencer.abort();
    const bool stopped = output.send_stop_all();
    critical_stop_complete_.store(stopped);
    xSemaphoreGive(output_lock_);
    xSemaphoreGive(state_lock_);
    return stopped;
}

void MotorCheckRuntime::rearm_after_critical_if_stopped() noexcept {
    if (!critical_latched_.load() || !battery_safe_.load() ||
        !critical_stop_complete_.load() || direct_rpm_stopping_ ||
        sequencer.state() == MotorCheckState::Running ||
        sequencer.state() == MotorCheckState::Stopping ||
        sequencer.state() == MotorCheckState::Fault) return;
    if (sequencer.state() == MotorCheckState::Aborted && !sequencer.stop_confirmed()) return;
    if ((output.configured() || output.velocity_configured()) &&
        (!direct_rpm_faulted_ || !direct_rpm_fault_detail_ ||
         std::strcmp(direct_rpm_fault_detail_, "CRITICAL_BATTERY_SHUTDOWN") != 0)) return;

    direct_rpm_faulted_ = false;
    direct_rpm_fault_detail_ = "NONE";
    critical_stop_complete_.store(false);
    critical_latched_.store(false);
}

bool MotorCheckRuntime::wheel_rpm_set_cb(void* context, std::uint8_t wheel, double rpm,
                                         adcs_tmtc::CommandReject& reject) {
    // TMTC wheel_index is one-based (X=1, Y=2, Z=3); profile arrays are
    // zero-based. Convert once at this boundary so X maps to profile slot 0.
    if (wheel < 1 || wheel > 3) {
        reject = adcs_tmtc::CommandReject::OutOfRange;
        return false;
    }
    return static_cast<MotorCheckRuntime*>(context)->set_wheel_rpm(
        static_cast<std::uint8_t>(wheel - 1), rpm, reject);
}

void MotorCheckRuntime::latch_direct_rpm_fault(const char* detail) noexcept {
    direct_rpm_faulted_ = true;
    direct_rpm_rearm_requested_ = false;
    direct_rpm_fault_detail_ = detail ? detail : "DIRECT_RPM_FAULT_DETAIL_UNAVAILABLE";
}

void MotorCheckRuntime::confirm_direct_rpm_stop() noexcept {
    direct_rpm_stopping_ = false;
    // A prior direct-RPM timeout remains latched until an explicit STOP has
    // been acknowledged by the CAN output and fresh measured stop feedback is
    // healthy. Critical-battery faults are cleared only by the battery
    // recovery path above.
    if (direct_rpm_rearm_requested_ && !critical_latched_.load() &&
        direct_rpm_faulted_ && direct_rpm_fault_detail_ &&
        std::strcmp(direct_rpm_fault_detail_, "CRITICAL_BATTERY_SHUTDOWN") != 0) {
        direct_rpm_faulted_ = false;
        direct_rpm_fault_detail_ = "NONE";
    }
    direct_rpm_rearm_requested_ = false;
}

const char* MotorCheckRuntime::wheel_rpm_rejection_detail_cb(void* context) {
    return static_cast<MotorCheckRuntime*>(context)->wheel_rpm_rejection_detail_;
}

bool MotorCheckRuntime::wheel_rpm_stop_cb(void* context, adcs_tmtc::CommandReject& reject) {
    return static_cast<MotorCheckRuntime*>(context)->stop_wheel_rpm(reject);
}

void MotorCheckRuntime::wheel_rpm_link_lost_cb(void* context) {
    auto& self = *static_cast<MotorCheckRuntime*>(context);
    self.link_lost_.store(true);
    if (xSemaphoreTake(self.state_lock_, pdMS_TO_TICKS(10)) != pdTRUE) return;
    if (self.direct_rpm_active_ &&
        xSemaphoreTake(self.output_lock_, pdMS_TO_TICKS(10)) == pdTRUE) {
        (void)self.output.send_stop_all();
        self.direct_rpm_active_ = false;
        self.direct_rpm_target_ = 0.0;
        self.direct_rpm_stopping_ = true;
        self.direct_rpm_stop_started_us_ = self.clock_.now_us(self.clock_.context);
        self.direct_rpm_feedback_deadline_us_ = deadline_after(
            self.direct_rpm_stop_started_us_, self.output.stop_confirmation_timeout_us());
        xSemaphoreGive(self.output_lock_);
    }
    xSemaphoreGive(self.state_lock_);
}

bool MotorCheckRuntime::wheel_feedback_timeout_get_cb(
        void* context, std::uint16_t& timeout_ms, adcs_tmtc::CommandReject& reject) {
    auto& self = *static_cast<MotorCheckRuntime*>(context);
    if (!self.state_lock_ || xSemaphoreTake(self.state_lock_, pdMS_TO_TICKS(10)) != pdTRUE) {
        reject = adcs_tmtc::CommandReject::NotAllowedNow;
        return false;
    }
    timeout_ms = static_cast<std::uint16_t>(self.output.feedback_max_age_us() / 1000ULL);
    xSemaphoreGive(self.state_lock_);
    reject = adcs_tmtc::CommandReject::None;
    return true;
}

bool MotorCheckRuntime::wheel_feedback_timeout_set_cb(
        void* context, std::uint16_t requested_ms, std::uint16_t& applied_ms,
        adcs_tmtc::CommandReject& reject) {
    return static_cast<MotorCheckRuntime*>(context)->set_feedback_timeout(
        requested_ms, applied_ms, reject);
}

bool MotorCheckRuntime::set_feedback_timeout(std::uint16_t requested_ms,
        std::uint16_t& applied_ms, adcs_tmtc::CommandReject& reject) {
    if (!enable_wheel_rpm_ || !output.velocity_configured()) {
        reject = adcs_tmtc::CommandReject::Unsupported;
        return false;
    }
    if (requested_ms < adcs::kMotorFeedbackTimeoutMinMs ||
        requested_ms > adcs::kMotorFeedbackTimeoutMaxMs) {
        reject = adcs_tmtc::CommandReject::OutOfRange;
        return false;
    }
    if (!state_lock_ || xSemaphoreTake(state_lock_, pdMS_TO_TICKS(10)) != pdTRUE) {
        reject = adcs_tmtc::CommandReject::NotAllowedNow;
        return false;
    }
    if (busy_unlocked() || critical_latched_.load() || !battery_safe_.load() ||
        direct_rpm_faulted_ || link_lost_.load() || !output_lock_ ||
        xSemaphoreTake(output_lock_, pdMS_TO_TICKS(10)) != pdTRUE) {
        xSemaphoreGive(state_lock_);
        reject = adcs_tmtc::CommandReject::NotAllowedNow;
        return false;
    }
    const auto timeout_us = static_cast<std::uint64_t>(requested_ms) * 1000ULL;
    const bool poller_updated = clock_.set_feedback_freshness_us &&
        clock_.set_feedback_freshness_us(clock_.context, timeout_us);
    const bool output_updated = poller_updated && output.set_feedback_max_age_us(timeout_us);
    const bool sequencer_updated = output_updated && sequencer.set_feedback_timeout_us(timeout_us);
    if (sequencer_updated) applied_ms = requested_ms;
    xSemaphoreGive(output_lock_);
    xSemaphoreGive(state_lock_);
    reject = sequencer_updated ? adcs_tmtc::CommandReject::None :
                                 adcs_tmtc::CommandReject::NotAllowedNow;
    return sequencer_updated;
}

bool MotorCheckRuntime::set_wheel_rpm(std::uint8_t wheel, double rpm,
                                      adcs_tmtc::CommandReject& reject) {
    wheel_rpm_rejection_detail_ = "none";
    if (!enable_wheel_rpm_ || !output.velocity_configured()) {
        wheel_rpm_rejection_detail_ = "RPM_FEATURE_OR_VELOCITY_PROFILE_DISABLED";
        reject = adcs_tmtc::CommandReject::Unsupported;
        return false;
    }
    if (critical_latched_.load()) {
        wheel_rpm_rejection_detail_ = "BATTERY_CRITICAL_LATCHED";
        reject = adcs_tmtc::CommandReject::NotAllowedNow;
        return false;
    }
    if (!battery_safe_.load()) {
        wheel_rpm_rejection_detail_ = "BATTERY_NOT_CONFIRMED_SAFE";
        reject = adcs_tmtc::CommandReject::NotAllowedNow;
        return false;
    }
    if (direct_rpm_faulted_) {
        wheel_rpm_rejection_detail_ = direct_rpm_fault_detail_;
        reject = adcs_tmtc::CommandReject::NotAllowedNow;
        return false;
    }
    if (!output.wheel_allowed(wheel)) {
        wheel_rpm_rejection_detail_ = "REQUESTED_WHEEL_NOT_ENABLED_BY_PROFILE";
        reject = adcs_tmtc::CommandReject::NotAllowedNow;
        return false;
    }
    if (!std::isfinite(rpm) || std::abs(rpm) > output.maximum_wheel_rpm()) {
        wheel_rpm_rejection_detail_ = "TARGET_NONFINITE_OR_ABOVE_PROFILE_LIMIT";
        reject = std::abs(rpm) > output.maximum_wheel_rpm() ?
            adcs_tmtc::CommandReject::OutOfRange : adcs_tmtc::CommandReject::NotAllowedNow;
        return false;
    }
    if (!stabilization_lock_ ||
        xSemaphoreTake(stabilization_lock_, pdMS_TO_TICKS(10)) != pdTRUE) {
        wheel_rpm_rejection_detail_ = "STABILIZATION_LOCK_TIMEOUT";
        reject = adcs_tmtc::CommandReject::NotAllowedNow;
        return false;
    }
    const bool stabilization_active = stabilization_ && stabilization_->active_while_locked();
    if (stabilization_active ||
        xSemaphoreTake(state_lock_, pdMS_TO_TICKS(10)) != pdTRUE) {
        wheel_rpm_rejection_detail_ = stabilization_active ?
            "STABILIZATION_ACTIVE" : "MOTOR_STATE_LOCK_TIMEOUT";
        xSemaphoreGive(stabilization_lock_);
        reject = adcs_tmtc::CommandReject::NotAllowedNow;
        return false;
    }
    if (xSemaphoreTake(output_lock_, pdMS_TO_TICKS(10)) != pdTRUE) {
        wheel_rpm_rejection_detail_ = "MOTOR_OUTPUT_LOCK_TIMEOUT";
        xSemaphoreGive(state_lock_);
        xSemaphoreGive(stabilization_lock_);
        reject = adcs_tmtc::CommandReject::NotAllowedNow;
        return false;
    }
    const bool busy = sequencer.state() == MotorCheckState::Running ||
        sequencer.state() == MotorCheckState::Stopping || direct_rpm_stopping_ ||
        (single_pulse_ && single_pulse_->busy_unlocked()) ||
        (direct_rpm_active_ && direct_rpm_wheel_ != wheel);
    const auto now = clock_.now_us(clock_.context);
    bool ok = false;
    const bool already_active = direct_rpm_active_;
    const bool was_link_lost = link_lost_.exchange(false);
    auto preflight = direct_rpm_active_ ?
        output.target_feedback(wheel, 10, direct_rpm_started_us_, now) :
        output.idle_feedback(now);
    bool startup_mode_transition = false;
    bool awaiting_initial_feedback = false;
    bool transient_snapshot_race = false;
    if (direct_rpm_active_ && preflight == MotorCheckIo::Feedback::Waiting &&
        now >= direct_rpm_started_us_ &&
        now - direct_rpm_started_us_ < output.feedback_max_age_us()) {
        const auto* detail = output.feedback_detail(false, wheel, 10,
                                                   direct_rpm_started_us_, now);
        const bool same_start_target = std::abs(rpm - direct_rpm_target_) <= 1e-9;
        startup_mode_transition = same_start_target && detail &&
            std::strcmp(detail, "X_CONTROLLER_MODE_MISMATCH") == 0;
        // The motor poll is slower than host keepalive refreshes. During the
        // short interval before the first post-command CAN sample, accept only
        // a duplicate of the original target so the refresh does not abort an
        // otherwise healthy start. Missing/stale/faulted feedback still fails
        // closed, and a different target is not accepted before feedback.
        awaiting_initial_feedback = !direct_rpm_feedback_seen_ &&
            same_start_target && detail &&
            std::strcmp(detail, "X_FEEDBACK_NOT_NEWER_THAN_COMMAND") == 0;
        // The feedback and detail callbacks take separate snapshots. If the
        // first read lost the short telemetry mutex race but the detail read
        // now sees a fully healthy sample, re-run the full validator once
        // against the current snapshot before rejecting a target refresh.
        // This remains fail-closed: only a second Healthy result is accepted.
        transient_snapshot_race = detail &&
            std::strcmp(detail, "FEEDBACK_HEALTHY") == 0;
        if (transient_snapshot_race) {
            preflight = output.target_feedback(wheel, 10,
                                                direct_rpm_started_us_, now);
        }
    }
    if (busy) {
        wheel_rpm_rejection_detail_ = "MOTOR_OPERATION_BUSY_OR_STOP_NOT_SETTLED";
    } else if (preflight != MotorCheckIo::Feedback::Healthy && !startup_mode_transition) {
        const auto* detail = output.feedback_detail(!direct_rpm_active_, wheel,
            direct_rpm_active_ ? 10 : 0,
            direct_rpm_active_ ? direct_rpm_started_us_ : 0, now);
        // Feedback and its detail are currently obtained through separate
        // snapshot reads. Never report FEEDBACK_HEALTHY as the reason for a
        // command rejected by the earlier feedback result: that means the
        // snapshots disagreed, not that the rejected command was healthy.
        wheel_rpm_rejection_detail_ = detail &&
            std::strcmp(detail, "FEEDBACK_HEALTHY") == 0 ?
                "FEEDBACK_SNAPSHOT_CHANGED_DURING_PREFLIGHT" : detail;
    }
    if (!busy && (preflight == MotorCheckIo::Feedback::Healthy ||
                  startup_mode_transition || awaiting_initial_feedback)) {
        ok = output.send_velocity_target(wheel, rpm, kRpmControllerWatchdogUs);
        if (!ok) wheel_rpm_rejection_detail_ = output.last_output_detail();
        if (ok) {
            direct_rpm_active_ = true;
            direct_rpm_wheel_ = wheel;
            direct_rpm_target_ = rpm;
            direct_rpm_last_command_us_ = now;
            if (!already_active) {
                direct_rpm_started_us_ = now;
                direct_rpm_feedback_seen_ = false;
                direct_rpm_last_feedback_timestamp_us_ = 0;
            }
            if (now > std::numeric_limits<std::uint64_t>::max() - kRpmHostLeaseUs) {
                direct_rpm_active_ = false;
                direct_rpm_target_ = 0.0;
                (void)output.send_stop_all();
                direct_rpm_stopping_ = true;
                direct_rpm_stop_started_us_ = clock_.now_us(clock_.context);
                direct_rpm_feedback_deadline_us_ = deadline_after(
                    direct_rpm_stop_started_us_, output.stop_confirmation_timeout_us());
                latch_direct_rpm_fault("RPM_LEASE_DEADLINE_OVERFLOW");
                ok = false;
            } else {
                direct_rpm_lease_until_us_ = now + kRpmHostLeaseUs;
            }
        }
    }
    if (!ok && was_link_lost) link_lost_.store(true);
    xSemaphoreGive(output_lock_);
    xSemaphoreGive(state_lock_);
    xSemaphoreGive(stabilization_lock_);
    reject = ok ? adcs_tmtc::CommandReject::None : adcs_tmtc::CommandReject::NotAllowedNow;
    return ok;
}

bool MotorCheckRuntime::apply_stabilization_rpm_targets(
        const std::array<double, adcs::kWheelCount>& targets) noexcept {
    // StabilizationRuntime already owns stabilization_lock_. Manual TMTC
    // writes acquire that lock before state_lock_ and output_lock_, so this
    // preserves one lock order and prevents interleaved per-wheel commands.
    std::snprintf(stabilization_output_detail_, sizeof(stabilization_output_detail_),
                  "%s", "none");
    if (!enable_wheel_rpm_ || !output.velocity_configured()) {
        std::snprintf(stabilization_output_detail_, sizeof(stabilization_output_detail_),
                      "%s", "RPM_OUTPUT_DISABLED_OR_PROFILE_INVALID");
        return false;
    }
    if (critical_latched_.load() || !battery_safe_.load()) {
        std::snprintf(stabilization_output_detail_, sizeof(stabilization_output_detail_),
                      "%s", critical_latched_.load() ? "CRITICAL_SHUTDOWN_LATCHED" : "BATTERY_UNSAFE");
        return false;
    }
    if (!stabilization_ || !stabilization_->active_while_locked()) {
        std::snprintf(stabilization_output_detail_, sizeof(stabilization_output_detail_),
                      "%s", "STABILIZATION_NOT_ACTIVE");
        return false;
    }
    for (std::size_t wheel = 0; wheel < targets.size(); ++wheel) {
        if (!output.wheel_allowed(static_cast<std::uint8_t>(wheel))) {
            std::snprintf(stabilization_output_detail_, sizeof(stabilization_output_detail_),
                          "wheel=%u WHEEL_DISABLED_BY_PROFILE", static_cast<unsigned>(wheel + 1));
            return false;
        }
        if (!std::isfinite(targets[wheel])) {
            std::snprintf(stabilization_output_detail_, sizeof(stabilization_output_detail_),
                          "wheel=%u RPM_TARGET_NONFINITE", static_cast<unsigned>(wheel + 1));
            return false;
        }
        if (std::abs(targets[wheel]) > output.maximum_wheel_rpm()) {
            std::snprintf(stabilization_output_detail_, sizeof(stabilization_output_detail_),
                          "wheel=%u RPM_TARGET_ABOVE_LIMIT", static_cast<unsigned>(wheel + 1));
            return false;
        }
    }
    if (!state_lock_ || xSemaphoreTake(state_lock_, pdMS_TO_TICKS(10)) != pdTRUE) {
        std::snprintf(stabilization_output_detail_, sizeof(stabilization_output_detail_),
                      "%s", "MOTOR_STATE_LOCK_TIMEOUT");
        return false;
    }
    if (!output_lock_ || xSemaphoreTake(output_lock_, pdMS_TO_TICKS(10)) != pdTRUE) {
        xSemaphoreGive(state_lock_);
        std::snprintf(stabilization_output_detail_, sizeof(stabilization_output_detail_),
                      "%s", "MOTOR_OUTPUT_LOCK_TIMEOUT");
        return false;
    }
    const bool busy = critical_latched_.load() || !battery_safe_.load() ||
        direct_rpm_active_ || direct_rpm_stopping_ || direct_rpm_faulted_ ||
        sequencer.state() == MotorCheckState::Running ||
        sequencer.state() == MotorCheckState::Stopping ||
        (single_pulse_ && single_pulse_->busy_unlocked());
    bool sent = !busy;
    if (busy) {
        std::snprintf(stabilization_output_detail_, sizeof(stabilization_output_detail_),
                      "%s", "MOTOR_OUTPUT_BUSY_OR_OWNED_BY_OTHER_FEATURE");
    }
    if (sent) {
        for (std::uint8_t wheel = 0; wheel < targets.size(); ++wheel) {
            if (!output.send_velocity_target(wheel, targets[wheel], kRpmControllerWatchdogUs)) {
                sent = false;
                std::snprintf(stabilization_output_detail_, sizeof(stabilization_output_detail_),
                              "wheel=%u %s", static_cast<unsigned>(wheel + 1),
                              output.last_output_detail());
                break;
            }
        }
    }
    if (!sent) (void)output.send_stop_all();
    xSemaphoreGive(output_lock_);
    xSemaphoreGive(state_lock_);
    return sent;
}

bool MotorCheckRuntime::stop_stabilization_rpm_targets() noexcept {
    std::snprintf(stabilization_output_detail_, sizeof(stabilization_output_detail_),
                  "%s", "none");
    if (!enable_wheel_rpm_ || !output.velocity_configured()) {
        std::snprintf(stabilization_output_detail_, sizeof(stabilization_output_detail_),
                      "%s", "RPM_STOP_DISABLED_OR_PROFILE_INVALID");
        return false;
    }
    if (!state_lock_ || xSemaphoreTake(state_lock_, pdMS_TO_TICKS(10)) != pdTRUE) {
        std::snprintf(stabilization_output_detail_, sizeof(stabilization_output_detail_),
                      "%s", "MOTOR_STATE_LOCK_TIMEOUT_ON_STOP");
        return false;
    }
    if (!output_lock_ || xSemaphoreTake(output_lock_, pdMS_TO_TICKS(10)) != pdTRUE) {
        xSemaphoreGive(state_lock_);
        std::snprintf(stabilization_output_detail_, sizeof(stabilization_output_detail_),
                      "%s", "MOTOR_OUTPUT_LOCK_TIMEOUT_ON_STOP");
        return false;
    }
    const bool stopped = output.send_stop_all();
    if (!stopped)
        std::snprintf(stabilization_output_detail_, sizeof(stabilization_output_detail_),
                      "STOP %s", output.last_output_detail());
    xSemaphoreGive(output_lock_);
    xSemaphoreGive(state_lock_);
    return stopped;
}

bool MotorCheckRuntime::stop_wheel_rpm(adcs_tmtc::CommandReject& reject) {
    wheel_rpm_rejection_detail_ = "none";
    if (!enable_wheel_rpm_ || !output.velocity_configured()) {
        wheel_rpm_rejection_detail_ = "RPM_FEATURE_OR_VELOCITY_PROFILE_DISABLED";
        reject = adcs_tmtc::CommandReject::Unsupported;
        return false;
    }
    if (!state_lock_ || xSemaphoreTake(state_lock_, pdMS_TO_TICKS(10)) != pdTRUE) {
        wheel_rpm_rejection_detail_ = "MOTOR_STATE_LOCK_TIMEOUT_ON_STOP";
        reject = adcs_tmtc::CommandReject::NotAllowedNow;
        return false;
    }
    if (!output_lock_ || xSemaphoreTake(output_lock_, pdMS_TO_TICKS(10)) != pdTRUE) {
        wheel_rpm_rejection_detail_ = "MOTOR_OUTPUT_LOCK_TIMEOUT_ON_STOP";
        xSemaphoreGive(state_lock_);
        reject = adcs_tmtc::CommandReject::NotAllowedNow;
        return false;
    }
    bool ok = output.send_stop_all();
    if (!ok) wheel_rpm_rejection_detail_ = output.last_output_detail();
    if (sequencer.state() == MotorCheckState::Running ||
        sequencer.state() == MotorCheckState::Stopping) sequencer.abort();
    if (ok) {
        direct_rpm_active_ = false;
        direct_rpm_target_ = 0.0;
        direct_rpm_stopping_ = true;
        direct_rpm_rearm_requested_ = true;
        direct_rpm_stop_started_us_ = clock_.now_us(clock_.context);
        direct_rpm_feedback_deadline_us_ = deadline_after(
            direct_rpm_stop_started_us_, output.stop_confirmation_timeout_us());
    }
    xSemaphoreGive(output_lock_);
    xSemaphoreGive(state_lock_);
    reject = ok ? adcs_tmtc::CommandReject::None : adcs_tmtc::CommandReject::NotAllowedNow;
    return ok;
}

bool MotorCheckRuntime::start_cb(void* context, std::uint8_t power,
                                 adcs_tmtc::MotorCheckStatus& status,
                                 adcs_tmtc::CommandReject& reject) {
    auto& self = *static_cast<MotorCheckRuntime*>(context);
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
        reject = adcs_tmtc::CommandReject::NotAllowedNow;
        return false;
    }
    if (self.stabilization_ && self.stabilization_->active_while_locked()) {
        xSemaphoreGive(self.stabilization_lock_);
        reject = adcs_tmtc::CommandReject::NotAllowedNow;
        return false;
    }
    if (xSemaphoreTake(self.state_lock_, pdMS_TO_TICKS(10)) != pdTRUE) {
        xSemaphoreGive(self.stabilization_lock_);
        reject = adcs_tmtc::CommandReject::NotAllowedNow;
        return false;
    }
    if (xSemaphoreTake(self.output_lock_, pdMS_TO_TICKS(10)) != pdTRUE) {
        xSemaphoreGive(self.state_lock_);
        xSemaphoreGive(self.stabilization_lock_);
        reject = adcs_tmtc::CommandReject::NotAllowedNow;
        return false;
    }
    if (self.single_pulse_ && self.single_pulse_->busy_unlocked()) {
        xSemaphoreGive(self.output_lock_);
        xSemaphoreGive(self.state_lock_);
        xSemaphoreGive(self.stabilization_lock_);
        reject = adcs_tmtc::CommandReject::NotAllowedNow;
        return false;
    }
    const bool was_link_lost = self.link_lost_.exchange(false);
    const bool started = self.sequencer.start(power, self.clock_.now_us(self.clock_.context));
    if (!started && was_link_lost) self.link_lost_ = true;
    self.fill_status(status);
    xSemaphoreGive(self.output_lock_);
    xSemaphoreGive(self.state_lock_);
    xSemaphoreGive(self.stabilization_lock_);
    if (started) {
        reject = adcs_tmtc::CommandReject::None;
        return true;
    }
    reject = self.sequencer.fault() == MotorCheckFault::InvalidPower ?
        adcs_tmtc::CommandReject::OutOfRange : adcs_tmtc::CommandReject::NotAllowedNow;
    return false;
}

bool MotorCheckRuntime::abort_cb(void* context, adcs_tmtc::MotorCheckStatus& status,
                                 adcs_tmtc::CommandReject& reject) {
    auto& self = *static_cast<MotorCheckRuntime*>(context);
    if (xSemaphoreTake(self.state_lock_, pdMS_TO_TICKS(10)) != pdTRUE) {
        reject = adcs_tmtc::CommandReject::NotAllowedNow;
        return false;
    }
    if (self.sequencer.state() != MotorCheckState::Running &&
        self.sequencer.state() != MotorCheckState::Stopping) {
        self.fill_status(status);
        xSemaphoreGive(self.state_lock_);
        reject = adcs_tmtc::CommandReject::NotAllowedNow;
        return false;
    }
    if (xSemaphoreTake(self.output_lock_, pdMS_TO_TICKS(10)) != pdTRUE) {
        xSemaphoreGive(self.state_lock_);
        reject = adcs_tmtc::CommandReject::NotAllowedNow;
        return false;
    }
    self.sequencer.abort();
    self.fill_status(status);
    xSemaphoreGive(self.output_lock_);
    xSemaphoreGive(self.state_lock_);
    reject = adcs_tmtc::CommandReject::None;
    return true;
}

bool MotorCheckRuntime::status_cb(void* context, adcs_tmtc::MotorCheckStatus& status) {
    auto& self = *static_cast<MotorCheckRuntime*>(context);
    if (xSemaphoreTake(self.state_lock_, pdMS_TO_TICKS(10)) != pdTRUE) return false;
    self.fill_status(status);
    xSemaphoreGive(self.state_lock_);
    return true;
}

void MotorCheckRuntime::link_lost_cb(void* context) {
    auto& self = *static_cast<MotorCheckRuntime*>(context);
    self.link_lost_ = true;
    if (xSemaphoreTake(self.state_lock_, pdMS_TO_TICKS(10)) != pdTRUE) return;
    if ((self.sequencer.state() == MotorCheckState::Running ||
         self.sequencer.state() == MotorCheckState::Stopping) &&
        xSemaphoreTake(self.output_lock_, pdMS_TO_TICKS(10)) == pdTRUE) {
        self.sequencer.link_lost();
        xSemaphoreGive(self.output_lock_);
    }
    xSemaphoreGive(self.state_lock_);
}

void MotorCheckRuntime::fill_status(adcs_tmtc::MotorCheckStatus& status) const {
    const auto state = sequencer.state();
    status.state = (state == MotorCheckState::Running || state == MotorCheckState::Stopping) ?
        adcs_tmtc::MotorCheckWireState::Running :
        state == MotorCheckState::Complete ? adcs_tmtc::MotorCheckWireState::Complete :
        state == MotorCheckState::Aborted ? adcs_tmtc::MotorCheckWireState::Aborted :
        state == MotorCheckState::Fault || state == MotorCheckState::Disabled ?
            adcs_tmtc::MotorCheckWireState::Fault : adcs_tmtc::MotorCheckWireState::Idle;
    status.motor_number = (state == MotorCheckState::Running ||
                           state == MotorCheckState::Stopping) ?
        static_cast<std::uint8_t>(sequencer.active_wheel() + 1) : 0;
    status.power_percent = state == MotorCheckState::Idle ||
                           state == MotorCheckState::Disabled ? 0 : sequencer.power_percent();
    switch (state) {
        case MotorCheckState::Disabled: status.detail = "Motor profile disabled"; break;
        case MotorCheckState::Idle: status.detail = "Idle"; break;
        case MotorCheckState::Running:
            status.detail = "Sequential motor check running"; break;
        case MotorCheckState::Stopping:
            status.detail = "Waiting for fresh stop feedback"; break;
        case MotorCheckState::Complete:
            status.detail = "All three motor slots complete"; break;
        case MotorCheckState::Aborted:
            status.detail = "Motor check aborted; idle feedback confirmed"; break;
        case MotorCheckState::Fault:
            status.detail = fault_status_detail(sequencer.fault(), sequencer.stop_confirmed());
            break;
    }
}

}  // namespace adcs_runtime
