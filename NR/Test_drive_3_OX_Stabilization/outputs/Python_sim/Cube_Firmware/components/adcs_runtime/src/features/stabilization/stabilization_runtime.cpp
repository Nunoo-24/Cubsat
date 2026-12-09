#include "adcs_runtime/features/stabilization/stabilization_runtime.hpp"
#ifdef ESP_PLATFORM
#include "esp_log.h"
#else
#define ESP_LOGI(...) ((void)0)
#define ESP_LOGW(...) ((void)0)
#endif

#include <cstring>
#include <cstdio>

namespace adcs_runtime {
namespace {
[[maybe_unused]] constexpr const char* kTraceTag = "OX_PID";
bool actuator_state(adcs::StabilizationExecutionState state) noexcept {
    return state == adcs::StabilizationExecutionState::Running ||
           state == adcs::StabilizationExecutionState::Stabilized;
}

adcs_tmtc::CommandReject rejection_for(adcs::StabilizationRequestError error) noexcept {
    switch (error) {
        case adcs::StabilizationRequestError::InvalidIntent:
        case adcs::StabilizationRequestError::InvalidFace:
        case adcs::StabilizationRequestError::InvalidOriginAxis:
        case adcs::StabilizationRequestError::InvalidPreset:
            return adcs_tmtc::CommandReject::BadPayload;
        case adcs::StabilizationRequestError::None:
            return adcs_tmtc::CommandReject::None;
        default:
            return adcs_tmtc::CommandReject::NotAllowedNow;
    }
}
}  // namespace

bool stabilization_runtime_config_ok(const StabilizationRuntimeConfig& config,
                                     const StabilizationRuntimeIo& io) noexcept {
    return config.rpm_writer_verified && config.feedback_path_verified &&
        config.stop_behavior_verified && config.controller.output_profile_verified &&
        adcs::local_rpm_attitude_stabilizer_config_ok(config.controller) && io.context &&
        io.now_us && io.lock && io.unlock && io.read_inputs && io.read_active_preset &&
        io.apply_rpm_targets && io.stop_all;
}

StabilizationRuntime::StabilizationRuntime(const StabilizationRuntimeConfig& config,
                                           StabilizationRuntimeIo io) noexcept
    : config_(config), io_(io), controller_(config.controller),
      configured_(stabilization_runtime_config_ok(config, io)) {}

bool StabilizationRuntime::active_unlocked() const noexcept {
    return configured_ && actuator_state(controller_.status().state);
}

adcs_tmtc::StabilizationHandler StabilizationRuntime::handler() noexcept {
    if (!configured_) return {};
    return {this, submit_cb, status_cb, link_lost_cb};
}

bool StabilizationRuntime::read_inputs(std::uint64_t& now,
                                       adcs::Attitude3DEstimate& attitude,
                                       adcs::MotorFeedback& motors,
                                       bool& calibration_applied) const noexcept {
    if (!configured_) return false;
    attitude = {};
    motors = {};
    calibration_applied = false;
    return io_.read_inputs(io_.context, now, attitude, motors, calibration_applied);
}

bool StabilizationRuntime::submit_cb(void* context,
                                     const adcs::StabilizationRequest& request,
                                     adcs::StabilizationStatus& status,
                                     adcs_tmtc::CommandReject& reject) {
    auto& self = *static_cast<StabilizationRuntime*>(context);
    const bool stop_request = request.intent == adcs::StabilizationIntent::Stop;
    if (self.critical_latched_.load() && !stop_request) {
        ESP_LOGW(kTraceTag, "event=REQUEST_REJECTED gate=critical_latched intent=%u",
                 static_cast<unsigned>(request.intent));
        reject = adcs_tmtc::CommandReject::NotAllowedNow;
        return false;
    }
    if (!self.battery_safe_.load() && !stop_request) {
        ESP_LOGW(kTraceTag, "event=REQUEST_REJECTED gate=battery_unsafe intent=%u",
                 static_cast<unsigned>(request.intent));
        reject = adcs_tmtc::CommandReject::NotAllowedNow;
        return false;
    }
    if (!self.configured_) {
        ESP_LOGW(kTraceTag, "event=REQUEST_REJECTED gate=runtime_unconfigured");
        status = self.controller_.status();
        reject = adcs_tmtc::CommandReject::NotAllowedNow;
        return false;
    }
    if (!self.io_.lock(self.io_.context)) {
        ESP_LOGW(kTraceTag, "event=REQUEST_REJECTED gate=owner_lock_busy");
        status = self.controller_.status();
        reject = adcs_tmtc::CommandReject::NotAllowedNow;
        return false;
    }
    const auto now = self.io_.now_us(self.io_.context);
    const bool accepted = self.submit(request, now, status, reject);
    self.io_.unlock(self.io_.context);
    if (!accepted) {
        ESP_LOGW(kTraceTag, "event=REQUEST_REJECTED gate=controller_or_output reject=%u state=%u detail=%s",
                 static_cast<unsigned>(reject), static_cast<unsigned>(status.state),
                 status.detail ? status.detail : "(none)");
    }
    return accepted;
}

bool StabilizationRuntime::submit(const adcs::StabilizationRequest& request,
                                  std::uint64_t now,
                                  adcs::StabilizationStatus& status,
                                  adcs_tmtc::CommandReject& reject) {
    if (!configured_) {
        reject = adcs_tmtc::CommandReject::NotAllowedNow;
        status = controller_.status();
        return false;
    }
    if (!adcs::stabilization_request_ok(request)) {
        reject = adcs_tmtc::CommandReject::BadPayload;
        status = controller_.status();
        return false;
    }

    const bool stop_request = request.intent == adcs::StabilizationIntent::Stop;
    if ((critical_latched_.load() || !battery_safe_.load()) && !stop_request) {
        reject = adcs_tmtc::CommandReject::NotAllowedNow;
        status = controller_.status();
        return false;
    }

    if (request.intent == adcs::StabilizationIntent::Stop) {
        const auto before_stop = controller_.status();
        const auto tick = controller_.stop(request);
        const bool stopped = io_.stop_all(io_.context);
        ESP_LOGI(kTraceTag, "event=STOP t_us=%llu output_ok=%u",
            static_cast<unsigned long long>(now), stopped ? 1U : 0U);
        if (critical_latched_.load()) critical_stop_complete_.store(stopped);
        if (!stopped) {
            const char* stop_detail = io_.rpm_output_detail ?
                io_.rpm_output_detail(io_.context) : "RPM_STOP_DETAIL_UNAVAILABLE";
            ESP_LOGW(kTraceTag, "event=STOP_FAILED t_us=%llu detail=%s",
                static_cast<unsigned long long>(now),
                stop_detail ? stop_detail : "RPM_STOP_DETAIL_UNAVAILABLE");
            // Preserve the actuator failure that triggered STOP. If STOP was
            // the first failure, expose the RPM adapter's detailed cause.
            if (before_stop.state == adcs::StabilizationExecutionState::Fault &&
                before_stop.detail) {
                controller_.latch_fault(before_stop.detail);
            } else {
                std::snprintf(output_fault_detail_, sizeof(output_fault_detail_),
                              "STOP_FAILED: %.150s",
                              stop_detail ? stop_detail : "RPM_STOP_DETAIL_UNAVAILABLE");
                controller_.latch_fault(output_fault_detail_);
            }
        }
        last_poll_us_ = now;
        status = controller_.status();
        reject = stopped ? adcs_tmtc::CommandReject::None :
                           adcs_tmtc::CommandReject::NotAllowedNow;
        (void)tick;
        return stopped;
    }
    if (link_stop_pending_.load()) {
        reject = adcs_tmtc::CommandReject::NotAllowedNow;
        status = controller_.status();
        return false;
    }

    adcs::Attitude3DEstimate attitude{};
    adcs::MotorFeedback motors{};
    bool calibration_applied = false;
    const bool inputs_ok = read_inputs(now, attitude, motors, calibration_applied);
    adcs::PidConfiguration preset{};
    const bool preset_ok = io_.read_active_preset(io_.context, preset);
    if (!preset_ok) preset = {};
    const auto error = controller_.start(request, inputs_ok && calibration_applied,
                                         preset, attitude, motors, now);
    status = controller_.status();
    reject = rejection_for(error);
    if (error == adcs::StabilizationRequestError::None) {
        last_poll_us_ = now;
        next_trace_log_us_ = now;
        ESP_LOGI(kTraceTag,
            "event=START t_us=%llu target_face=%u origin_axis=%u preset=%s Kp=%.6f Ki=%.6f Kd=%.6f rpm_limit=%.1f",
            static_cast<unsigned long long>(now), static_cast<unsigned>(request.face),
            static_cast<unsigned>(request.origin_axis), preset.name,
            preset.kp_rpm_per_rad, preset.ki_rpm_per_rad_s,
            preset.kd_rpm_s_per_rad, config_.controller.maximum_wheel_rpm);
        return true;
    }
    return false;
}

bool StabilizationRuntime::status_cb(void* context,
                                     adcs::StabilizationStatus& status) {
    auto& self = *static_cast<StabilizationRuntime*>(context);
    if (!self.configured_ || !self.io_.lock(self.io_.context)) return false;
    status = self.controller_.status();
    const bool valid = adcs::stabilization_status_ok(status);
    self.io_.unlock(self.io_.context);
    return valid;
}

void StabilizationRuntime::link_lost_cb(void* context) {
    static_cast<StabilizationRuntime*>(context)->link_lost();
}

void StabilizationRuntime::link_lost() noexcept {
    if (!configured_) return;
    link_stop_pending_ = true;
    if (!io_.lock(io_.context)) return; // the next owner-task poll services STOP
    adcs::StabilizationRequest request{};
    request.intent = adcs::StabilizationIntent::Stop;
    if (active_unlocked()) (void)controller_.stop(request);
    if (!io_.stop_all(io_.context))
        controller_.latch_fault("Link loss stop write failed");
    last_poll_us_ = 0;
    link_stop_pending_ = false;
    io_.unlock(io_.context);
}

bool StabilizationRuntime::critical_shutdown() noexcept {
    critical_latched_.store(true);
    battery_safe_.store(false);
    if (critical_stop_complete_.load()) return true;
    if (!configured_) {
        critical_stop_complete_.store(true);
        return true;
    }
    link_stop_pending_.store(true);
    if (!io_.lock(io_.context)) return false;
    if (active_unlocked()) {
        adcs::StabilizationRequest request{};
        request.intent = adcs::StabilizationIntent::Stop;
        (void)controller_.stop(request);
    }
    const bool stopped = io_.stop_all(io_.context);
    last_poll_us_ = 0;
    critical_stop_complete_.store(stopped);
    link_stop_pending_.store(false);
    io_.unlock(io_.context);
    return stopped;
}

void StabilizationRuntime::stop_and_latch(const char* detail) noexcept {
    char output_detail[80]{};
    const char* current_detail = io_.rpm_output_detail ?
        io_.rpm_output_detail(io_.context) : "RPM_OUTPUT_DETAIL_UNAVAILABLE";
    std::snprintf(output_detail, sizeof(output_detail), "%s",
                  current_detail ? current_detail : "RPM_OUTPUT_DETAIL_UNAVAILABLE");
    const bool stopped = io_.stop_all(io_.context);
    std::snprintf(output_fault_detail_, sizeof(output_fault_detail_),
                  "%.58s;STOP=%s", output_detail,
                  stopped ? "SENT" : (io_.rpm_output_detail ?
                      io_.rpm_output_detail(io_.context) : "FAILED"));
    ESP_LOGW(kTraceTag, "event=OUTPUT_FAULT t_us=%llu cause=%s context=%s",
             static_cast<unsigned long long>(last_poll_us_), output_fault_detail_,
             detail ? detail : "RPM output fault");
    controller_.latch_fault(output_fault_detail_);
    last_poll_us_ = 0;
}

void StabilizationRuntime::poll(std::uint64_t now) noexcept {
    if (critical_latched_.load()) {
        if (!critical_stop_complete_.load()) (void)critical_shutdown();
        else if (battery_safe_.load()) {
            if (!configured_) {
                critical_stop_complete_.store(false);
                critical_latched_.store(false);
            } else if (io_.lock(io_.context)) {
                // STOP has returned the controller to its inactive state.
                // Battery recovery is separately qualified by fresh Cube
                // samples; do not make a battery event a permanent PID fault.
                if (!active_unlocked()) {
                    critical_stop_complete_.store(false);
                    critical_latched_.store(false);
                }
                io_.unlock(io_.context);
            }
        }
        return;
    }
    if (!configured_ || !io_.lock(io_.context)) return;
    if (critical_latched_.load()) {
        io_.unlock(io_.context);
        if (!critical_stop_complete_.load()) (void)critical_shutdown();
        return;
    }
    if (critical_latched_.load()) {
        io_.unlock(io_.context);
        return;
    }
    if (link_stop_pending_.load()) {
        adcs::StabilizationRequest request{};
        request.intent = adcs::StabilizationIntent::Stop;
        if (active_unlocked()) (void)controller_.stop(request);
        if (!io_.stop_all(io_.context))
            controller_.latch_fault("Link loss stop write failed");
        last_poll_us_ = 0;
        link_stop_pending_ = false;
        io_.unlock(io_.context);
        return;
    }
    if (!active_unlocked()) {io_.unlock(io_.context);return;}
    adcs::Attitude3DEstimate attitude{};
    adcs::MotorFeedback motors{};
    bool calibration_applied = false;
    auto sample_now = now;
    if (!read_inputs(sample_now, attitude, motors, calibration_applied) || !calibration_applied) {
        // The local RPM stabilizer validates source, epoch, sample age and
        // per-wheel controller faults. Empty/default inputs fail closed.
        attitude = {};
        motors = {};
    }
    if (critical_latched_.load()) {
        io_.unlock(io_.context);
        if (!critical_stop_complete_.load()) (void)critical_shutdown();
        return;
    }
    const auto dt = last_poll_us_ && sample_now > last_poll_us_ ? sample_now - last_poll_us_ : 0;
    last_poll_us_ = sample_now;
    const auto tick = controller_.step(attitude, motors, sample_now, dt);
    std::uint8_t speed_valid_mask = 0;
    std::uint8_t diagnostics_valid_mask = 0;
    for (std::size_t wheel = 0; wheel < adcs::kWheelCount; ++wheel) {
        if (motors.speeds.sample_valid[wheel])
            speed_valid_mask |= static_cast<std::uint8_t>(1U << wheel);
        if (motors.diagnostics.sample_valid[wheel])
            diagnostics_valid_mask |= static_cast<std::uint8_t>(1U << wheel);
    }
    if (sample_now >= next_trace_log_us_) {
        next_trace_log_us_ = sample_now + 1'000'000;
        [[maybe_unused]] constexpr double kRadSPerRpm = 60.0 / (2.0 * adcs::kPi);
        ESP_LOGI(kTraceTag,
            "event=TICK t_us=%llu elapsed_us=%llu state=%u err_body_rad=[%.5f,%.5f,%.5f] rate_rad_s=[%.5f,%.5f,%.5f] measured_rpm=[%.2f,%.2f,%.2f] speed_valid_mask=0x%02x diag_valid_mask=0x%02x command_rpm=[%.2f,%.2f,%.2f] saturation=0x%02x",
            static_cast<unsigned long long>(sample_now),
            static_cast<unsigned long long>(tick.elapsed_us),
            static_cast<unsigned>(tick.status.state),
            tick.error_rotation_body_rad.x, tick.error_rotation_body_rad.y,
            tick.error_rotation_body_rad.z,
            attitude.body_rate_rad_s.x, attitude.body_rate_rad_s.y,
            attitude.body_rate_rad_s.z,
            motors.speeds.relative_rad_s[0] * kRadSPerRpm,
            motors.speeds.relative_rad_s[1] * kRadSPerRpm,
            motors.speeds.relative_rad_s[2] * kRadSPerRpm,
            static_cast<unsigned>(speed_valid_mask),
            static_cast<unsigned>(diagnostics_valid_mask),
            tick.requested_wheel_rpm[0], tick.requested_wheel_rpm[1],
            tick.requested_wheel_rpm[2], static_cast<unsigned>(tick.saturation_mask));
    }
    if (tick.stop_all) {
        if (!io_.stop_all(io_.context))
            controller_.latch_fault("All-wheel stop write failed after control fault");
        io_.unlock(io_.context);
        return;
    }
    if (tick.command_enabled) {
        if (critical_latched_.load()) {
            io_.unlock(io_.context);
            if (!critical_stop_complete_.load()) (void)critical_shutdown();
            return;
        }
        if (!io_.apply_rpm_targets(io_.context, tick.requested_wheel_rpm))
            stop_and_latch("Coordinated RPM write failed; all-wheel stop requested");
    }
    io_.unlock(io_.context);
}

}  // namespace adcs_runtime
