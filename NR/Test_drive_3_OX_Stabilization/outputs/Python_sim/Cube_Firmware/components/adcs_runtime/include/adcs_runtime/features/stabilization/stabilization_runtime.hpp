#pragma once

#include "adcs/local_rpm_attitude_stabilizer.hpp"
#include "adcs_tmtc/session.hpp"
#include <atomic>

namespace adcs_runtime {

// Inputs and outputs are supplied by the board runtime. `apply_rpm_targets`
// sends one coherent three-wheel vector through the existing RPM motor path;
// `stop_all` is separate and sends an explicit all-wheel stop.
struct StabilizationRuntimeIo {
    void* context = nullptr;
    std::uint64_t (*now_us)(void*) = nullptr;
    // All handler, poll, and disconnect calls are serialized by this bounded
    // board-owned lock. The lock callbacks must be recursive-free.
    bool (*lock)(void*) = nullptr;
    void (*unlock)(void*) = nullptr;
    bool (*read_inputs)(void*, std::uint64_t&, adcs::Attitude3DEstimate&,
                        adcs::MotorFeedback&, bool& calibration_applied) = nullptr;
    bool (*read_active_preset)(void*, adcs::PidConfiguration&) = nullptr;
    bool (*apply_rpm_targets)(void*, const std::array<double, adcs::kWheelCount>&) = nullptr;
    bool (*stop_all)(void*) = nullptr;
    const char* (*rpm_output_detail)(void*) = nullptr;
};

struct StabilizationRuntimeConfig {
    adcs::LocalRpmAttitudeStabilizerConfig controller;
    bool rpm_writer_verified = false;
    bool feedback_path_verified = false;
    bool stop_behavior_verified = false;
};

[[nodiscard]] bool stabilization_runtime_config_ok(
    const StabilizationRuntimeConfig&, const StabilizationRuntimeIo&) noexcept;

// submit() is called by either TMTC transport; poll() is called by one 100 Hz
// device task. All mutations/status reads acquire the injected board lock.
// There is no
// internal thread, clock, allocation, or implicit output authorization.
class StabilizationRuntime {
public:
    StabilizationRuntime(const StabilizationRuntimeConfig&,
                         StabilizationRuntimeIo) noexcept;

    [[nodiscard]] bool configured() const noexcept { return configured_; }
    // Caller must already own the injected runtime lock. This lets other
    // disarmed-only configuration handlers serialize a change against START.
    [[nodiscard]] bool active_while_locked() const noexcept { return active_unlocked(); }
    [[nodiscard]] bool lock_for_configuration() noexcept {
        return !configured_ || io_.lock(io_.context);
    }
    [[nodiscard]] bool configuration_change_allowed_while_locked() const noexcept {
        return !configured_ || !active_unlocked();
    }
    void unlock_configuration() noexcept { if (configured_) io_.unlock(io_.context); }
    [[nodiscard]] adcs_tmtc::StabilizationHandler handler() noexcept;
    void poll(std::uint64_t now_us) noexcept;
    void link_lost() noexcept;
    bool critical_shutdown() noexcept;
    void set_battery_safe(bool safe) noexcept { battery_safe_.store(safe); }

private:
    static bool submit_cb(void*, const adcs::StabilizationRequest&,
                          adcs::StabilizationStatus&, adcs_tmtc::CommandReject&);
    static bool status_cb(void*, adcs::StabilizationStatus&);
    static void link_lost_cb(void*);
    bool submit(const adcs::StabilizationRequest&, std::uint64_t,
                adcs::StabilizationStatus&, adcs_tmtc::CommandReject&);
    bool read_inputs(std::uint64_t&, adcs::Attitude3DEstimate&,
                     adcs::MotorFeedback&, bool&) const noexcept;
    [[nodiscard]] bool active_unlocked() const noexcept;
    void stop_and_latch(const char*) noexcept;

    StabilizationRuntimeConfig config_;
    StabilizationRuntimeIo io_;
    adcs::LocalRpmAttitudeStabilizer controller_;
    std::uint64_t last_poll_us_ = 0;
    std::uint64_t next_trace_log_us_ = 0;
    std::atomic<bool> link_stop_pending_{false};
    std::atomic<bool> critical_latched_{false};
    std::atomic<bool> critical_stop_complete_{false};
    std::atomic<bool> battery_safe_{false};
    bool configured_ = false;
    char output_fault_detail_[192] = "none";
};

}  // namespace adcs_runtime
