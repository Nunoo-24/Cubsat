#pragma once

#include "adcs_runtime/features/motor_check/moteus_motor_check_output.hpp"
#include "adcs_runtime/features/stabilization/stabilization_runtime.hpp"
#include "adcs_tmtc/session.hpp"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#include <atomic>
#include <cstdint>

namespace adcs_runtime {

class SingleMotorPulseRuntime;

// ESP task/transport adapter. The MotorPoller remains the only CAN receive
// owner; this class only serializes commands and reads its snapshot feedback.
class MotorCheckRuntime {
public:
    MotorCheckRuntime(const MoteusMotorCheckProfile&, MotorCheckCanOutput,
                      std::atomic<bool>& link_lost, SemaphoreHandle_t output_lock,
                      SemaphoreHandle_t state_lock, SemaphoreHandle_t stabilization_lock,
                      bool enable_motor_check = true, bool enable_wheel_rpm = false);

    adcs_tmtc::MotorCheckHandler handler();
    adcs_tmtc::WheelRpmHandler wheel_rpm_handler();
    void set_stabilization_runtime(StabilizationRuntime* runtime) noexcept;
    void set_single_motor_pulse_runtime(SingleMotorPulseRuntime* runtime) noexcept;
    bool busy_unlocked() const noexcept;
    bool actuator_busy();
    // Called by the Cube-local stabilization owner while its stabilization
    // mutex is held. Sends one serialized XYZ RPM vector through the same
    // MoteusMotorCheckOutput conversion used by manual RPM mode.
    bool apply_stabilization_rpm_targets(
        const std::array<double, adcs::kWheelCount>& targets) noexcept;
    // Explicit mode-0 stop through the same shared RPM output adapter. This is
    // intentionally distinct from sending a 0 RPM velocity reference.
    bool stop_stabilization_rpm_targets() noexcept;
    const char* stabilization_output_detail() const noexcept {
        return stabilization_output_detail_;
    }
    void poll(std::uint64_t now);
    bool critical_shutdown() noexcept;
    void set_battery_safe(bool safe) noexcept { battery_safe_.store(safe); }

    MoteusMotorCheckOutput output;
    MotorCheck sequencer;

private:
    static bool start_cb(void*, std::uint8_t, adcs_tmtc::MotorCheckStatus&,
                         adcs_tmtc::CommandReject&);
    static bool abort_cb(void*, adcs_tmtc::MotorCheckStatus&,
                         adcs_tmtc::CommandReject&);
    static bool status_cb(void*, adcs_tmtc::MotorCheckStatus&);
    static void link_lost_cb(void*);
    static bool wheel_rpm_set_cb(void*, std::uint8_t, double, adcs_tmtc::CommandReject&);
    static bool wheel_rpm_stop_cb(void*, adcs_tmtc::CommandReject&);
    static void wheel_rpm_link_lost_cb(void*);
    static bool wheel_feedback_timeout_get_cb(void*, std::uint16_t&, adcs_tmtc::CommandReject&);
    static bool wheel_feedback_timeout_set_cb(void*, std::uint16_t, std::uint16_t&,
                                               adcs_tmtc::CommandReject&);
    static const char* wheel_rpm_rejection_detail_cb(void*);
    bool set_wheel_rpm(std::uint8_t, double, adcs_tmtc::CommandReject&);
    bool stop_wheel_rpm(adcs_tmtc::CommandReject&);
    void latch_direct_rpm_fault(const char* detail) noexcept;
    void confirm_direct_rpm_stop() noexcept;
    void rearm_after_critical_if_stopped() noexcept;
    bool set_feedback_timeout(std::uint16_t, std::uint16_t&, adcs_tmtc::CommandReject&);
    void fill_status(adcs_tmtc::MotorCheckStatus&) const;

    MotorCheckCanOutput clock_;
    std::atomic<bool>& link_lost_;
    SemaphoreHandle_t output_lock_;
    SemaphoreHandle_t state_lock_;
    SemaphoreHandle_t stabilization_lock_;
    StabilizationRuntime* stabilization_ = nullptr;
    SingleMotorPulseRuntime* single_pulse_ = nullptr;
    bool enable_motor_check_ = true;
    bool enable_wheel_rpm_ = false;
    bool direct_rpm_active_ = false;
    bool direct_rpm_stopping_ = false;
    bool direct_rpm_faulted_ = false;
    bool direct_rpm_rearm_requested_ = false;
    const char* direct_rpm_fault_detail_ = "NONE";
    std::uint8_t direct_rpm_wheel_ = 0;
    double direct_rpm_target_ = 0.0;
    std::uint64_t direct_rpm_lease_until_us_ = 0;
    std::uint64_t direct_rpm_last_command_us_ = 0;
    std::uint64_t direct_rpm_started_us_ = 0;
    std::uint64_t direct_rpm_last_feedback_timestamp_us_ = 0;
    bool direct_rpm_feedback_seen_ = false;
    std::uint64_t direct_rpm_stop_started_us_ = 0;
    std::uint64_t direct_rpm_feedback_deadline_us_ = 0;
    std::atomic<bool> critical_latched_{false};
    std::atomic<bool> critical_stop_complete_{false};
    std::atomic<bool> battery_safe_{false};
    const char* wheel_rpm_rejection_detail_ = "none";
    char stabilization_output_detail_[128] = "none";
};

}  // namespace adcs_runtime
