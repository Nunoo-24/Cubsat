#pragma once

#include "adcs_runtime/features/motor_check/moteus_motor_check_output.hpp"
#include "adcs_runtime/features/motor_pulse/single_motor_pulse.hpp"
#include "adcs_runtime/features/stabilization/stabilization_runtime.hpp"
#include "adcs_tmtc/session.hpp"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#include <atomic>
#include <cstdint>

namespace adcs_runtime {

class MotorCheckRuntime;

// USB/TCP command adapter for the separate one-shot module. It shares the
// existing MoteusMotorCheckOutput transport adapter, CAN lock, MotorPoller
// snapshots, state lock and stabilization lock; it does not read CAN itself.
class SingleMotorPulseRuntime {
public:
    SingleMotorPulseRuntime(const SingleMotorPulseConfig&, MoteusMotorCheckOutput&,
                            std::atomic<bool>& link_lost, SemaphoreHandle_t output_lock,
                            SemaphoreHandle_t state_lock, SemaphoreHandle_t stabilization_lock,
                            std::uint64_t (*clock)(void*), void* clock_context,
                            bool (*battery_ok)(void*, const SingleMotorPulseConfig&, std::uint64_t),
                            void* battery_context);
    adcs_tmtc::MotorPulseHandler handler();
    void set_motor_check_runtime(MotorCheckRuntime*) noexcept;
    void set_stabilization_runtime(StabilizationRuntime*) noexcept;
    bool busy_unlocked() const noexcept;
    void poll(std::uint64_t now_us);
    bool critical_shutdown() noexcept;
    void set_battery_safe(bool safe) noexcept { battery_safe_.store(safe); }
    bool actuator_busy();

private:
    static bool start_cb(void*, adcs_tmtc::MotorCheckStatus&, adcs_tmtc::CommandReject&);
    static bool abort_cb(void*, adcs_tmtc::MotorCheckStatus&, adcs_tmtc::CommandReject&);
    static bool status_cb(void*, adcs_tmtc::MotorCheckStatus&);
    static void link_lost_cb(void*);
    static bool all_idle_cb(void*, std::uint64_t);
    static bool start_current_cb(void*, std::uint8_t, double, std::uint32_t);
    static bool stop_cb(void*, std::uint8_t);
    static bool stop_all_cb(void*);
    static SingleMotorPulseIo::Feedback feedback_cb(void*, std::uint8_t, bool,
                                                     std::uint64_t, std::uint64_t);
    void fill_status(adcs_tmtc::MotorCheckStatus&) const;

    SingleMotorPulseConfig config_;
    MoteusMotorCheckOutput& output_;
    SingleMotorPulse sequencer_;
    std::atomic<bool>& link_lost_;
    SemaphoreHandle_t output_lock_;
    SemaphoreHandle_t state_lock_;
    SemaphoreHandle_t stabilization_lock_;
    MotorCheckRuntime* motor_check_ = nullptr;
    StabilizationRuntime* stabilization_ = nullptr;
    std::uint64_t (*clock_now_us_)(void*) = nullptr;
    void* clock_context_ = nullptr;
    bool (*battery_ok_)(void*, const SingleMotorPulseConfig&, std::uint64_t) = nullptr;
    void* battery_context_ = nullptr;
    std::atomic<bool> critical_latched_{false};
    std::atomic<bool> critical_stop_complete_{false};
    std::atomic<bool> battery_safe_{false};
};

}  // namespace adcs_runtime
