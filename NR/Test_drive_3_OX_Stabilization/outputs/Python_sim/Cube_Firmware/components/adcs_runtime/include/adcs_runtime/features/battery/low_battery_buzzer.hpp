#pragma once

#include "adcs/data_types.hpp"
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <atomic>

namespace adcs_runtime {

// Active-high board buzzer. A request schedules Morse SOS on a
// dedicated low-priority task so battery sampling and telemetry never block.
class LowBatteryBuzzer {
public:
    esp_err_t initialize(int gpio = 2) noexcept;
    void request_sos() noexcept;
    [[nodiscard]] adcs::BatteryBuzzerDiagnostics diagnostics() const noexcept;

private:
    static void task_entry(void* context);
    int gpio_ = -1;
    TaskHandle_t task_ = nullptr;
    std::atomic<bool> initialized_{false};
    std::atomic<std::uint32_t> init_error_{0};
    std::atomic<std::uint32_t> request_count_{0};
    std::atomic<std::uint32_t> completed_pulses_{0};
    std::atomic<bool> pulse_active_{false};
    std::atomic<std::int8_t> gpio_readback_{-1};
    std::atomic<std::uint32_t> output_error_count_{0};
    std::atomic<std::uint32_t> last_output_error_{0};
};

}  // namespace adcs_runtime
