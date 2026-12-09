#include "adcs_runtime/features/battery/low_battery_buzzer.hpp"

#include "driver/gpio.h"
#include "freertos/task.h"

namespace adcs_runtime {

esp_err_t LowBatteryBuzzer::initialize(int gpio) noexcept {
    initialized_.store(false);
    init_error_.store(0);
    if (gpio < 0 || gpio >= 64) {
        init_error_.store(ESP_ERR_INVALID_ARG);
        return ESP_ERR_INVALID_ARG;
    }
    gpio_ = gpio;
    gpio_config_t config{};
    config.pin_bit_mask = 1ULL << static_cast<unsigned>(gpio_);
    // Keep input enabled so diagnostics can read the pad back after writes.
    config.mode = GPIO_MODE_INPUT_OUTPUT;
    config.pull_up_en = GPIO_PULLUP_DISABLE;
    config.pull_down_en = GPIO_PULLDOWN_DISABLE;
    config.intr_type = GPIO_INTR_DISABLE;
    auto result = gpio_config(&config);
    if (result != ESP_OK) {
        init_error_.store(static_cast<std::uint32_t>(result));
        return result;
    }
    result = gpio_set_level(static_cast<gpio_num_t>(gpio_), 0);
    if (result != ESP_OK) {
        init_error_.store(static_cast<std::uint32_t>(result));
        return result;
    }
    gpio_readback_.store(static_cast<std::int8_t>(gpio_get_level(static_cast<gpio_num_t>(gpio_))));
    if (xTaskCreate(task_entry, "adcs_battery_beep", 2048, this, 1, &task_) != pdPASS) {
        task_ = nullptr;
        gpio_ = -1;
        init_error_.store(ESP_ERR_NO_MEM);
        return ESP_ERR_NO_MEM;
    }
    initialized_.store(true);
    return ESP_OK;
}

void LowBatteryBuzzer::request_sos() noexcept {
    if (task_) {
        request_count_.fetch_add(1);
        xTaskNotifyGive(task_);
    }
}

adcs::BatteryBuzzerDiagnostics LowBatteryBuzzer::diagnostics() const noexcept {
    adcs::BatteryBuzzerDiagnostics result;
    result.initialized = initialized_.load();
    result.init_error = init_error_.load();
    result.request_count = request_count_.load();
    result.completed_pulses = completed_pulses_.load();
    result.pulse_active = pulse_active_.load();
    result.gpio_readback = gpio_readback_.load();
    result.output_error_count = output_error_count_.load();
    result.last_output_error = last_output_error_.load();
    return result;
}

void LowBatteryBuzzer::task_entry(void* context) {
    auto& self = *static_cast<LowBatteryBuzzer*>(context);
    for (;;) {
        (void)ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        // Morse SOS: ... --- ...; one unit is 120 ms. The local task owns
        // timing, so battery sampling and TMTC remain independent.
        static constexpr bool long_pulse[] = {false,false,false,true,true,true,false,false,false};
        for (unsigned pulse = 0; pulse < 9; ++pulse) {
            self.pulse_active_.store(true);
            const auto high_result = gpio_set_level(static_cast<gpio_num_t>(self.gpio_), 1);
            if (high_result == ESP_OK) {
                self.gpio_readback_.store(static_cast<std::int8_t>(
                    gpio_get_level(static_cast<gpio_num_t>(self.gpio_))));
            } else {
                self.last_output_error_.store(static_cast<std::uint32_t>(high_result));
                self.output_error_count_.fetch_add(1);
                self.gpio_readback_.store(-1);
            }
            vTaskDelay(pdMS_TO_TICKS(long_pulse[pulse] ? 360 : 120));
            const auto low_result = gpio_set_level(static_cast<gpio_num_t>(self.gpio_), 0);
            if (low_result == ESP_OK) {
                self.gpio_readback_.store(static_cast<std::int8_t>(
                    gpio_get_level(static_cast<gpio_num_t>(self.gpio_))));
            } else {
                self.last_output_error_.store(static_cast<std::uint32_t>(low_result));
                self.output_error_count_.fetch_add(1);
                self.gpio_readback_.store(-1);
            }
            if (high_result == ESP_OK && low_result == ESP_OK) self.completed_pulses_.fetch_add(1);
            self.pulse_active_.store(false);
            if (pulse == 2 || pulse == 5) vTaskDelay(pdMS_TO_TICKS(360));
            else if (pulse < 8) vTaskDelay(pdMS_TO_TICKS(120));
        }
    }
}

}  // namespace adcs_runtime
