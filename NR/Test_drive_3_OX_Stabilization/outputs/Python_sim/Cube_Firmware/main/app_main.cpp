#include "adcs/startup_status.hpp"
#include "adcs/sensing_consumer.hpp"

#include "esp_app_desc.h"
#include "esp_log.h"
#include "esp_system.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#ifdef ADCS_RUNTIME_ENABLED
#include "adcs_runtime/esp_runtime.hpp"

namespace {
void runtime_start_task(void*) {
    constexpr const char* tag = "adcs_startup";
    const bool started = adcs_runtime::start_esp_runtime();
    if (!started)
        ESP_LOGE(tag, "C8 task startup failed; no actuation permitted");
    else
        ESP_LOGI(tag, "runtime startup task stack high-water=%u bytes",
                 static_cast<unsigned>(uxTaskGetStackHighWaterMark(nullptr)));
    vTaskDelete(nullptr);
}
}  // namespace
#endif

extern "C" void app_main() {
    constexpr const char* tag = "adcs_startup";
    const auto status = adcs::startup_status();
    const auto* app = esp_app_get_description();
    ESP_LOGI(tag, "%s version=%s contract=%s", status.software_name,
             status.software_version, status.shared_contract_version);
    ESP_LOGI(tag, "project=%s build_version=%s idf=%s", app->project_name,
             app->version, esp_get_idf_version());
    ESP_LOGI(tag, "state=%s actuation_enabled=%s", status.state_label,
             status.actuation_enabled ? "true" : "false");
    // No producer has supplied data yet. Use the canonical S1 defaults, not
    // fictitious zero measurements. No peripheral is initialized by this call.
    const auto sensing = adcs::make_sensing_view({}, {}, 0, 0);
    ESP_LOGI(tag, "sensing startup: attitude_unavailable=%d wheels_unavailable=%d",
             sensing.attitude_check == adcs::DataCheck::Unavailable,
             sensing.wheels_check == adcs::DataCheck::Unavailable);
#ifdef ADCS_RUNTIME_ENABLED
    // Runtime construction initializes several drivers and estimator objects.
    // Keep this work off ESP-IDF's small default main-task stack.
    constexpr uint32_t runtime_start_stack_bytes = 16 * 1024;
    if (xTaskCreate(runtime_start_task, "adcs_runtime_start",
                    runtime_start_stack_bytes, nullptr, 5, nullptr) != pdPASS)
        ESP_LOGE(tag, "Could not create C8 runtime startup task; no actuation permitted");
#endif
    // Default build: only a cooperative wait. C8 requires explicit build opt-in.
    // This delay is not an acquisition, estimation or controller period.
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}
