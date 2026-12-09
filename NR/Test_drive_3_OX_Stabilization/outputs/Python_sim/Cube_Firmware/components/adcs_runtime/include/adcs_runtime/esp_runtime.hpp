#pragma once
namespace adcs_runtime {
// One-shot application-owned startup. Explicit build opt-in; never arms motors.
bool start_esp_runtime();
}
