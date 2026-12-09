#include "adcs_runtime/features/motor_pulse/single_motor_pulse_runtime.hpp"

#include <cstdio>

namespace {
int failures = 0;
#define CHECK(expr) do { if (!(expr)) { std::fprintf(stderr, "line %d: %s\n", __LINE__, #expr); ++failures; } } while (false)
struct FakeLock { bool held = false; };
}

extern "C" int xSemaphoreTake(SemaphoreHandle_t handle, unsigned) {
    auto& lock = *static_cast<FakeLock*>(handle);
    if (lock.held) return 0;
    lock.held = true; return pdTRUE;
}
extern "C" int xSemaphoreGive(SemaphoreHandle_t handle) {
    auto& lock = *static_cast<FakeLock*>(handle);
    if (!lock.held) return 0;
    lock.held = false; return pdTRUE;
}

int main() {
    adcs_runtime::MoteusMotorCheckOutput output({}, {});
    std::atomic<bool> link_lost{false};
    FakeLock can_lock, motor_lock, stabilization_lock;
    adcs_runtime::SingleMotorPulseRuntime pulse({}, output, link_lost, &can_lock,
        &motor_lock, &stabilization_lock, nullptr, nullptr, nullptr, nullptr);
    CHECK(!output.configured());
    CHECK(!pulse.handler().start && !pulse.handler().abort);
    CHECK(!pulse.busy_unlocked());
    CHECK(!can_lock.held && !motor_lock.held && !stabilization_lock.held);
    return failures ? 1 : 0;
}
