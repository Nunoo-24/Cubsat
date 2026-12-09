#pragma once
#include "adcs/data_types.hpp"
namespace adcs {
// Canonical ICD 0.4 mapping. Undeclared storage must never become a wire mode.
[[nodiscard]] constexpr const char* operating_mode_wire_name(OperatingMode mode) noexcept {
    switch (mode) {
        case OperatingMode::Standby: return "STANDBY";
        case OperatingMode::WheelSpeed: return "WHEEL_SPEED";
        case OperatingMode::BodyRate: return "BODY_RATE";
        case OperatingMode::Attitude: return "ATTITUDE";
    }
    return nullptr;
}
[[nodiscard]] constexpr bool is_declared(OperatingMode mode) noexcept {
    return operating_mode_wire_name(mode) != nullptr;
}
} // namespace adcs
