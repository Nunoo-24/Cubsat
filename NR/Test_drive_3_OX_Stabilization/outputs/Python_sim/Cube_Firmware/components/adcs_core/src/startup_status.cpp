#include "adcs/startup_status.hpp"
#include "adcs/data_types.hpp"

static_assert(__cplusplus == 201703L, "C1 portable core requires C++17");

namespace adcs {
namespace {
const char* mode_label(OperatingMode mode) noexcept {
    switch (mode) {
        case OperatingMode::Standby:
            return "Standby";
        case OperatingMode::WheelSpeed: return "WheelSpeed";
        case OperatingMode::BodyRate: return "BodyRate";
        case OperatingMode::Attitude: return "Attitude";
    }
    return "Unavailable";
}
}  // namespace

StartupStatus startup_status() noexcept {
    return {"Cube ADCS", "0.3.0-control", "0.3", mode_label(OperatingMode::Standby), false};
}

}  // namespace adcs
