#pragma once

namespace adcs {

// Control-owned startup diagnostics, not S1 OperatingMode/TelemetrySnapshot.
// state_label is local text only: it does not define a TMTC mode value.
struct StartupStatus {
    const char* software_name;
    const char* software_version;
    const char* shared_contract_version;
    const char* state_label;
    bool actuation_enabled;
};

// No clock, allocation, device access or dependency on pending S1 headers.
[[nodiscard]] StartupStatus startup_status() noexcept;

}  // namespace adcs
