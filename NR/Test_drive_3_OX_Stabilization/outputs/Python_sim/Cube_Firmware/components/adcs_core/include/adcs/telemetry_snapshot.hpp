#pragma once

// Internal telemetry snapshot construction (S1, Sensing-owned).
//
// Pure: the caller supplies every value. No device, network, clock or global
// state is read. The snapshot preserves the supplied state, uptime and validity
// exactly: unavailable data is NOT turned into valid-looking zeros and nothing is
// normalized or repaired (use sample_validation.hpp to classify). Wire encoding
// (ATTITUDE_3D_DATA, SYSTEM_STATUS) is a separate, later task.

#include <cstdint>

#include "adcs/data_types.hpp"

namespace adcs {

[[nodiscard]] inline TelemetrySnapshot make_telemetry_snapshot(std::uint64_t uptime_ms, OperatingMode mode,
                                                               const Attitude3DEstimate& attitude,
                                                               const WheelSpeedSample& wheels,
                                                               const MotorDiagnosticSample& motor_diagnostics = {}) noexcept {
    TelemetrySnapshot snapshot;
    snapshot.uptime_ms = uptime_ms;
    snapshot.operating_mode = mode;
    snapshot.attitude = attitude;
    snapshot.wheels = wheels;
    snapshot.motor_diagnostics = motor_diagnostics;
    return snapshot;
}

}  // namespace adcs
