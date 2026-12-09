#pragma once

namespace adcs_runtime {

// Stabilization may only consume an attitude estimate after the current
// estimator configuration (calibration/source selection) has been applied by
// its owner task. A previously applied calibration does not authorize use of
// the old estimate while a replacement configuration is queued or in flight.
[[nodiscard]] inline bool estimator_configuration_ready_for_stabilization(
    bool calibration_applied, bool configuration_pending) noexcept {
    return calibration_applied && !configuration_pending;
}

}  // namespace adcs_runtime
