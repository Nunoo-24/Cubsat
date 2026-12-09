#pragma once

#include "adcs_tmtc/session.hpp"

namespace adcs_tmtc {

// Invoke the Cube owner-task calibration queue only for a complete, validated
// APPLY_SENSOR_CALIBRATION request. A successful return means queued, never
// that calibration was applied or that attitude control is authorized.
bool handle_sensor_calibration_command(const adcs::CommandRequest& request,
                                       const ApplyCalibrationHandler& handler,
                                       CommandReject& rejection);

}  // namespace adcs_tmtc
