#include "adcs_tmtc/features/calibration/sensor_calibration_command.hpp"

namespace adcs_tmtc {

bool handle_sensor_calibration_command(const adcs::CommandRequest& request,
                                       const ApplyCalibrationHandler& handler,
                                       CommandReject& rejection) {
    rejection = request.payload_valid ? CommandReject::Unsupported : CommandReject::BadPayload;
    if (!request.payload_valid || handler.apply == nullptr) return false;

    const bool queued = handler.apply(handler.context, request.sensor_calibration, rejection);
    if (queued) rejection = CommandReject::None;
    return queued;
}

}  // namespace adcs_tmtc
