#pragma once

// Device-independent start/stop request types shared by TMTC and runtime code.
#include "adcs/pid_configuration.hpp"
#include "adcs/target_attitude.hpp"

#include <cstdint>
#include <cstring>

namespace adcs {

enum class StabilizationIntent : std::uint8_t { Invalid, Start, Stop };
enum class StabilizationFace : std::uint8_t { Invalid, PosX, NegX, PosY, NegY, PosZ, NegZ };
enum class StabilizationOriginAxis : std::uint8_t {
    Invalid, PosOx, NegOx, PosOy, NegOy, PosOz, NegOz
};

[[nodiscard]] inline SignedAxis stabilization_signed_axis(StabilizationFace axis) noexcept {
    switch (axis) {
        case StabilizationFace::PosX: return SignedAxis::PosX;
        case StabilizationFace::NegX: return SignedAxis::NegX;
        case StabilizationFace::PosY: return SignedAxis::PosY;
        case StabilizationFace::NegY: return SignedAxis::NegY;
        case StabilizationFace::PosZ: return SignedAxis::PosZ;
        case StabilizationFace::NegZ: return SignedAxis::NegZ;
        case StabilizationFace::Invalid: return static_cast<SignedAxis>(255);
    }
    return static_cast<SignedAxis>(255);
}

[[nodiscard]] inline SignedAxis stabilization_signed_axis(StabilizationOriginAxis axis) noexcept {
    switch (axis) {
        case StabilizationOriginAxis::PosOx: return SignedAxis::PosX;
        case StabilizationOriginAxis::NegOx: return SignedAxis::NegX;
        case StabilizationOriginAxis::PosOy: return SignedAxis::PosY;
        case StabilizationOriginAxis::NegOy: return SignedAxis::NegY;
        case StabilizationOriginAxis::PosOz: return SignedAxis::PosZ;
        case StabilizationOriginAxis::NegOz: return SignedAxis::NegZ;
        case StabilizationOriginAxis::Invalid: return static_cast<SignedAxis>(255);
    }
    return static_cast<SignedAxis>(255);
}

struct StabilizationRequest {
    StabilizationIntent intent = StabilizationIntent::Invalid;
    StabilizationFace face = StabilizationFace::Invalid;
    StabilizationOriginAxis origin_axis = StabilizationOriginAxis::Invalid;
    char pid_preset[kPidConfigurationNameCapacity]{};
};

enum class StabilizationRequestError : std::uint8_t {
    None, InvalidIntent, InvalidFace, InvalidOriginAxis, InvalidPreset,
    CalibrationRequired, AttitudeUnavailable, AttitudeStale, WheelFeedbackUnavailable,
    ControllerFaultReported,
    ActuatorProfileUnverified, PresetNotActive
};

struct StabilizationReadiness {
    bool calibration_applied = false;
    bool attitude_valid = false;
    std::uint64_t attitude_age_us = UINT64_MAX;
    std::uint64_t max_attitude_age_us = 0;
    bool wheel_feedback_valid = false;
    bool actuator_profile_verified = false;
    bool requested_preset_active = false;
};

enum class StabilizationExecutionState : std::uint8_t {
    Idle, Rejected, Queued, Running, Stabilized, Stopped, Fault
};

struct StabilizationStatus {
    StabilizationExecutionState state = StabilizationExecutionState::Idle;
    bool accepted = false;
    bool stabilized = false;
    StabilizationIntent intent = StabilizationIntent::Invalid;
    StabilizationFace face = StabilizationFace::Invalid;
    StabilizationOriginAxis origin_axis = StabilizationOriginAxis::Invalid;
    char pid_preset[kPidConfigurationNameCapacity]{};
    const char* detail = "No stabilization request";
};

[[nodiscard]] inline bool stabilization_face_ok(StabilizationFace face) noexcept {
    return face >= StabilizationFace::PosX && face <= StabilizationFace::NegZ;
}

[[nodiscard]] inline bool stabilization_origin_axis_ok(StabilizationOriginAxis axis) noexcept {
    return axis >= StabilizationOriginAxis::PosOx && axis <= StabilizationOriginAxis::NegOz;
}

[[nodiscard]] inline bool stabilization_request_ok(const StabilizationRequest& request) noexcept {
    if (request.intent == StabilizationIntent::Stop)
        return request.face == StabilizationFace::Invalid &&
            request.origin_axis == StabilizationOriginAxis::Invalid && request.pid_preset[0] == '\0';
    return request.intent == StabilizationIntent::Start && stabilization_face_ok(request.face) &&
        stabilization_origin_axis_ok(request.origin_axis) &&
        pid_configuration_name_ok(request.pid_preset);
}

// An operator STOP is always permitted for a valid STOP request. START requires
// a device-applied calibration, fresh estimator, verified output profile, and
// the named active preset. Wheel RPM feedback is diagnostic data: the outer
// attitude PID uses IMU attitude/rate and outputs RPM references. If the Cube
// does report a controller fault, the running control loop stops.
// This helper does not arm or produce any motor output.
[[nodiscard]] inline StabilizationRequestError stabilization_preflight(
    const StabilizationRequest& request, const StabilizationReadiness& ready) noexcept {
    if (request.intent == StabilizationIntent::Invalid) return StabilizationRequestError::InvalidIntent;
    if (request.intent == StabilizationIntent::Stop)
        return stabilization_request_ok(request) ? StabilizationRequestError::None :
                                                   StabilizationRequestError::InvalidIntent;
    if (!stabilization_face_ok(request.face)) return StabilizationRequestError::InvalidFace;
    if (!stabilization_origin_axis_ok(request.origin_axis)) return StabilizationRequestError::InvalidOriginAxis;
    if (!pid_configuration_name_ok(request.pid_preset)) return StabilizationRequestError::InvalidPreset;
    if (!ready.calibration_applied) return StabilizationRequestError::CalibrationRequired;
    if (!ready.attitude_valid) return StabilizationRequestError::AttitudeUnavailable;
    if (!ready.max_attitude_age_us || ready.attitude_age_us > ready.max_attitude_age_us)
        return StabilizationRequestError::AttitudeStale;
    if (!ready.actuator_profile_verified) return StabilizationRequestError::ActuatorProfileUnverified;
    if (!ready.requested_preset_active) return StabilizationRequestError::PresetNotActive;
    return StabilizationRequestError::None;
}

[[nodiscard]] inline bool stabilization_status_ok(const StabilizationStatus& status) noexcept {
    if (status.stabilized != (status.state == StabilizationExecutionState::Stabilized)) return false;
    if (status.state == StabilizationExecutionState::Idle)
        return !status.accepted && status.intent == StabilizationIntent::Invalid &&
            status.face == StabilizationFace::Invalid &&
            status.origin_axis == StabilizationOriginAxis::Invalid && status.pid_preset[0] == '\0';
    if ((status.state == StabilizationExecutionState::Queued ||
         status.state == StabilizationExecutionState::Running ||
         status.state == StabilizationExecutionState::Stabilized ||
         status.state == StabilizationExecutionState::Stopped ||
         status.state == StabilizationExecutionState::Fault) && !status.accepted) return false;
    if (status.state == StabilizationExecutionState::Rejected && status.accepted) return false;
    if (status.intent == StabilizationIntent::Invalid) return false;
    if (status.intent == StabilizationIntent::Start)
        return stabilization_face_ok(status.face) && stabilization_origin_axis_ok(status.origin_axis) &&
            pid_configuration_name_ok(status.pid_preset);
    return status.intent == StabilizationIntent::Stop && !status.stabilized &&
        status.face == StabilizationFace::Invalid &&
        status.origin_axis == StabilizationOriginAxis::Invalid && status.pid_preset[0] == '\0';
}

} // namespace adcs
