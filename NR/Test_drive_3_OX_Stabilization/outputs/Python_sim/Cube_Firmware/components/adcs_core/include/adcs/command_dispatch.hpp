#pragma once
// Typed command records keep wire parsing separate from control decisions.
#include "adcs/data_types.hpp"
#include "adcs/ground_station_calibration_transfer.hpp"
#include "adcs/pid_preset_catalog.hpp"
#include "adcs/stabilization_command.hpp"
#include <cstddef>
namespace adcs {
inline constexpr std::uint16_t kMotorFeedbackTimeoutMinMs = 100;
inline constexpr std::uint16_t kMotorFeedbackTimeoutMaxMs = 1500;
enum class RequestKind { GetStatus, GetCapabilities, MotorCheckStart, MotorCheckAbort,
                         MotorPulseStart, MotorPulseAbort,
                         SetWheelRpm, StopWheels,
                         GetMotorFeedbackTimeout, SetMotorFeedbackTimeout,
                         GetMoteusConfig,
                         GetPidPresets, SavePidPreset, ActivatePidPreset, DeletePidPreset,
                         ApplySensorCalibration, StabilizationCommand, GetStabilizationStatus,
                         GetEstimatorSources, SetEstimatorSources,
                         Unsupported, ReservedResponse };
enum class MoteusConfigParameter : std::uint8_t {
    MaxVelocity, MaxVelocityDerate, DefaultVelocityLimit, DefaultAccelLimit,
    MaxCurrentA, DefaultTimeoutS, TimeoutMode, TimeoutMaxTorqueNm,
    FaultTemperature, TemperatureMargin, FetJunctionFaultTemperature,
    FetJunctionTemperatureMargin, EnableMotorTemperature,
    MotorFaultTemperature, MotorTemperatureMargin, MotorThermistorOhm
};
inline constexpr const char* moteus_config_parameter_name(MoteusConfigParameter p) noexcept {
    switch (p) {
        case MoteusConfigParameter::MaxVelocity: return "servo.max_velocity";
        case MoteusConfigParameter::MaxVelocityDerate: return "servo.max_velocity_derate";
        case MoteusConfigParameter::DefaultVelocityLimit: return "servo.default_velocity_limit";
        case MoteusConfigParameter::DefaultAccelLimit: return "servo.default_accel_limit";
        case MoteusConfigParameter::MaxCurrentA: return "servo.max_current_A";
        case MoteusConfigParameter::DefaultTimeoutS: return "servo.default_timeout_s";
        case MoteusConfigParameter::TimeoutMode: return "servo.timeout_mode";
        case MoteusConfigParameter::TimeoutMaxTorqueNm: return "servo.timeout_max_torque_Nm";
        case MoteusConfigParameter::FaultTemperature: return "servo.fault_temperature";
        case MoteusConfigParameter::TemperatureMargin: return "servo.temperature_margin";
        case MoteusConfigParameter::FetJunctionFaultTemperature: return "servo.fet_junction_fault_temperature";
        case MoteusConfigParameter::FetJunctionTemperatureMargin: return "servo.fet_junction_temperature_margin";
        case MoteusConfigParameter::EnableMotorTemperature: return "servo.enable_motor_temperature";
        case MoteusConfigParameter::MotorFaultTemperature: return "servo.motor_fault_temperature";
        case MoteusConfigParameter::MotorTemperatureMargin: return "servo.motor_temperature_margin";
        case MoteusConfigParameter::MotorThermistorOhm: return "servo.motor_thermistor_ohm";
    }
    return "";
}
inline bool parse_moteus_config_parameter(const char* name,
                                           MoteusConfigParameter& out) noexcept {
    if (!name) return false;
    constexpr MoteusConfigParameter values[]{
        MoteusConfigParameter::MaxVelocity, MoteusConfigParameter::MaxVelocityDerate,
        MoteusConfigParameter::DefaultVelocityLimit, MoteusConfigParameter::DefaultAccelLimit,
        MoteusConfigParameter::MaxCurrentA, MoteusConfigParameter::DefaultTimeoutS,
        MoteusConfigParameter::TimeoutMode, MoteusConfigParameter::TimeoutMaxTorqueNm,
        MoteusConfigParameter::FaultTemperature, MoteusConfigParameter::TemperatureMargin,
        MoteusConfigParameter::FetJunctionFaultTemperature,
        MoteusConfigParameter::FetJunctionTemperatureMargin,
        MoteusConfigParameter::EnableMotorTemperature,
        MoteusConfigParameter::MotorFaultTemperature,
        MoteusConfigParameter::MotorTemperatureMargin,
        MoteusConfigParameter::MotorThermistorOhm};
    for (const auto value : values) {
        const char* candidate = moteus_config_parameter_name(value);
        std::size_t i = 0;
        while (name[i] && candidate[i] && name[i] == candidate[i]) ++i;
        if (!name[i] && !candidate[i]) { out = value; return true; }
    }
    return false;
}
struct CommandRequest {
    RequestKind kind = RequestKind::Unsupported;
    std::uint64_t sequence = 0;
    bool empty_data = false;
    bool payload_valid = false;
    std::uint64_t power_percent = 0;
    std::uint64_t wheel_index = 0;
    std::uint64_t feedback_timeout_ms = 0;
    MoteusConfigParameter moteus_config_parameter = MoteusConfigParameter::MaxVelocity;
    double target_rpm = 0.0;
    PidConfiguration pid_configuration{};
    GroundStationCalibrationTransferV1 sensor_calibration{};
    StabilizationRequest stabilization{};
    bool gyro_enabled = true;
    bool magnetometer_enabled = true;
    bool camera_enabled = false;
};
struct CommandDecision {
    bool close_session = false;
    bool accepted = false;
    bool send_status = false;
    bool send_capabilities = false;
    bool send_rejection = false;
    bool send_motor_status = false;
    const char* rejection_reason = "UNSUPPORTED";
};
// Typed, side-effect-free C2 dispatch. JSON validation happens in the adapter.
[[nodiscard]] inline CommandDecision dispatch_command(const CommandRequest& r) noexcept {
    if (r.kind == RequestKind::ReservedResponse) return {true, false, false, false, false, false, "UNSUPPORTED"};
    if (r.kind == RequestKind::GetStatus)
        return {false, r.payload_valid, r.payload_valid, false, false, false, "UNSUPPORTED"};
    if (r.kind == RequestKind::GetCapabilities && r.payload_valid)
        return {false, true, false, true, false, false, "UNSUPPORTED"};
    if (r.kind == RequestKind::Unsupported)
        return {false, false, false, false, false, false, "UNKNOWN_COMMAND"};
    if (!r.payload_valid)
        return {false, false, false, false, true, false, "BAD_PAYLOAD"};
    return {false, false, false, false, true, false, "UNSUPPORTED"};
}
}  // namespace adcs
