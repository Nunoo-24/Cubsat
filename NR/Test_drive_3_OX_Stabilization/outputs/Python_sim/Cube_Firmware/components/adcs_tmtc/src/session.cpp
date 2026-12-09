#include "adcs_tmtc/session.hpp"
#include "adcs_tmtc/features/calibration/sensor_calibration_command.hpp"
#include "adcs/battery_monitor.hpp"
#include "adcs/attitude_projection.hpp"
#include "adcs/operating_mode.hpp"
#include <nlohmann/json.hpp>
#include <algorithm>
#include <cstring>
#include <cmath>
#include <string>

namespace adcs_tmtc {
namespace {
using Json = nlohmann::json;
// Match Python str.strip() whitespace on validated UTF-8 strings. This is an
// identifier predicate; JSON syntax/Unicode decoding is entirely the library's.
bool nonblank(const std::string& s) {
    for (std::size_t i = 0; i < s.size();) {
        const auto b = static_cast<unsigned char>(s[i++]);
        std::uint32_t cp = b;
        unsigned continuation = 0;
        if (b >= 0xF0) { cp = b & 7U; continuation = 3; }
        else if (b >= 0xE0) { cp = b & 15U; continuation = 2; }
        else if (b >= 0xC0) { cp = b & 31U; continuation = 1; }
        while (continuation-- && i < s.size()) cp = (cp << 6U) | (static_cast<unsigned char>(s[i++]) & 63U);
        const bool space = (cp >= 9 && cp <= 13) || (cp >= 0x1C && cp <= 0x20) ||
            cp == 0x85 || cp == 0xA0 || cp == 0x1680 || (cp >= 0x2000 && cp <= 0x200A) ||
            cp == 0x2028 || cp == 0x2029 || cp == 0x202F || cp == 0x205F || cp == 0x3000;
        if (!space) return true;
    }
    return false;
}

bool finite_vector(const adcs::Vector3& v) {
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

std::string base64_chunk(const std::uint8_t* bytes, std::size_t size) {
    static constexpr char alphabet[] =
        "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    std::string out;
    out.reserve(((size + 2) / 3) * 4);
    for (std::size_t i = 0; i < size; i += 3) {
        const std::uint32_t a = bytes[i];
        const bool have_b = i + 1 < size;
        const bool have_c = i + 2 < size;
        const std::uint32_t b = have_b ? bytes[i + 1] : 0;
        const std::uint32_t c = have_c ? bytes[i + 2] : 0;
        out.push_back(alphabet[(a >> 2U) & 0x3fU]);
        out.push_back(alphabet[((a & 0x03U) << 4U) | ((b >> 4U) & 0x0fU)]);
        out.push_back(have_b ? alphabet[((b & 0x0fU) << 2U) | ((c >> 6U) & 0x03U)] : '=');
        out.push_back(have_c ? alphabet[c & 0x3fU] : '=');
    }
    return out;
}

// SAX avoids a recursive DOM for untrusted input. A 1024-byte bound also bounds
// the library parser's iterative state/string storage. Extra envelope members
// are ignored, but their complete JSON syntax must still be valid.
class RequestSax final : public nlohmann::json_sax<Json> {
    enum Slot { Other, Version, Seq, Id, Time, Data } slot_ = Other;
    enum PayloadSlot { PayloadOther, PowerPercent, PresetName, KpRpm, KiRpm, KdRpm,
                       CalibrationSchema,
                       CalibrationFrame, CalibrationUnits, CalibrationAccelCoverage,
                       CalibrationMagCoverage, CalM00, CalM01, CalM02, CalM10, CalM11,
                       CalM12, CalM20, CalM21, CalM22, CalGbx, CalGby, CalGbz,
                       CalMwx, CalMwy, CalMwz, StabilizationIntentSlot, StabilizationFaceSlot,
                       StabilizationAxisSlot, StabilizationPresetSlot, SourceGyro,
                       SourceMagnetometer, SourceCamera, WheelIndex, TargetRpm,
                       MoteusConfigParameterSlot, FeedbackTimeoutMs } payload_slot_ = PayloadOther;
    unsigned depth_ = 0;
    bool root_object_ = false;
    bool version_ = false, seq_ = false, id_ = false, time_ = false, data_ = false;
    bool data_object_ = false, power_key_ = false, power_seen_ = false;
    bool power_type_ok_ = false, payload_extra_ = false;
    bool wheel_index_key_ = false, wheel_index_seen_ = false, wheel_index_ok_ = false;
    bool moteus_config_parameter_key_ = false, moteus_config_parameter_seen_ = false,
         moteus_config_parameter_ok_ = false;
    bool target_rpm_key_ = false, target_rpm_seen_ = false, target_rpm_ok_ = false;
    bool feedback_timeout_key_ = false, feedback_timeout_seen_ = false,
         feedback_timeout_ok_ = false;
    bool preset_name_key_ = false, preset_name_seen_ = false, preset_name_ok_ = false;
    bool stabilization_intent_key_ = false, stabilization_intent_seen_ = false;
    bool stabilization_face_key_ = false, stabilization_face_seen_ = false, stabilization_face_ok_ = false;
    bool stabilization_axis_key_ = false, stabilization_axis_seen_ = false, stabilization_axis_ok_ = false;
    bool stabilization_preset_key_ = false, stabilization_preset_seen_ = false,
         stabilization_preset_ok_ = false;
    bool source_keys_[3]{};
    bool source_seen_[3]{};
    bool source_values_[3]{};
    bool pid_numeric_keys_[3]{};
    bool pid_numeric_seen_[3]{};
    bool pid_numeric_ok_[3]{};
    bool calibration_schema_key_ = false, calibration_schema_seen_ = false,
         calibration_schema_ok_ = false;
    bool calibration_frame_key_ = false, calibration_frame_seen_ = false,
         calibration_frame_ok_ = false;
    bool calibration_units_key_ = false, calibration_units_seen_ = false,
         calibration_units_ok_ = false;
    bool calibration_accel_key_ = false, calibration_accel_seen_ = false,
         calibration_accel_ok_ = false;
    bool calibration_mag_key_ = false, calibration_mag_seen_ = false,
         calibration_mag_ok_ = false;
    bool calibration_numeric_keys_[15]{};
    bool calibration_numeric_seen_[15]{};
    bool calibration_numeric_ok_[15]{};
    static int pid_numeric_index(PayloadSlot slot) {
        switch (slot) {
            case KpRpm: return 0; case KiRpm: return 1; case KdRpm: return 2;
            default: return -1;
        }
    }
    static int calibration_numeric_index(PayloadSlot slot) {
        if (slot >= CalM00 && slot <= CalMwz) return static_cast<int>(slot) - static_cast<int>(CalM00);
        return -1;
    }
    static int source_index(PayloadSlot slot) {
        switch (slot) {
            case SourceGyro: return 0;
            case SourceMagnetometer: return 1;
            case SourceCamera: return 2;
            default: return -1;
        }
    }
    void calibration_numeric(double value) {
        const int index = calibration_numeric_index(payload_slot_);
        if (index < 0 || depth_ != 2 || slot_ != Data) return;
        const auto i = static_cast<std::size_t>(index);
        if (calibration_numeric_seen_[i]) payload_extra_ = true;
        calibration_numeric_seen_[i] = true;
        calibration_numeric_ok_[i] = std::isfinite(value);
        if (!calibration_numeric_ok_[i]) return;
        auto& calibration = request.sensor_calibration;
        if (i < 9) calibration.sensor_to_body.m[i / 3][i % 3] = value;
        else if (i < 12) {
            if (i == 9) calibration.gyro_bias_sensor_rad_s.x = value;
            else if (i == 10) calibration.gyro_bias_sensor_rad_s.y = value;
            else calibration.gyro_bias_sensor_rad_s.z = value;
        } else {
            if (i == 12) calibration.magnetic_reference_world_T.x = value;
            else if (i == 13) calibration.magnetic_reference_world_T.y = value;
            else calibration.magnetic_reference_world_T.z = value;
        }
    }
    void pid_numeric(double value) {
        const int index = pid_numeric_index(payload_slot_);
        if (index < 0 || depth_ != 2 || slot_ != Data) return;
        const auto i = static_cast<std::size_t>(index);
        if (pid_numeric_seen_[i]) payload_extra_ = true;
        pid_numeric_seen_[i] = true;
        pid_numeric_ok_[i] = std::isfinite(value);
        if (!pid_numeric_ok_[i]) return;
        switch (payload_slot_) {
            case KpRpm: request.pid_configuration.kp_rpm_per_rad = value; break;
            case KiRpm: request.pid_configuration.ki_rpm_per_rad_s = value; break;
            case KdRpm: request.pid_configuration.kd_rpm_s_per_rad = value; break;
            default: break;
        }
    }
    void wrong_payload_scalar() {
        if (depth_ == 2 && slot_ == Data) payload_extra_ = true;
    }
    void integer(std::uint64_t value, bool nonnegative) {
        if (depth_ == 2 && slot_ == Data && payload_slot_ == CalibrationSchema) {
            if (calibration_schema_seen_) payload_extra_ = true;
            calibration_schema_seen_ = true;
            calibration_schema_ok_ = nonnegative && value == adcs::kGroundStationCalibrationSchema;
            if (nonnegative && value <= UINT32_MAX)
                request.sensor_calibration.schema_version = static_cast<std::uint32_t>(value);
            return;
        }
        if (depth_ == 2 && slot_ == Data && payload_slot_ == PowerPercent) {
            if (power_seen_) payload_extra_ = true;
            power_seen_ = true;
            power_type_ok_ = nonnegative;
            if (nonnegative) request.power_percent = value;
            return;
        }
        if (depth_ == 2 && slot_ == Data && payload_slot_ == FeedbackTimeoutMs) {
            if (feedback_timeout_seen_) payload_extra_ = true;
            feedback_timeout_seen_ = true;
            feedback_timeout_ok_ = nonnegative && value >= adcs::kMotorFeedbackTimeoutMinMs &&
                                   value <= adcs::kMotorFeedbackTimeoutMaxMs;
            if (nonnegative) request.feedback_timeout_ms = value;
            return;
        }
        if (pid_numeric_index(payload_slot_) >= 0) {
            pid_numeric(static_cast<double>(nonnegative ? value : 0));
            if (!nonnegative) pid_numeric_ok_[static_cast<std::size_t>(pid_numeric_index(payload_slot_))] = false;
            return;
        }
        wrong_payload_scalar();
        if (depth_ != 1) return;
        const bool valid = nonnegative && value <= kMaxWireInteger;
        if (slot_ == Version) version_ = valid && value == 1;
        if (slot_ == Seq) { seq_ = valid; request.sequence = value; }
        if (slot_ == Time) time_ = valid;
    }
public:
    adcs::CommandRequest request;
    bool null() override { wrong_payload_scalar(); return true; }
    bool boolean(bool value) override {
        const int index = source_index(payload_slot_);
        if (depth_ == 2 && slot_ == Data && index >= 0) {
            const auto i = static_cast<std::size_t>(index);
            if (source_seen_[i]) payload_extra_ = true;
            source_seen_[i] = true;
            source_values_[i] = value;
            return true;
        }
        wrong_payload_scalar();
        return true;
    }
    bool number_integer(number_integer_t n) override {
        if (depth_ == 2 && slot_ == Data && payload_slot_ == TargetRpm) {
            if (target_rpm_seen_) payload_extra_ = true;
            target_rpm_seen_ = true;
            target_rpm_ok_ = std::isfinite(static_cast<double>(n)) && n >= -3000 && n <= 3000;
            request.target_rpm = static_cast<double>(n);
        } else if (depth_ == 2 && slot_ == Data && payload_slot_ == WheelIndex) {
            if (wheel_index_seen_) payload_extra_ = true;
            wheel_index_seen_ = true;
            wheel_index_ok_ = n >= 1 && n <= 3;
            if (wheel_index_ok_) request.wheel_index = static_cast<std::uint64_t>(n);
        } else if (depth_ == 2 && slot_ == Data && payload_slot_ == FeedbackTimeoutMs) {
            if (feedback_timeout_seen_) payload_extra_ = true;
            feedback_timeout_seen_ = true;
            feedback_timeout_ok_ = n >= adcs::kMotorFeedbackTimeoutMinMs &&
                                   n <= adcs::kMotorFeedbackTimeoutMaxMs;
            if (feedback_timeout_ok_) request.feedback_timeout_ms = static_cast<std::uint64_t>(n);
        } else if (calibration_numeric_index(payload_slot_) >= 0) calibration_numeric(static_cast<double>(n));
        else integer(static_cast<std::uint64_t>(n), n >= 0);
        return true;
    }
    bool number_unsigned(number_unsigned_t n) override {
        if (depth_ == 2 && slot_ == Data && payload_slot_ == TargetRpm) {
            if (target_rpm_seen_) payload_extra_ = true;
            target_rpm_seen_ = true;
            target_rpm_ok_ = n <= 3000;
            request.target_rpm = static_cast<double>(n);
        } else if (depth_ == 2 && slot_ == Data && payload_slot_ == WheelIndex) {
            if (wheel_index_seen_) payload_extra_ = true;
            wheel_index_seen_ = true;
            wheel_index_ok_ = n >= 1 && n <= 3;
            request.wheel_index = n;
        } else if (depth_ == 2 && slot_ == Data && payload_slot_ == FeedbackTimeoutMs) {
            if (feedback_timeout_seen_) payload_extra_ = true;
            feedback_timeout_seen_ = true;
            feedback_timeout_ok_ = n >= adcs::kMotorFeedbackTimeoutMinMs &&
                                   n <= adcs::kMotorFeedbackTimeoutMaxMs;
            if (feedback_timeout_ok_) request.feedback_timeout_ms = n;
        } else if (calibration_numeric_index(payload_slot_) >= 0) calibration_numeric(static_cast<double>(n));
        else integer(n, true);
        return true;
    }
    bool number_float(number_float_t n, const string_t&) override {
        if (depth_ == 2 && slot_ == Data && payload_slot_ == WheelIndex) {
            if (wheel_index_seen_) payload_extra_ = true;
            wheel_index_seen_ = true;
            wheel_index_ok_ = false;
            return std::isfinite(n);
        }
        if (depth_ == 2 && slot_ == Data && payload_slot_ == TargetRpm) {
            if (target_rpm_seen_) payload_extra_ = true;
            target_rpm_seen_ = true;
            target_rpm_ok_ = std::isfinite(n) && n >= -3000.0 && n <= 3000.0;
            request.target_rpm = n;
            return std::isfinite(n);
        }
        if (depth_ == 2 && slot_ == Data && payload_slot_ == PowerPercent) {
            if (power_seen_) payload_extra_ = true;
            power_seen_ = true; power_type_ok_ = false; return std::isfinite(n);
        }
        if (pid_numeric_index(payload_slot_) >= 0) {
            pid_numeric(n);
            return std::isfinite(n);
        }
        if (calibration_numeric_index(payload_slot_) >= 0) {
            calibration_numeric(n);
            return std::isfinite(n);
        }
        if (depth_ == 2 && slot_ == Data && payload_slot_ == CalibrationSchema) {
            if (calibration_schema_seen_) payload_extra_ = true;
            calibration_schema_seen_ = true;
            calibration_schema_ok_ = false;
            return std::isfinite(n);
        }
        wrong_payload_scalar();
        return std::isfinite(n);
    }
    bool string(string_t& value) override {
        if (depth_ == 1 && slot_ == Id) {
            id_ = nonblank(value);
            request.kind = value == "GET_STATUS" ? adcs::RequestKind::GetStatus :
                value == "GET_CAPABILITIES" ? adcs::RequestKind::GetCapabilities :
                value == "MOTOR_CHECK_START" ? adcs::RequestKind::MotorCheckStart :
                value == "MOTOR_CHECK_ABORT" ? adcs::RequestKind::MotorCheckAbort :
                value == "MOTOR_PULSE_START" ? adcs::RequestKind::MotorPulseStart :
                value == "MOTOR_PULSE_ABORT" ? adcs::RequestKind::MotorPulseAbort :
                value == "SET_WHEEL_RPM" ? adcs::RequestKind::SetWheelRpm :
                value == "STOP_WHEELS" ? adcs::RequestKind::StopWheels :
                value == "GET_MOTOR_FEEDBACK_TIMEOUT" ? adcs::RequestKind::GetMotorFeedbackTimeout :
                value == "SET_MOTOR_FEEDBACK_TIMEOUT" ? adcs::RequestKind::SetMotorFeedbackTimeout :
                value == "GET_MOTEUS_CONFIG" ? adcs::RequestKind::GetMoteusConfig :
                value == "GET_PID_PRESETS" ? adcs::RequestKind::GetPidPresets :
                value == "SAVE_PID_PRESET" ? adcs::RequestKind::SavePidPreset :
                value == "ACTIVATE_PID_PRESET" ? adcs::RequestKind::ActivatePidPreset :
                value == "DELETE_PID_PRESET" ? adcs::RequestKind::DeletePidPreset :
                value == "APPLY_SENSOR_CALIBRATION" ? adcs::RequestKind::ApplySensorCalibration :
                value == "STABILIZATION_COMMAND" ? adcs::RequestKind::StabilizationCommand :
                value == "GET_STABILIZATION_STATUS" ? adcs::RequestKind::GetStabilizationStatus :
                value == "GET_ESTIMATOR_SOURCES" ? adcs::RequestKind::GetEstimatorSources :
                value == "SET_ESTIMATOR_SOURCES" ? adcs::RequestKind::SetEstimatorSources :
                (value == "ACK" || value == "SYSTEM_STATUS" || value == "ATTITUDE_DATA" ||
                 value == "ATTITUDE_3D_DATA" || value == "IMU_DATA" || value == "MAG_DATA" ||
                 value == "SENSOR_STATUS" || value == "BATTERY_DATA" ||
                 value == "CAMERA_FRAME_CHUNK" || value == "CAPABILITIES" ||
                 value == "COMMAND_REJECTED" || value == "MOTOR_CHECK_STATUS" ||
                 value == "MOTOR_PULSE_STATUS" ||
                 value == "MOTOR_SPEEDS" || value == "MOTOR_DIAGNOSTICS" ||
                 value == "MOTOR_FEEDBACK_TIMEOUT_STATUS" ||
                 value == "MOTEUS_CONFIG_DATA" ||
                 value == "PID_PRESETS" || value == "PID_PRESET_STATUS" ||
                 value == "SENSOR_CALIBRATION_STATUS" || value == "STABILIZATION_STATUS" ||
                 value == "ESTIMATOR_SOURCES_STATUS")
                    ? adcs::RequestKind::ReservedResponse : adcs::RequestKind::Unsupported;
        }
        if (depth_ == 2 && slot_ == Data && payload_slot_ == MoteusConfigParameterSlot) {
            if (moteus_config_parameter_seen_) payload_extra_ = true;
            moteus_config_parameter_seen_ = true;
            moteus_config_parameter_ok_ = adcs::parse_moteus_config_parameter(
                value.c_str(), request.moteus_config_parameter);
            if (!moteus_config_parameter_ok_) payload_extra_ = true;
            return true;
        }
        if (depth_ == 2 && slot_ == Data && payload_slot_ == PresetName) {
            if (preset_name_seen_) payload_extra_ = true;
            preset_name_seen_ = true;
            preset_name_ok_ = value.size() < adcs::kPidConfigurationNameCapacity;
            if (preset_name_ok_) {
                std::memcpy(request.pid_configuration.name, value.data(), value.size());
                request.pid_configuration.name[value.size()] = '\0';
                preset_name_ok_ = adcs::pid_configuration_name_ok(request.pid_configuration.name);
            }
            return true;
        }
        if (depth_ == 2 && slot_ == Data && payload_slot_ == StabilizationIntentSlot) {
            if (stabilization_intent_seen_) payload_extra_ = true;
            stabilization_intent_seen_ = true;
            if (value == "START") request.stabilization.intent = adcs::StabilizationIntent::Start;
            else if (value == "STOP") request.stabilization.intent = adcs::StabilizationIntent::Stop;
            else { request.stabilization.intent = adcs::StabilizationIntent::Invalid; payload_extra_ = true; }
            return true;
        }
        if (depth_ == 2 && slot_ == Data && payload_slot_ == StabilizationFaceSlot) {
            if (stabilization_face_seen_) payload_extra_ = true;
            stabilization_face_seen_ = true;
            const char* names[] = {"+X", "-X", "+Y", "-Y", "+Z", "-Z"};
            const adcs::StabilizationFace faces[] = {adcs::StabilizationFace::PosX,
                adcs::StabilizationFace::NegX, adcs::StabilizationFace::PosY,
                adcs::StabilizationFace::NegY, adcs::StabilizationFace::PosZ,
                adcs::StabilizationFace::NegZ};
            stabilization_face_ok_ = false;
            for (std::size_t i = 0; i < 6; ++i) if (value == names[i]) {
                request.stabilization.face = faces[i]; stabilization_face_ok_ = true; break;
            }
            if (!stabilization_face_ok_) payload_extra_ = true;
            return true;
        }
        if (depth_ == 2 && slot_ == Data && payload_slot_ == StabilizationAxisSlot) {
            if (stabilization_axis_seen_) payload_extra_ = true;
            stabilization_axis_seen_ = true;
            const char* names[] = {"+OX", "-OX", "+OY", "-OY", "+OZ", "-OZ"};
            const adcs::StabilizationOriginAxis axes[] = {adcs::StabilizationOriginAxis::PosOx,
                adcs::StabilizationOriginAxis::NegOx, adcs::StabilizationOriginAxis::PosOy,
                adcs::StabilizationOriginAxis::NegOy, adcs::StabilizationOriginAxis::PosOz,
                adcs::StabilizationOriginAxis::NegOz};
            stabilization_axis_ok_ = false;
            for (std::size_t i = 0; i < 6; ++i) if (value == names[i]) {
                request.stabilization.origin_axis = axes[i]; stabilization_axis_ok_ = true; break;
            }
            if (!stabilization_axis_ok_) payload_extra_ = true;
            return true;
        }
        if (depth_ == 2 && slot_ == Data && payload_slot_ == StabilizationPresetSlot) {
            if (stabilization_preset_seen_) payload_extra_ = true;
            stabilization_preset_seen_ = true;
            stabilization_preset_ok_ = value.size() < adcs::kPidConfigurationNameCapacity;
            if (stabilization_preset_ok_) {
                std::memcpy(request.stabilization.pid_preset, value.data(), value.size());
                request.stabilization.pid_preset[value.size()] = '\0';
                stabilization_preset_ok_ = adcs::pid_configuration_name_ok(request.stabilization.pid_preset);
            }
            if (!stabilization_preset_ok_) payload_extra_ = true;
            return true;
        }
        if (depth_ == 2 && slot_ == Data && payload_slot_ == CalibrationFrame) {
            if (calibration_frame_seen_) payload_extra_ = true;
            calibration_frame_seen_ = true;
            calibration_frame_ok_ = value == "CUBE_BODY_SENSOR_TO_BODY_MAGNETIC_NEU";
            request.sensor_calibration.frame = calibration_frame_ok_ ?
                adcs::CalibrationTransferFrame::CubeBodySensorToBody_MagneticNorthEastUpWorld :
                adcs::CalibrationTransferFrame::Unknown;
            return true;
        }
        if (depth_ == 2 && slot_ == Data && payload_slot_ == CalibrationUnits) {
            if (calibration_units_seen_) payload_extra_ = true;
            calibration_units_seen_ = true;
            calibration_units_ok_ = value == "SI";
            request.sensor_calibration.units = calibration_units_ok_ ? adcs::CalibrationTransferUnit::SI :
                adcs::CalibrationTransferUnit::Unknown;
            return true;
        }
        if (depth_ == 2 && slot_ == Data && payload_slot_ == CalibrationAccelCoverage) {
            if (calibration_accel_seen_) payload_extra_ = true;
            calibration_accel_seen_ = true;
            calibration_accel_ok_ = value == "UNCALIBRATED";
            request.sensor_calibration.accelerometer_static_correction = calibration_accel_ok_ ?
                adcs::CalibrationCoverage::Uncalibrated : adcs::CalibrationCoverage::Unknown;
            return true;
        }
        if (depth_ == 2 && slot_ == Data && payload_slot_ == CalibrationMagCoverage) {
            if (calibration_mag_seen_) payload_extra_ = true;
            calibration_mag_seen_ = true;
            calibration_mag_ok_ = value == "UNCALIBRATED";
            request.sensor_calibration.magnetometer_hard_soft_iron = calibration_mag_ok_ ?
                adcs::CalibrationCoverage::Uncalibrated : adcs::CalibrationCoverage::Unknown;
            return true;
        }
        wrong_payload_scalar();
        return true;
    }
    bool binary(binary_t&) override { return false; }
    bool start_object(std::size_t) override {
        if (depth_ == 0) root_object_ = true;
        if (depth_ == 1 && slot_ == Data) {
            data_ = data_object_ = true;
            request.empty_data = true;
        }
        else if (depth_ >= 2 && slot_ == Data) payload_extra_ = true;
        ++depth_; return true;
    }
    bool end_object() override { --depth_; return true; }
    bool start_array(std::size_t) override {
        if (depth_ >= 1 && slot_ == Data) payload_extra_ = true;
        ++depth_; return true;
    }
    bool end_array() override { --depth_; return true; }
    bool key(string_t& key) override {
        if (depth_ == 2 && slot_ == Data) {
            request.empty_data = false;
            if (key == "power_percent") {
                if (power_key_) payload_extra_ = true;
                power_key_ = true;
                payload_slot_ = PowerPercent;
            } else if (key == "wheel_index") {
                if (wheel_index_key_) payload_extra_ = true;
                wheel_index_key_ = true; payload_slot_ = WheelIndex;
            } else if (key == "target_rpm") {
                if (target_rpm_key_) payload_extra_ = true;
                target_rpm_key_ = true; payload_slot_ = TargetRpm;
            } else if (key == "timeout_ms") {
                if (feedback_timeout_key_) payload_extra_ = true;
                feedback_timeout_key_ = true; payload_slot_ = FeedbackTimeoutMs;
            } else if (key == "parameter") {
                if (moteus_config_parameter_key_) payload_extra_ = true;
                moteus_config_parameter_key_ = true; payload_slot_ = MoteusConfigParameterSlot;
            } else if (key == "name") {
                if (preset_name_key_) payload_extra_ = true;
                preset_name_key_ = true; payload_slot_ = PresetName;
            } else if (key == "intent") {
                if (stabilization_intent_key_) payload_extra_ = true;
                stabilization_intent_key_ = true; payload_slot_ = StabilizationIntentSlot;
            } else if (key == "face") {
                if (stabilization_face_key_) payload_extra_ = true;
                stabilization_face_key_ = true; payload_slot_ = StabilizationFaceSlot;
            } else if (key == "origin_axis") {
                if (stabilization_axis_key_) payload_extra_ = true;
                stabilization_axis_key_ = true; payload_slot_ = StabilizationAxisSlot;
            } else if (key == "pid_preset") {
                if (stabilization_preset_key_) payload_extra_ = true;
                stabilization_preset_key_ = true; payload_slot_ = StabilizationPresetSlot;
            } else if (key == "gyro_enabled") {
                if (source_keys_[0]) payload_extra_ = true;
                source_keys_[0] = true; payload_slot_ = SourceGyro;
            } else if (key == "magnetometer_enabled") {
                if (source_keys_[1]) payload_extra_ = true;
                source_keys_[1] = true; payload_slot_ = SourceMagnetometer;
            } else if (key == "camera_enabled") {
                if (source_keys_[2]) payload_extra_ = true;
                source_keys_[2] = true; payload_slot_ = SourceCamera;
            } else if (key == "kp_rpm_per_rad") {
                if (pid_numeric_keys_[0]) payload_extra_ = true;
                pid_numeric_keys_[0] = true; payload_slot_ = KpRpm;
            } else if (key == "ki_rpm_per_rad_s") {
                if (pid_numeric_keys_[1]) payload_extra_ = true;
                pid_numeric_keys_[1] = true; payload_slot_ = KiRpm;
            } else if (key == "kd_rpm_s_per_rad") {
                if (pid_numeric_keys_[2]) payload_extra_ = true;
                pid_numeric_keys_[2] = true; payload_slot_ = KdRpm;
            } else if (key == "schema_version") {
                if (calibration_schema_key_) payload_extra_ = true;
                calibration_schema_key_ = true; payload_slot_ = CalibrationSchema;
            } else if (key == "frame") {
                if (calibration_frame_key_) payload_extra_ = true;
                calibration_frame_key_ = true; payload_slot_ = CalibrationFrame;
            } else if (key == "units") {
                if (calibration_units_key_) payload_extra_ = true;
                calibration_units_key_ = true; payload_slot_ = CalibrationUnits;
            } else if (key == "accel_static_correction") {
                if (calibration_accel_key_) payload_extra_ = true;
                calibration_accel_key_ = true; payload_slot_ = CalibrationAccelCoverage;
            } else if (key == "mag_hard_soft_iron") {
                if (calibration_mag_key_) payload_extra_ = true;
                calibration_mag_key_ = true; payload_slot_ = CalibrationMagCoverage;
            } else if (key.size() == 3 && key[0] == 'm' && key[1] >= '0' && key[1] <= '2' &&
                       key[2] >= '0' && key[2] <= '2') {
                const auto index = static_cast<std::size_t>((key[1] - '0') * 3 + (key[2] - '0'));
                if (calibration_numeric_keys_[index]) payload_extra_ = true;
                calibration_numeric_keys_[index] = true;
                payload_slot_ = static_cast<PayloadSlot>(static_cast<int>(CalM00) + static_cast<int>(index));
            } else if (key == "gbx" || key == "gby" || key == "gbz") {
                const auto index = static_cast<std::size_t>(9 + key[2] - 'x');
                if (calibration_numeric_keys_[index]) payload_extra_ = true;
                calibration_numeric_keys_[index] = true;
                payload_slot_ = static_cast<PayloadSlot>(static_cast<int>(CalGbx) + static_cast<int>(index - 9));
            } else if (key == "mrx" || key == "mry" || key == "mrz") {
                const auto index = static_cast<std::size_t>(12 + key[2] - 'x');
                if (calibration_numeric_keys_[index]) payload_extra_ = true;
                calibration_numeric_keys_[index] = true;
                payload_slot_ = static_cast<PayloadSlot>(static_cast<int>(CalMwx) + static_cast<int>(index - 12));
            } else {
                payload_extra_ = true;
                payload_slot_ = PayloadOther;
            }
            return true;
        }
        if (depth_ != 1) return true;
        slot_ = key == "version" ? Version : key == "seq" ? Seq : key == "msg_id" ? Id :
                key == "t_ms" ? Time : key == "data" ? Data : Other;
        // Duplicate keys follow the existing Python last-value policy.
        if (slot_ == Version) version_ = false;
        if (slot_ == Seq) seq_ = false;
        if (slot_ == Id) id_ = false;
        if (slot_ == Time) time_ = false;
        if (slot_ == Data) {
            data_ = false; data_object_ = false; request.empty_data = false;
            power_key_ = power_seen_ = power_type_ok_ = payload_extra_ = false;
            request.power_percent = 0;
            wheel_index_key_ = wheel_index_seen_ = wheel_index_ok_ = false;
            target_rpm_key_ = target_rpm_seen_ = target_rpm_ok_ = false;
            feedback_timeout_key_ = feedback_timeout_seen_ = feedback_timeout_ok_ = false;
            request.wheel_index = 0;
            request.target_rpm = 0.0;
            request.feedback_timeout_ms = 0;
            preset_name_key_ = preset_name_seen_ = preset_name_ok_ = false;
            stabilization_intent_key_ = stabilization_intent_seen_ = false;
            stabilization_face_key_ = stabilization_face_seen_ = stabilization_face_ok_ = false;
            stabilization_axis_key_ = stabilization_axis_seen_ = stabilization_axis_ok_ = false;
            stabilization_preset_key_ = stabilization_preset_seen_ = stabilization_preset_ok_ = false;
            std::memset(source_keys_, 0, sizeof(source_keys_));
            std::memset(source_seen_, 0, sizeof(source_seen_));
            std::memset(source_values_, 0, sizeof(source_values_));
            request.gyro_enabled = true;
            request.magnetometer_enabled = true;
            request.camera_enabled = false;
            std::memset(pid_numeric_keys_, 0, sizeof(pid_numeric_keys_));
            std::memset(pid_numeric_seen_, 0, sizeof(pid_numeric_seen_));
            std::memset(pid_numeric_ok_, 0, sizeof(pid_numeric_ok_));
            request.pid_configuration = {};
            request.stabilization = {};
            calibration_schema_key_ = calibration_schema_seen_ = calibration_schema_ok_ = false;
            calibration_frame_key_ = calibration_frame_seen_ = calibration_frame_ok_ = false;
            calibration_units_key_ = calibration_units_seen_ = calibration_units_ok_ = false;
            calibration_accel_key_ = calibration_accel_seen_ = calibration_accel_ok_ = false;
            calibration_mag_key_ = calibration_mag_seen_ = calibration_mag_ok_ = false;
            std::memset(calibration_numeric_keys_, 0, sizeof(calibration_numeric_keys_));
            std::memset(calibration_numeric_seen_, 0, sizeof(calibration_numeric_seen_));
            std::memset(calibration_numeric_ok_, 0, sizeof(calibration_numeric_ok_));
            request.sensor_calibration = {};
        }
        return true;
    }
    bool parse_error(std::size_t, const std::string&, const nlohmann::detail::exception&) override { return false; }
    bool valid() {
        if (!(root_object_ && version_ && seq_ && id_ && time_ && data_)) return false;
        switch (request.kind) {
            case adcs::RequestKind::GetStatus:
            case adcs::RequestKind::GetCapabilities:
                request.payload_valid = data_object_ && request.empty_data;
                break;
            case adcs::RequestKind::GetMoteusConfig:
                request.payload_valid = data_object_ && !payload_extra_ &&
                    wheel_index_key_ && wheel_index_seen_ && wheel_index_ok_ &&
                    moteus_config_parameter_key_ && moteus_config_parameter_seen_ &&
                    moteus_config_parameter_ok_;
                break;
            case adcs::RequestKind::MotorCheckStart:
                request.payload_valid = data_object_ && power_key_ && power_seen_ &&
                    power_type_ok_ && !payload_extra_;
                break;
            case adcs::RequestKind::MotorCheckAbort:
            case adcs::RequestKind::MotorPulseStart:
            case adcs::RequestKind::MotorPulseAbort:
            case adcs::RequestKind::StopWheels:
                request.payload_valid = data_object_ && request.empty_data;
                break;
            case adcs::RequestKind::SetWheelRpm:
                request.payload_valid = data_object_ && !payload_extra_ && wheel_index_key_ &&
                    wheel_index_seen_ && wheel_index_ok_ && target_rpm_key_ && target_rpm_seen_ &&
                    target_rpm_ok_ && std::isfinite(request.target_rpm) &&
                    request.target_rpm >= -3000.0 && request.target_rpm <= 3000.0;
                break;
            case adcs::RequestKind::GetMotorFeedbackTimeout:
                request.payload_valid = data_object_ && request.empty_data;
                break;
            case adcs::RequestKind::SetMotorFeedbackTimeout:
                request.payload_valid = data_object_ && !payload_extra_ && feedback_timeout_key_ &&
                    feedback_timeout_seen_ && feedback_timeout_ok_;
                break;
            case adcs::RequestKind::GetPidPresets:
                request.payload_valid = data_object_ && request.empty_data;
                break;
            case adcs::RequestKind::GetEstimatorSources:
                request.payload_valid = data_object_ && request.empty_data;
                break;
            case adcs::RequestKind::SetEstimatorSources:
                request.payload_valid = data_object_ && !payload_extra_;
                for (std::size_t i = 0; i < 3; ++i)
                    request.payload_valid = request.payload_valid && source_keys_[i] && source_seen_[i];
                request.gyro_enabled = source_values_[0];
                request.magnetometer_enabled = source_values_[1];
                request.camera_enabled = source_values_[2];
                break;
            case adcs::RequestKind::SavePidPreset:
                request.payload_valid = data_object_ && !power_key_ && preset_name_key_ && preset_name_seen_ &&
                    preset_name_ok_ && !payload_extra_;
                for (std::size_t i = 0; i < 3; ++i)
                    request.payload_valid = request.payload_valid && pid_numeric_keys_[i] &&
                        pid_numeric_seen_[i] && pid_numeric_ok_[i];
                request.payload_valid = request.payload_valid &&
                    adcs::pid_configuration_ok(request.pid_configuration);
                break;
            case adcs::RequestKind::ActivatePidPreset:
            case adcs::RequestKind::DeletePidPreset:
                request.payload_valid = data_object_ && !power_key_ &&
                    std::none_of(std::begin(pid_numeric_keys_), std::end(pid_numeric_keys_), [](bool v){return v;}) &&
                    preset_name_key_ && preset_name_seen_ &&
                    preset_name_ok_ && !payload_extra_;
                break;
            case adcs::RequestKind::ApplySensorCalibration: {
                bool valid = data_object_ && !payload_extra_ && calibration_schema_key_ &&
                    calibration_schema_seen_ && calibration_schema_ok_ &&
                    calibration_frame_key_ && calibration_frame_seen_ && calibration_frame_ok_ &&
                    calibration_units_key_ && calibration_units_seen_ && calibration_units_ok_ &&
                    calibration_accel_key_ && calibration_accel_seen_ && calibration_accel_ok_ &&
                    calibration_mag_key_ && calibration_mag_seen_ && calibration_mag_ok_ &&
                    request.sensor_calibration.schema_version == adcs::kGroundStationCalibrationSchema;
                for (std::size_t i = 0; i < 15; ++i)
                    valid = valid && calibration_numeric_keys_[i] && calibration_numeric_seen_[i] &&
                        calibration_numeric_ok_[i];
                const auto& transfer = request.sensor_calibration;
                valid = valid && adcs::calibration_transfer_detail::proper_rotation(transfer.sensor_to_body) &&
                    adcs::calibration_transfer_detail::gyro_bias_ok(transfer.gyro_bias_sensor_rad_s) &&
                    adcs::calibration_transfer_detail::magnetic_reference_ok(transfer.magnetic_reference_world_T);
                request.payload_valid = valid;
                break;
            }
            case adcs::RequestKind::GetStabilizationStatus:
                request.payload_valid = data_object_ && request.empty_data;
                break;
            case adcs::RequestKind::StabilizationCommand: {
                bool valid = data_object_ && stabilization_intent_key_ && stabilization_intent_seen_ &&
                    !payload_extra_;
                if (request.stabilization.intent == adcs::StabilizationIntent::Start) {
                    valid = valid && stabilization_face_key_ && stabilization_face_seen_ && stabilization_face_ok_ &&
                        stabilization_axis_key_ && stabilization_axis_seen_ && stabilization_axis_ok_ &&
                        stabilization_preset_key_ && stabilization_preset_seen_ && stabilization_preset_ok_;
                } else if (request.stabilization.intent == adcs::StabilizationIntent::Stop) {
                    valid = valid && !stabilization_face_key_ && !stabilization_axis_key_ &&
                        !stabilization_preset_key_;
                } else valid = false;
                request.payload_valid = valid && adcs::stabilization_request_ok(request.stabilization);
                break;
            }
            default:
                request.payload_valid = data_object_;
                break;
        }
        return true;
    }
};

Json envelope(std::uint64_t seq, std::uint64_t ms, const char* id, Json data) {
    return Json{{"version", 1}, {"seq", seq}, {"msg_id", id}, {"t_ms", ms}, {"data", std::move(data)}};
}
const char* motor_state_name(MotorCheckWireState state) {
    switch (state) {
        case MotorCheckWireState::Idle: return "IDLE";
        case MotorCheckWireState::Running: return "RUNNING";
        case MotorCheckWireState::Complete: return "COMPLETE";
        case MotorCheckWireState::Aborted: return "ABORTED";
        case MotorCheckWireState::Fault: return "FAULT";
    }
    return "FAULT";
}
const char* reject_name(CommandReject reason) {
    switch (reason) {
        case CommandReject::BadPayload: return "BAD_PAYLOAD";
        case CommandReject::OutOfRange: return "OUT_OF_RANGE";
        case CommandReject::Unsupported: return "UNSUPPORTED";
        case CommandReject::NotAllowedNow: return "NOT_ALLOWED_NOW";
        case CommandReject::None: return "UNSUPPORTED";
    }
    return "UNSUPPORTED";
}
const char* reject_detail(const char* reason) {
    if (std::strcmp(reason, "BAD_PAYLOAD") == 0) return "Command payload is invalid";
    if (std::strcmp(reason, "OUT_OF_RANGE") == 0) return "Value exceeds the advertised safe range";
    if (std::strcmp(reason, "NOT_ALLOWED_NOW") == 0) return "Motor check is not allowed in the current state";
    if (std::strcmp(reason, "UNKNOWN_COMMAND") == 0) return "Unknown command";
    return "Command is not enabled by the verified device profile";
}
Json motor_status_data(const MotorCheckStatus& status) {
    const char* detail = status.detail ? status.detail : "";
    std::size_t length = 0;
    while (length < 80 && detail[length] != '\0') ++length;
    const std::string bounded(detail, length);
    return Json{{"state", motor_state_name(status.state)}, {"motor_number", status.motor_number},
                {"power_percent", status.power_percent}, {"detail", bounded}};
}
const char* stabilization_state_name(adcs::StabilizationExecutionState state) {
    switch (state) {
        case adcs::StabilizationExecutionState::Idle: return "IDLE";
        case adcs::StabilizationExecutionState::Rejected: return "REJECTED";
        case adcs::StabilizationExecutionState::Queued: return "QUEUED";
        case adcs::StabilizationExecutionState::Running: return "RUNNING";
        case adcs::StabilizationExecutionState::Stabilized: return "STABILIZED";
        case adcs::StabilizationExecutionState::Stopped: return "STOPPED";
        case adcs::StabilizationExecutionState::Fault: return "FAULT";
    }
    return "FAULT";
}
const char* stabilization_intent_name(adcs::StabilizationIntent intent) {
    return intent == adcs::StabilizationIntent::Start ? "START" :
           intent == adcs::StabilizationIntent::Stop ? "STOP" : "";
}
const char* stabilization_face_name(adcs::StabilizationFace face) {
    switch (face) {
        case adcs::StabilizationFace::PosX: return "+X";
        case adcs::StabilizationFace::NegX: return "-X";
        case adcs::StabilizationFace::PosY: return "+Y";
        case adcs::StabilizationFace::NegY: return "-Y";
        case adcs::StabilizationFace::PosZ: return "+Z";
        case adcs::StabilizationFace::NegZ: return "-Z";
        case adcs::StabilizationFace::Invalid: return "";
    }
    return "";
}
const char* stabilization_axis_name(adcs::StabilizationOriginAxis axis) {
    switch (axis) {
        case adcs::StabilizationOriginAxis::PosOx: return "+OX";
        case adcs::StabilizationOriginAxis::NegOx: return "-OX";
        case adcs::StabilizationOriginAxis::PosOy: return "+OY";
        case adcs::StabilizationOriginAxis::NegOy: return "-OY";
        case adcs::StabilizationOriginAxis::PosOz: return "+OZ";
        case adcs::StabilizationOriginAxis::NegOz: return "-OZ";
        case adcs::StabilizationOriginAxis::Invalid: return "";
    }
    return "";
}
Json stabilization_status_data(const adcs::StabilizationStatus& status) {
    const char* detail = status.detail ? status.detail : "";
    std::size_t length = 0;
    while (length < 80 && detail[length] != '\0') ++length;
    return Json{{"state", stabilization_state_name(status.state)},
        {"accepted", status.accepted}, {"stabilized", status.stabilized},
        {"intent", stabilization_intent_name(status.intent)},
        {"face", stabilization_face_name(status.face)},
        {"origin_axis", stabilization_axis_name(status.origin_axis)},
        {"pid_preset", status.pid_preset}, {"detail", std::string(detail, length)}};
}
const char* pid_preset_status_name(adcs::PidPresetStatus status) {
    switch (status) {
        case adcs::PidPresetStatus::Ok: return "OK";
        case adcs::PidPresetStatus::InvalidName: return "INVALID_NAME";
        case adcs::PidPresetStatus::InvalidConfiguration: return "INVALID_CONFIGURATION";
        case adcs::PidPresetStatus::Full: return "FULL";
        case adcs::PidPresetStatus::NotFound: return "NOT_FOUND";
        case adcs::PidPresetStatus::ActivePreset: return "ACTIVE_PRESET";
        case adcs::PidPresetStatus::StorageFailure: return "STORAGE_FAILURE";
        case adcs::PidPresetStatus::CorruptActive: return "CORRUPT_ACTIVE";
        case adcs::PidPresetStatus::GenerationExhausted: return "GENERATION_EXHAUSTED";
        case adcs::PidPresetStatus::VerifyFailure: return "VERIFY_FAILURE";
        case adcs::PidPresetStatus::StabilizationRunning: return "STABILIZATION_RUNNING";
    }
    return "STORAGE_FAILURE";
}
Json pid_configuration_data(const adcs::PidConfiguration& config) {
    return Json{{"name", config.name}, {"generation", config.generation},
        {"kp_rpm_per_rad", config.kp_rpm_per_rad},
        {"ki_rpm_per_rad_s", config.ki_rpm_per_rad_s},
        {"kd_rpm_s_per_rad", config.kd_rpm_s_per_rad}};
}
Json pid_preset_list_item(const adcs::PidConfiguration& config) {
    return Json{{"name", config.name}, {"generation", config.generation},
        {"values", Json::array({config.kp_rpm_per_rad,
            config.ki_rpm_per_rad_s, config.kd_rpm_s_per_rad})}};
}
bool is_pid_preset_command(adcs::RequestKind kind) {
    return kind == adcs::RequestKind::GetPidPresets || kind == adcs::RequestKind::SavePidPreset ||
        kind == adcs::RequestKind::ActivatePidPreset || kind == adcs::RequestKind::DeletePidPreset;
}
const char* pid_preset_operation(adcs::RequestKind kind) {
    switch (kind) {
        case adcs::RequestKind::GetPidPresets: return "GET";
        case adcs::RequestKind::SavePidPreset: return "SAVE";
        case adcs::RequestKind::ActivatePidPreset: return "ACTIVATE";
        case adcs::RequestKind::DeletePidPreset: return "DELETE";
        default: return "UNKNOWN";
    }
}
}  // namespace

bool Session::reserve(std::size_t n) {
    if (error_ != SessionError::None) return false;
    if (n && (next_ > kMaxWireInteger || n - 1 > kMaxWireInteger - next_)) {
        error_ = SessionError::SequenceExhausted; return false;
    }
    return true;
}
bool Session::emit(const char* p, std::size_t n, OutputSink sink) {
    if (!sink.write || !sink.write(sink.context, p, n)) { error_ = SessionError::OutputFailed; return false; }
    ++next_; return true;
}
ReceiveResult Session::receive(const char* p, std::size_t n, const adcs::TelemetrySnapshot& s,
                              std::uint64_t ms, OutputSink sink) {
    ReceiveResult result;
    if (error_ != SessionError::None) return {0, error_};
    if (n && !p) { error_ = SessionError::InvalidInput; return {0, error_}; }
    for (std::size_t i = 0; i < n && error_ == SessionError::None; ++i) {
        if (p[i] != '\n') {
            if (used_ == buffer_.size()) { error_ = SessionError::Oversized; break; }
            if (p[i] == '\0') { error_ = SessionError::InvalidMessage; break; }
            buffer_[used_++] = p[i]; continue;
        }
        RequestSax decoder;
        const bool bom = used_ >= 3 && static_cast<unsigned char>(buffer_[0]) == 0xEF &&
            static_cast<unsigned char>(buffer_[1]) == 0xBB && static_cast<unsigned char>(buffer_[2]) == 0xBF;
        const bool parsed = !bom && Json::sax_parse(buffer_.data(), buffer_.data() + used_, &decoder);
        used_ = 0;
        if (!parsed || !decoder.valid()) { error_ = SessionError::InvalidMessage; break; }
        auto decision = adcs::dispatch_command(decoder.request);
        if (decision.close_session) { error_ = SessionError::WrongDirection; break; }
        const auto kind = decoder.request.kind;
        const bool pid_preset_command = is_pid_preset_command(kind);
        const bool calibration_command = kind == adcs::RequestKind::ApplySensorCalibration;
        const bool stabilization_command = kind == adcs::RequestKind::StabilizationCommand ||
            kind == adcs::RequestKind::GetStabilizationStatus;
        const bool estimator_sources_command = kind == adcs::RequestKind::GetEstimatorSources ||
                                               kind == adcs::RequestKind::SetEstimatorSources;
        const bool wheel_rpm_command = kind == adcs::RequestKind::SetWheelRpm ||
                                       kind == adcs::RequestKind::StopWheels;
        const bool feedback_timeout_command = kind == adcs::RequestKind::GetMotorFeedbackTimeout ||
                                              kind == adcs::RequestKind::SetMotorFeedbackTimeout;
        const bool moteus_config_command = kind == adcs::RequestKind::GetMoteusConfig;
        if (pid_preset_command || calibration_command || stabilization_command ||
            estimator_sources_command || wheel_rpm_command || feedback_timeout_command ||
            moteus_config_command) decision = {};
        const auto* wire_mode = adcs::operating_mode_wire_name(s.operating_mode);
        if (ms > kMaxWireInteger || (decision.send_status &&
            (s.uptime_ms > kMaxWireInteger || !wire_mode))) {
            error_ = SessionError::InvalidSnapshot; break;
        }
        const bool motor_command = kind == adcs::RequestKind::MotorCheckStart ||
                                   kind == adcs::RequestKind::MotorCheckAbort;
        const bool motor_pulse_command = kind == adcs::RequestKind::MotorPulseStart ||
                                         kind == adcs::RequestKind::MotorPulseAbort;
        const std::size_t response_count = (motor_command || motor_pulse_command || pid_preset_command || calibration_command ||
                                             wheel_rpm_command || feedback_timeout_command ||
                                             stabilization_command || estimator_sources_command ||
                                             moteus_config_command) ? 2U :
            static_cast<std::size_t>(decision.send_status || decision.send_capabilities ||
                                     decision.send_rejection || decision.send_motor_status) + 1U;
        // Reserve sequence space before invoking any actuator-side callback.
        if (!reserve(response_count)) break;
        MotorCheckStatus motor_status;
        MotorCheckStatus motor_pulse_status;
        adcs::PidPresetList pid_preset_list;
        adcs::PidConfiguration pid_preset_result{};
        adcs::PidPresetStatus pid_preset_status = adcs::PidPresetStatus::NotFound;
        bool pid_preset_list_response = false;
        bool pid_preset_status_response = false;
        bool calibration_queued = false;
        bool stabilization_have_status = false;
        bool stabilization_accepted = false;
        adcs::StabilizationStatus stabilization_status;
        MoteusConfigResult moteus_config_result;
        bool moteus_config_have_result = false;
        std::uint16_t feedback_timeout_value_ms = 0;
        bool feedback_timeout_have_status = false;
        const char* wheel_rpm_rejection_detail = nullptr;
        const char* pid_status_override = nullptr;
        if (pid_preset_command) {
            pid_preset_list_response = kind == adcs::RequestKind::GetPidPresets;
            pid_preset_status_response = !pid_preset_list_response;
        }
        if (motor_command) {
            CommandReject rejection = decoder.request.payload_valid ? CommandReject::Unsupported :
                                                                       CommandReject::BadPayload;
            bool accepted = false;
            if (!decoder.request.payload_valid) {
                // Strict parser already classified the payload; never call the actuator hook.
            } else if (kind == adcs::RequestKind::MotorCheckStart) {
                const auto power = decoder.request.power_percent;
                if (!motor_check_.start) {
                    rejection = CommandReject::Unsupported;
                } else if (power == 0 || power > motor_check_.max_power_percent || power > 50) {
                    rejection = CommandReject::OutOfRange;
                } else {
                    accepted = motor_check_.start(motor_check_.context, static_cast<std::uint8_t>(power),
                                                  motor_status, rejection);
                }
            } else if (!motor_check_.abort) {
                rejection = CommandReject::Unsupported;
            } else {
                accepted = motor_check_.abort(motor_check_.context, motor_status, rejection);
            }
            decision.accepted = accepted;
            decision.send_rejection = !accepted;
            decision.send_motor_status = accepted;
            decision.rejection_reason = reject_name(rejection);
        }
        if (motor_pulse_command) {
            CommandReject rejection = decoder.request.payload_valid ? CommandReject::Unsupported :
                                                                       CommandReject::BadPayload;
            bool accepted = false;
            if (decoder.request.payload_valid) {
                auto callback = kind == adcs::RequestKind::MotorPulseStart ?
                    motor_pulse_.start : motor_pulse_.abort;
                if (!callback) rejection = CommandReject::Unsupported;
                else accepted = callback(motor_pulse_.context, motor_pulse_status, rejection);
            }
            decision.accepted = accepted;
            decision.send_rejection = !accepted;
            decision.send_motor_status = accepted;
            decision.rejection_reason = reject_name(rejection);
        }
        if (wheel_rpm_command) {
            CommandReject rejection = decoder.request.payload_valid ? CommandReject::Unsupported :
                                                                       CommandReject::BadPayload;
            bool accepted = false;
            if (decoder.request.payload_valid && wheel_rpm_enabled()) {
                if (kind == adcs::RequestKind::SetWheelRpm) {
                    if (std::fabs(decoder.request.target_rpm) > wheel_rpm_.maximum_rpm)
                        rejection = CommandReject::OutOfRange;
                    else accepted = wheel_rpm_.set_target(wheel_rpm_.context,
                        static_cast<std::uint8_t>(decoder.request.wheel_index),
                        decoder.request.target_rpm, rejection);
                } else accepted = wheel_rpm_.stop_all(wheel_rpm_.context, rejection);
            }
            if (!accepted && wheel_rpm_.last_rejection_detail)
                wheel_rpm_rejection_detail =
                    wheel_rpm_.last_rejection_detail(wheel_rpm_.context);
            decision.accepted = accepted;
            decision.send_rejection = !accepted;
            decision.rejection_reason = reject_name(rejection);
        }
        if (feedback_timeout_command) {
            CommandReject rejection = decoder.request.payload_valid ? CommandReject::Unsupported :
                                                                       CommandReject::BadPayload;
            bool accepted = false;
            if (decoder.request.payload_valid && motor_feedback_timeout_enabled()) {
                if (kind == adcs::RequestKind::GetMotorFeedbackTimeout) {
                    accepted = wheel_rpm_.get_feedback_timeout(
                        wheel_rpm_.context, feedback_timeout_value_ms, rejection);
                } else {
                    accepted = wheel_rpm_.set_feedback_timeout(
                        wheel_rpm_.context,
                        static_cast<std::uint16_t>(decoder.request.feedback_timeout_ms),
                        feedback_timeout_value_ms, rejection);
                }
                feedback_timeout_have_status = accepted;
            }
            decision.accepted = accepted;
            decision.send_rejection = !accepted;
            decision.rejection_reason = reject_name(rejection);
        }
        if (moteus_config_command) {
            CommandReject rejection = decoder.request.payload_valid ? CommandReject::Unsupported :
                                                                       CommandReject::BadPayload;
            bool accepted = false;
            if (decoder.request.payload_valid && moteus_config_.read) {
                accepted = moteus_config_.read(moteus_config_.context,
                    static_cast<std::uint8_t>(decoder.request.wheel_index),
                    decoder.request.moteus_config_parameter, moteus_config_result, rejection);
                if (accepted && (moteus_config_result.wheel_index != decoder.request.wheel_index ||
                    moteus_config_result.node_id == 0 || !moteus_config_result.value[0])) {
                    accepted = false;
                    rejection = CommandReject::NotAllowedNow;
                }
            }
            decision.accepted = accepted;
            decision.send_rejection = !accepted;
            decision.rejection_reason = reject_name(rejection);
            moteus_config_have_result = accepted;
        }
        if (pid_preset_command) {
            bool accepted = false;
            if (!decoder.request.payload_valid) {
                pid_status_override = "BAD_PAYLOAD";
            } else if (kind == adcs::RequestKind::GetPidPresets) {
                if (pid_presets_.list) {
                    pid_preset_status = pid_presets_.list(pid_presets_.context, pid_preset_list);
                    accepted = pid_preset_status == adcs::PidPresetStatus::Ok;
                    if (accepted) {
                        bool valid_list = pid_preset_list.count <= adcs::kPidPresetCapacity;
                        for (std::size_t i = 0; valid_list && i < pid_preset_list.count; ++i)
                            valid_list = pid_preset_list.presets[i].generation > 0 &&
                                adcs::pid_configuration_ok(pid_preset_list.presets[i]);
                        if (!valid_list) {
                            accepted = false; pid_status_override = "INVALID_CATALOG";
                            pid_preset_list = {};
                        }
                    }
                } else pid_status_override = "UNSUPPORTED";
            } else {
                if (kind == adcs::RequestKind::SavePidPreset) {
                    if (pid_presets_.save) {
                        pid_preset_status = pid_presets_.save(pid_presets_.context,
                            decoder.request.pid_configuration, &pid_preset_result);
                        accepted = pid_preset_status == adcs::PidPresetStatus::Ok;
                        if (accepted && (pid_preset_result.generation == 0 ||
                                         !adcs::pid_configuration_ok(pid_preset_result))) {
                            accepted = false; pid_status_override = "INVALID_CONFIGURATION";
                        }
                    } else pid_status_override = "UNSUPPORTED";
                } else if (kind == adcs::RequestKind::ActivatePidPreset) {
                    if (pid_presets_.activate) {
                        pid_preset_status = pid_presets_.activate(pid_presets_.context,
                            decoder.request.pid_configuration.name, &pid_preset_result);
                        accepted = pid_preset_status == adcs::PidPresetStatus::Ok;
                        if (accepted && (pid_preset_result.generation == 0 ||
                                         !adcs::pid_configuration_ok(pid_preset_result))) {
                            accepted = false; pid_status_override = "INVALID_CONFIGURATION";
                        }
                    } else pid_status_override = "UNSUPPORTED";
                } else if (pid_presets_.erase) {
                    pid_preset_status = pid_presets_.erase(pid_presets_.context,
                        decoder.request.pid_configuration.name);
                    accepted = pid_preset_status == adcs::PidPresetStatus::Ok;
                } else pid_status_override = "UNSUPPORTED";
            }
            decision.accepted = accepted;
        }
        if (calibration_command) {
            CommandReject rejection = CommandReject::None;
            calibration_queued = handle_sensor_calibration_command(
                decoder.request, calibration_, rejection);
            decision.accepted = calibration_queued;
            decision.send_rejection = !calibration_queued;
            decision.rejection_reason = reject_name(rejection);
        }
        if (stabilization_command) {
            CommandReject rejection = decoder.request.payload_valid ? CommandReject::Unsupported :
                                                                       CommandReject::BadPayload;
            if (decoder.request.payload_valid && stabilization_.submit && stabilization_.status) {
                if (kind == adcs::RequestKind::StabilizationCommand) {
                    stabilization_accepted = stabilization_.submit(stabilization_.context,
                        decoder.request.stabilization, stabilization_status, rejection);
                    const bool status_valid =
                        adcs::stabilization_status_ok(stabilization_status);
                    if (stabilization_accepted && !status_valid) {
                        stabilization_accepted = false;
                        rejection = CommandReject::NotAllowedNow;
                    }
                    // Return the controller's REJECTED status and detail along
                    // with ACK/COMMAND_REJECTED. Otherwise GS sees only a
                    // generic NOT_ALLOWED_NOW and cannot tell whether START
                    // failed on calibration, attitude freshness, preset, or
                    // controller fault.
                    stabilization_have_status = status_valid;
                } else {
                    stabilization_have_status = stabilization_.status(stabilization_.context,
                        stabilization_status);
                    stabilization_accepted = stabilization_have_status &&
                        adcs::stabilization_status_ok(stabilization_status);
                    if (!stabilization_accepted) rejection = CommandReject::NotAllowedNow;
                }
            }
            decision.accepted = stabilization_accepted;
            decision.send_rejection = !stabilization_accepted;
            decision.rejection_reason = reject_name(rejection);
        }
        EstimatorSourcesStatus estimator_sources_status;
        bool estimator_sources_have_status = false;
        if (estimator_sources_command) {
            CommandReject rejection = decoder.request.payload_valid ? CommandReject::Unsupported :
                                                                       CommandReject::BadPayload;
            bool accepted = false;
            if (decoder.request.payload_valid && estimator_sources_enabled()) {
                if (kind == adcs::RequestKind::GetEstimatorSources) {
                    accepted = estimator_sources_.get(estimator_sources_.context,
                                                       estimator_sources_status);
                } else {
                    const EstimatorSourcesSelection selection{
                        decoder.request.gyro_enabled,
                        decoder.request.magnetometer_enabled,
                        decoder.request.camera_enabled};
                    accepted = estimator_sources_.set(estimator_sources_.context, selection,
                                                       estimator_sources_status, rejection);
                }
                estimator_sources_have_status = accepted;
            }
            decision.accepted = accepted;
            decision.send_rejection = !accepted;
            decision.rejection_reason = reject_name(rejection);
        }
        const auto ack = envelope(next_, ms, "ACK", Json{{"ref_seq",decoder.request.sequence},
                                 {"accepted",decision.accepted}}).dump() + '\n';
        if (!emit(ack.data(), ack.size(), sink)) break;
        if (moteus_config_have_result) {
            const auto line = envelope(next_, ms, "MOTEUS_CONFIG_DATA", Json{
                {"wheel_index", moteus_config_result.wheel_index},
                {"node_id", moteus_config_result.node_id},
                {"bus_index", moteus_config_result.bus_index},
                {"parameter", adcs::moteus_config_parameter_name(
                    decoder.request.moteus_config_parameter)},
                {"value", moteus_config_result.value}, {"read_only", true}}).dump() + '\n';
            if (line.size() > kMaxMessageBytes) { error_ = SessionError::InvalidSnapshot; break; }
            if (!emit(line.data(), line.size(), sink)) break;
        }
        if (feedback_timeout_have_status) {
            const auto line = envelope(next_, ms, "MOTOR_FEEDBACK_TIMEOUT_STATUS", Json{
                {"timeout_ms", feedback_timeout_value_ms},
                {"minimum_ms", wheel_rpm_.minimum_feedback_timeout_ms},
                {"maximum_ms", wheel_rpm_.maximum_feedback_timeout_ms},
                {"applied", kind == adcs::RequestKind::SetMotorFeedbackTimeout}}).dump() + '\n';
            if (line.size() > kMaxMessageBytes) { error_ = SessionError::InvalidSnapshot; break; }
            if (!emit(line.data(), line.size(), sink)) break;
        }
        if (calibration_queued) {
            const auto status = envelope(next_, ms, "SENSOR_CALIBRATION_STATUS", Json{
                {"status", "QUEUED_FOR_OWNER_TASK"}, {"control_authorized", false},
                {"schema_version", decoder.request.sensor_calibration.schema_version}}).dump() + '\n';
            if (!emit(status.data(), status.size(), sink)) break;
        }
        if (stabilization_have_status && !publish_stabilization_status(stabilization_status, ms, sink)) break;
        if (estimator_sources_have_status) {
            const char* detail = estimator_sources_status.detail ? estimator_sources_status.detail : "";
            std::size_t detail_length = 0;
            while (detail[detail_length] && detail_length < 160) ++detail_length;
            const auto line = envelope(next_, ms, "ESTIMATOR_SOURCES_STATUS", Json{
                {"gyro_enabled", estimator_sources_status.gyro_enabled},
                {"gyro_configurable", estimator_sources_status.gyro_configurable},
                {"magnetometer_enabled", estimator_sources_status.magnetometer_enabled},
                {"magnetometer_configurable", estimator_sources_status.magnetometer_configurable},
                {"camera_enabled", estimator_sources_status.camera_enabled},
                {"camera_configurable", estimator_sources_status.camera_configurable},
                {"applied", estimator_sources_status.applied},
                {"detail", std::string(detail, detail_length)}}).dump() + '\n';
            if (line.size() > kMaxMessageBytes) { error_ = SessionError::InvalidSnapshot; break; }
            if (!emit(line.data(), line.size(), sink)) break;
        }
        if (pid_preset_list_response) {
            Json presets = Json::array();
            const auto count = std::min(pid_preset_list.count, adcs::kPidPresetCapacity);
            for (std::size_t i = 0; i < count; ++i)
                presets.push_back(pid_preset_list_item(pid_preset_list.presets[i]));
            const char* status = pid_status_override ? pid_status_override :
                pid_preset_status_name(pid_preset_status);
            const auto line = envelope(next_, ms, "PID_PRESETS", Json{
                {"status", status}, {"presets", std::move(presets)},
                {"active_name", pid_preset_list.active_name},
                {"corrupt_records", pid_preset_list.corrupt_records}}).dump() + '\n';
            if (line.size() > kMaxMessageBytes) { error_ = SessionError::InvalidSnapshot; break; }
            if (!emit(line.data(), line.size(), sink)) break;
        }
        if (pid_preset_status_response) {
            const char* status = pid_status_override ? pid_status_override :
                pid_preset_status_name(pid_preset_status);
            Json data{{"operation", pid_preset_operation(kind)}, {"status", status},
                {"name", decoder.request.pid_configuration.name}};
            if (pid_preset_status == adcs::PidPresetStatus::Ok &&
                (kind == adcs::RequestKind::SavePidPreset || kind == adcs::RequestKind::ActivatePidPreset))
                data["configuration"] = pid_configuration_data(pid_preset_result);
            const auto line = envelope(next_, ms, "PID_PRESET_STATUS", std::move(data)).dump() + '\n';
            if (line.size() > kMaxMessageBytes) { error_ = SessionError::InvalidSnapshot; break; }
            if (!emit(line.data(), line.size(), sink)) break;
        }
        if (decision.send_status) {
            const auto status = envelope(next_, ms, "SYSTEM_STATUS",
                Json{{"mode",wire_mode},{"uptime_ms",s.uptime_ms}}).dump() + '\n';
            if (!emit(status.data(), status.size(), sink)) break;
        }
        if (decision.send_capabilities) {
            Json commands = Json::array({"GET_STATUS", "GET_CAPABILITIES"});
            Json limits = Json::object();
            Json sensors = Json::array();
            if(s.raw_imu.meta.validity==adcs::SampleValidity::Valid &&
               s.raw_imu.meta.source==adcs::DataSource::Hardware &&
               s.raw_imu.meta.clock_domain==adcs::ClockDomain::Monotonic)
                sensors.push_back("IMU");
            if(s.raw_mag.meta.validity==adcs::SampleValidity::Valid &&
               s.raw_mag.meta.source==adcs::DataSource::Hardware &&
               s.raw_mag.meta.clock_domain==adcs::ClockDomain::Monotonic)
                sensors.push_back("MAGNETOMETER");
            if (motor_check_.start && motor_check_.abort && motor_check_.status &&
                motor_check_.max_power_percent > 0 && motor_check_.max_power_percent <= 50) {
                commands.push_back("MOTOR_CHECK_START");
                commands.push_back("MOTOR_CHECK_ABORT");
                limits["motor_check_power_percent"] = Json::array({1, motor_check_.max_power_percent});
            }
            if (motor_pulse_enabled()) {
                commands.push_back("MOTOR_PULSE_START");
                commands.push_back("MOTOR_PULSE_ABORT");
            }
            if (wheel_rpm_enabled()) {
                commands.push_back("SET_WHEEL_RPM");
                commands.push_back("STOP_WHEELS");
                limits["wheel_rpm"] = Json::array({-wheel_rpm_.maximum_rpm,
                                                    wheel_rpm_.maximum_rpm});
            }
            if (motor_feedback_timeout_enabled()) {
                commands.push_back("GET_MOTOR_FEEDBACK_TIMEOUT");
                commands.push_back("SET_MOTOR_FEEDBACK_TIMEOUT");
                limits["motor_feedback_timeout_ms"] = Json::array({
                    wheel_rpm_.minimum_feedback_timeout_ms,
                    wheel_rpm_.maximum_feedback_timeout_ms});
            }
            if (moteus_config_.read) commands.push_back("GET_MOTEUS_CONFIG");
            if (pid_presets_.list) commands.push_back("GET_PID_PRESETS");
            if (pid_presets_.save) commands.push_back("SAVE_PID_PRESET");
            if (pid_presets_.activate) commands.push_back("ACTIVATE_PID_PRESET");
            if (pid_presets_.erase) commands.push_back("DELETE_PID_PRESET");
            if (calibration_.apply) commands.push_back("APPLY_SENSOR_CALIBRATION");
            if (stabilization_.submit && stabilization_.status) {
                commands.push_back("STABILIZATION_COMMAND");
                commands.push_back("GET_STABILIZATION_STATUS");
            }
            if (estimator_sources_enabled()) {
                commands.push_back("GET_ESTIMATOR_SOURCES");
                commands.push_back("SET_ESTIMATOR_SOURCES");
            }
            // Report the installed disconnect behavior instead of the former
            // unconditional NONE. Connection::disconnect invokes each active
            // handler's callback, and the motor handlers stop/inhibit output.
            const bool stop_on_link_loss =
                (motor_check_enabled() && motor_check_.link_lost) ||
                (motor_pulse_enabled() && motor_pulse_.link_lost) ||
                (wheel_rpm_enabled() && wheel_rpm_.link_lost) ||
                (stabilization_enabled() && stabilization_.link_lost);
            Json wheel_indices = Json::array();
            if (wheel_rpm_enabled()) {
                for (std::uint8_t wheel = 0; wheel < 3; ++wheel) {
                    if ((wheel_rpm_.commandable_wheel_mask & (1U << wheel)) != 0)
                        wheel_indices.push_back(wheel + 1U);
                }
            }
            const auto caps = envelope(next_, ms, "CAPABILITIES", Json{
                {"device", "CUBE"}, {"icd", motor_feedback_timeout_enabled() ? "0.7" :
                                              wheel_rpm_enabled() ? "0.6" : "0.5"},
                {"commands", std::move(commands)},
                {"limits", std::move(limits)}, {"sensors", std::move(sensors)},
                {"wheel_indices", std::move(wheel_indices)},
                {"zero_reference", "NONE"},
                {"camera", s.camera_available ? "JPEG_CHUNKS" : "NONE"},
                {"link_loss_action", stop_on_link_loss ? "STOP" : "NONE"}}).dump() + '\n';
            if (!emit(caps.data(), caps.size(), sink)) break;
        }
        if (decision.send_rejection) {
            const char* reason = decision.rejection_reason ? decision.rejection_reason : "UNSUPPORTED";
            const auto rejected = envelope(next_, ms, "COMMAND_REJECTED", Json{
                {"ref_seq", decoder.request.sequence}, {"reason", reason},
                {"detail", wheel_rpm_rejection_detail ? wheel_rpm_rejection_detail :
                    reject_detail(reason)}}).dump() + '\n';
            if (!emit(rejected.data(), rejected.size(), sink)) break;
        }
        if (decision.send_motor_status) {
            const auto& value = motor_pulse_command ? motor_pulse_status : motor_status;
            const char* message = motor_pulse_command ? "MOTOR_PULSE_STATUS" : "MOTOR_CHECK_STATUS";
            const auto status = envelope(next_, ms, message, motor_status_data(value)).dump() + '\n';
            if (!emit(status.data(), status.size(), sink)) break;
        }
        ++result.completed;
    }
    result.error = error_; return result;
}
bool Session::publish_motor_check_status(const MotorCheckStatus& status, std::uint64_t ms, OutputSink sink) {
    if (error_ != SessionError::None) return false;
    if (ms > kMaxWireInteger || status.motor_number > 3 || status.power_percent > 50 ||
        (status.state == MotorCheckWireState::Running) != (status.motor_number >= 1 && status.motor_number <= 3)) {
        error_ = SessionError::InvalidSnapshot;
        return false;
    }
    if (!reserve(1)) return false;
    const auto line = envelope(next_, ms, "MOTOR_CHECK_STATUS", motor_status_data(status)).dump() + '\n';
    return emit(line.data(), line.size(), sink);
}
bool Session::publish_current_motor_check_status(std::uint64_t ms, OutputSink sink) {
    if (!motor_check_.status || error_ != SessionError::None) return false;
    MotorCheckStatus status;
    if (!motor_check_.status(motor_check_.context, status)) return false;
    return publish_motor_check_status(status, ms, sink);
}

bool Session::publish_motor_pulse_status(const MotorCheckStatus& status, std::uint64_t ms,
                                         OutputSink sink) {
    if (error_ != SessionError::None || ms > kMaxWireInteger || status.motor_number > 3 ||
        status.power_percent > 50 || (status.state == MotorCheckWireState::Running) !=
        (status.motor_number >= 1 && status.motor_number <= 3)) {
        error_ = SessionError::InvalidSnapshot;
        return false;
    }
    if (!reserve(1)) return false;
    const auto line = envelope(next_, ms, "MOTOR_PULSE_STATUS", motor_status_data(status)).dump() + '\n';
    return emit(line.data(), line.size(), sink);
}

bool Session::publish_current_motor_pulse_status(std::uint64_t ms, OutputSink sink) {
    if (!motor_pulse_.status || error_ != SessionError::None) return false;
    MotorCheckStatus status;
    if (!motor_pulse_.status(motor_pulse_.context, status)) return false;
    return publish_motor_pulse_status(status, ms, sink);
}

bool Session::publish_stabilization_status(const adcs::StabilizationStatus& status,
                                          std::uint64_t ms, OutputSink sink) {
    if (error_ != SessionError::None) return false;
    if (ms > kMaxWireInteger || !adcs::stabilization_status_ok(status)) {
        error_ = SessionError::InvalidSnapshot;
        return false;
    }
    if (!reserve(1)) return false;
    const auto line = envelope(next_, ms, "STABILIZATION_STATUS",
                               stabilization_status_data(status)).dump() + '\n';
    if (line.size() > kMaxMessageBytes) { error_ = SessionError::InvalidSnapshot; return false; }
    return emit(line.data(), line.size(), sink);
}

bool Session::publish_current_stabilization_status(std::uint64_t ms, OutputSink sink) {
    if (!stabilization_.status || error_ != SessionError::None) return false;
    adcs::StabilizationStatus status;
    if (!stabilization_.status(stabilization_.context, status)) return false;
    return publish_stabilization_status(status, ms, sink);
}

bool Session::publish_camera_frame_chunk(const CameraFrameView& frame, std::uint64_t ms,
                                         OutputSink sink) {
    if (error_ != SessionError::None) return false;
    if (ms > kMaxWireInteger || !frame.jpeg || frame.jpeg_bytes < 4 ||
        frame.jpeg_bytes > kCameraMaxFrameBytes || frame.width < 2 || frame.width > 640 ||
        frame.height < 2 || frame.height > 640 ||
        frame.jpeg[0] != 0xffU || frame.jpeg[1] != 0xd8U ||
        frame.jpeg[frame.jpeg_bytes - 2] != 0xffU || frame.jpeg[frame.jpeg_bytes - 1] != 0xd9U) {
        error_ = SessionError::InvalidSnapshot;
        return false;
    }
    const std::size_t count = (frame.jpeg_bytes + kCameraChunkBytes - 1) / kCameraChunkBytes;
    if (count == 0 || count > 512) { error_ = SessionError::InvalidSnapshot; return false; }
    const auto count16 = static_cast<std::uint16_t>(count);
    if (!have_camera_frame_ || camera_frame_id_ != frame.frame_id) {
        have_camera_frame_ = true;
        camera_frame_id_ = frame.frame_id;
        camera_chunk_index_ = 0;
        camera_chunk_count_ = count16;
        camera_timestamp_us_ = frame.timestamp_us;
        camera_width_ = frame.width;
        camera_height_ = frame.height;
        camera_frame_bytes_ = frame.jpeg_bytes;
        camera_crc32_ = frame.crc32;
    } else if (camera_chunk_count_ != count16 || camera_timestamp_us_ != frame.timestamp_us ||
               camera_width_ != frame.width || camera_height_ != frame.height ||
               camera_frame_bytes_ != frame.jpeg_bytes || camera_crc32_ != frame.crc32) {
        error_ = SessionError::InvalidSnapshot;
        return false;
    }
    if (camera_chunk_index_ >= camera_chunk_count_) return true;
    if (!reserve(1)) return false;
    const std::size_t offset = static_cast<std::size_t>(camera_chunk_index_) * kCameraChunkBytes;
    const std::size_t length = std::min(kCameraChunkBytes, frame.jpeg_bytes - offset);
    const auto encoded = base64_chunk(frame.jpeg + offset, length);
    const auto line = envelope(next_, ms, "CAMERA_FRAME_CHUNK", Json{
        {"frame_id", frame.frame_id}, {"timestamp_us", frame.timestamp_us},
        {"width", frame.width}, {"height", frame.height},
        {"chunk_index", camera_chunk_index_}, {"chunk_count", camera_chunk_count_},
        {"frame_bytes", frame.jpeg_bytes}, {"crc32", frame.crc32},
        {"jpeg_b64", encoded}}).dump() + '\n';
    if (line.size() > kMaxMessageBytes) { error_ = SessionError::InvalidSnapshot; return false; }
    if (!emit(line.data(), line.size(), sink)) return false;
    ++camera_chunk_index_;
    return true;
}
bool Session::publish_attitude(const adcs::TelemetrySnapshot& s, const adcs::TimeContext& ctx,
                               std::uint64_t ms, OutputSink sink) {
    if (error_ != SessionError::None) return false;
    if (ms > kMaxWireInteger) { error_ = SessionError::InvalidSnapshot; return false; }
    const auto& imu=s.raw_imu;const auto& mag=s.raw_mag;
    const bool imu_ready=imu.meta.validity==adcs::SampleValidity::Valid &&
        imu.meta.clock_domain==adcs::ClockDomain::Monotonic && imu.meta.source==adcs::DataSource::Hardware &&
        imu.meta.timestamp_us<=kMaxWireInteger && finite_vector(imu.gyro_rad_s_sensor) &&
        finite_vector(imu.specific_force_m_s2_sensor) &&
        (!sent_imu_||imu.meta.timestamp_us>last_imu_timestamp_us_);
    const bool mag_ready=mag.meta.validity==adcs::SampleValidity::Valid &&
        mag.meta.clock_domain==adcs::ClockDomain::Monotonic && mag.meta.source==adcs::DataSource::Hardware &&
        mag.meta.timestamp_us<=kMaxWireInteger && finite_vector(mag.field_T_sensor) &&
        (!sent_mag_||mag.meta.timestamp_us>last_mag_timestamp_us_);
    const auto& battery=s.battery;
    const bool battery_ready=battery.meta.validity!=adcs::SampleValidity::Unavailable &&
        battery.meta.clock_domain==adcs::ClockDomain::Monotonic && battery.meta.source==adcs::DataSource::Hardware &&
        battery.meta.timestamp_us<=kMaxWireInteger &&
        (!sent_battery_||battery.meta.timestamp_us>last_battery_timestamp_us_);
    const auto& motor_diag=s.motor_diagnostics;
    const bool motor_diag_ready=adcs::check_motor_diagnostics(motor_diag,ctx)==adcs::DataCheck::Usable &&
        motor_diag.meta.source==adcs::DataSource::Hardware &&
        motor_diag.meta.clock_domain==adcs::ClockDomain::Monotonic &&
        motor_diag.meta.timestamp_us<=kMaxWireInteger &&
        (!sent_motor_diagnostics_||motor_diag.meta.timestamp_us>last_motor_diagnostics_timestamp_us_);
    const bool attitude = adcs::check_attitude_3d(s.attitude, ctx) == adcs::DataCheck::Usable;
    const auto legacy = attitude ? adcs::project_legacy_yaw(s.attitude) : adcs::AttitudeEstimate{};
    const bool yaw = attitude && adcs::check_attitude(legacy, ctx) == adcs::DataCheck::Usable;
    const bool full = attitude && adcs::check_wheel_speeds(s.wheels, ctx) == adcs::DataCheck::Usable &&
                      s.wheels.meta.source == s.attitude.meta.source;
    const bool motor_speeds_due = !sent_motor_speeds_ || ms < last_motor_speeds_ms_ ||
                                  ms - last_motor_speeds_ms_ >= 100;
    const bool sensor_status_due = !sent_sensor_diagnostics_ || ms < last_sensor_diagnostics_ms_ ||
                                   ms - last_sensor_diagnostics_ms_ >= 1000;
    const bool wifi_link_status_due = s.wifi_link.status_valid &&
                                      (!sent_wifi_link_status_ || ms < last_wifi_link_status_ms_ ||
                                      ms - last_wifi_link_status_ms_ >= 1000);
    const auto any_count=[](const auto& values){
        return std::any_of(values.begin(),values.end(),[](auto value){return value!=0;});
    };
    const bool motor_poll_stats_available =
        motor_diag.poller_calls > 0 ||
        any_count(motor_diag.poll_query_attempts) ||
        any_count(motor_diag.poll_query_send_busy) ||
        any_count(motor_diag.poll_query_send_errors) ||
        any_count(motor_diag.poll_query_encode_errors) ||
        any_count(motor_diag.poll_queries_sent) ||
        any_count(motor_diag.poll_replies_accepted) ||
        any_count(motor_diag.poll_reply_timeouts) ||
        any_count(motor_diag.poll_reply_errors) ||
        any_count(motor_diag.poll_bus_receive_errors) ||
        any_count(motor_diag.poll_bus_rx_overflows) ||
        any_count(motor_diag.poll_bus_drained_frames) ||
        any_count(motor_diag.poll_bus_unmatched_frames);
    const bool motor_poll_timing_due = motor_poll_stats_available &&
        ctx.now_us<=kMaxWireInteger &&
        (!sent_motor_poll_timing_ || ms < last_motor_poll_timing_ms_ ||
         ms - last_motor_poll_timing_ms_ >= 1000);
    if (!reserve(static_cast<std::size_t>(imu_ready) + static_cast<std::size_t>(mag_ready) +
                 static_cast<std::size_t>(battery_ready) +
                 static_cast<std::size_t>(motor_diag_ready) + static_cast<std::size_t>(motor_speeds_due) +
                 static_cast<std::size_t>(motor_poll_timing_due) +
                 static_cast<std::size_t>(yaw) +
                 static_cast<std::size_t>(full) + static_cast<std::size_t>(sensor_status_due) +
                 static_cast<std::size_t>(wifi_link_status_due))) return false;
    if (imu_ready) {
        const auto& g=imu.gyro_rad_s_sensor;const auto& a=imu.specific_force_m_s2_sensor;
        const auto line=envelope(next_,ms,"IMU_DATA",Json{{"timestamp_us",imu.meta.timestamp_us},
            {"gyro_rad_s",Json::array({g.x,g.y,g.z})},
            {"specific_force_m_s2",Json::array({a.x,a.y,a.z})}}).dump()+'\n';
        if(!emit(line.data(),line.size(),sink))return false;
        sent_imu_=true;last_imu_timestamp_us_=imu.meta.timestamp_us;
    }
    if (mag_ready) {
        const auto& f=mag.field_T_sensor;
        const auto line=envelope(next_,ms,"MAG_DATA",Json{{"timestamp_us",mag.meta.timestamp_us},
            {"field_T",Json::array({f.x,f.y,f.z})}}).dump()+'\n';
        if(!emit(line.data(),line.size(),sink))return false;
        sent_mag_=true;last_mag_timestamp_us_=mag.meta.timestamp_us;
    }
    if(battery_ready){
        const auto number=[](bool valid,double value)->Json{return valid?Json(value):Json(nullptr);};
        const auto line=envelope(next_,ms,"BATTERY_DATA",Json{
            {"timestamp_us",battery.meta.timestamp_us},{"event",battery.event},
            {"available",battery.available},
            {"voltage_V",number(battery.available,battery.voltage_V)},
            {"raw_voltage_V",number(battery.available,battery.raw_voltage_V)},
            {"adc_pin_mV",number(battery.adc_pin_valid,battery.adc_pin_mV)},
            {"low_warning",battery.low_warning},
            {"warning_threshold_V",adcs::kLowBatteryWarningPack_V},
            {"critical_shutdown",battery.critical_shutdown},
            {"critical_shutdown_request_pending",battery.critical_shutdown_request_pending},
            {"motion_safe",battery.motion_safe},
            {"critical_shutdown_threshold_V",adcs::kLowBatteryCriticalPack_V},
            {"cell_count",adcs::kBatteryCellCount},
            {"average_cell_voltage_V",number(battery.available,
                battery.voltage_V/static_cast<double>(adcs::kBatteryCellCount))},
            {"cell_voltage_is_average_estimate",true},
            {"warning_debug",Json{
                {"assert_pending",battery.warning_assert_pending},
                {"assert_elapsed_ms",battery.warning_assert_elapsed_ms},
                {"entry_count",battery.warning_entry_count},
                {"buzzer",Json{
                    {"initialized",battery.buzzer.initialized},
                    {"init_error",battery.buzzer.init_error},
                    {"request_count",battery.buzzer.request_count},
                    {"completed_pulses",battery.buzzer.completed_pulses},
                    {"pulse_active",battery.buzzer.pulse_active},
                    {"gpio_readback",battery.buzzer.gpio_readback},
                    {"output_error_count",battery.buzzer.output_error_count},
                    {"last_output_error",battery.buzzer.last_output_error}}}}}}).dump()+'\n';
        if(!emit(line.data(),line.size(),sink))return false;
        sent_battery_=true;last_battery_timestamp_us_=battery.meta.timestamp_us;
    }
    if(sensor_status_due){
        const auto channel=[](const adcs::SensorChannelDiagnostics& value){
            return Json{{"init",static_cast<std::uint8_t>(value.init)},
                        {"last_read",static_cast<std::uint8_t>(value.last_read)},
                        {"samples",value.samples},{"not_ready",value.not_ready},
                        {"bus_errors",value.bus_errors},{"invalid",value.invalid}};
        };
        const auto read_timing=[](const adcs::SensorReadTimingDiagnostics& value){
            return Json{{"calls",value.calls},{"total_us",value.total_us},
                        {"max_us",value.max_us}};
        };
        const auto& timing=s.sensor_diagnostics.observation_timing;
        const auto line=envelope(next_,ms,"SENSOR_STATUS",Json{
            {"imu",channel(s.sensor_diagnostics.imu)},
            {"magnetometer",channel(s.sensor_diagnostics.magnetometer)},
            {"battery",channel(s.sensor_diagnostics.battery)},
            {"observation_timing",Json{
                {"period_us",timing.period_us},{"starts",timing.starts},
                {"skipped",timing.skipped},{"max_lateness_us",timing.max_lateness_us},
                {"max_duration_us",timing.max_duration_us},{"overruns",timing.overruns},
                {"clock_fault",timing.clock_fault},
                {"imu_read",read_timing(timing.imu_read)},
                {"magnetometer_read",read_timing(timing.magnetometer_read)}}},
            {"imu_init_stage",static_cast<unsigned>(s.sensor_diagnostics.imu_init_stage)},
            {"mpu_probe_68",Json{{"i2c_status",static_cast<unsigned>(s.sensor_diagnostics.mpu_probe_68_status)},
                                  {"who_am_i",static_cast<unsigned>(s.sensor_diagnostics.mpu_probe_68_who_am_i)}}},
            {"mpu_probe_69",Json{{"i2c_status",static_cast<unsigned>(s.sensor_diagnostics.mpu_probe_69_status)},
                                  {"who_am_i",static_cast<unsigned>(s.sensor_diagnostics.mpu_probe_69_who_am_i)}}},
            {"mcp_spi",Json{{"status",static_cast<unsigned>(s.sensor_diagnostics.mcp_spi_status)},
                             {"mode",static_cast<unsigned>(s.sensor_diagnostics.mcp_spi_mode)},
                             {"devid",static_cast<unsigned>(s.sensor_diagnostics.mcp_devid)},
                             {"oscillator",s.sensor_diagnostics.mcp_oscillator},
                             {"controller",s.sensor_diagnostics.mcp_controller},
                             {"ram_test_status",static_cast<unsigned>(s.sensor_diagnostics.mcp_ram_test_status)},
                             {"ram_test_readback",s.sensor_diagnostics.mcp_ram_test_readback},
                             {"ram_restore_readback",s.sensor_diagnostics.mcp_ram_restore_readback}}},
            {"can",Json{{"init_attempted",s.sensor_diagnostics.can_init_attempted},
                          {"bus_count",s.sensor_diagnostics.can_bus_count},
                          {"bus_count_valid",s.sensor_diagnostics.can_bus_count_valid},
                          {"spi_host_ready",s.sensor_diagnostics.can_spi_host_ready},
                          {"bus_ready_mask",s.sensor_diagnostics.can_bus_ready_mask},
                          {"bus_init_stage",Json::array({
                              static_cast<unsigned>(s.sensor_diagnostics.can_bus_init_stage[0]),
                              static_cast<unsigned>(s.sensor_diagnostics.can_bus_init_stage[1]),
                              static_cast<unsigned>(s.sensor_diagnostics.can_bus_init_stage[2])})},
                          {"motor_poller_ready",s.sensor_diagnostics.motor_poller_ready}}}}).dump()+'\n';
        if(!emit(line.data(),line.size(),sink))return false;
        sent_sensor_diagnostics_=true;last_sensor_diagnostics_ms_=ms;
    }
    if(wifi_link_status_due){
        const auto& link=s.wifi_link;
        const auto line=envelope(next_,ms,"LINK_STATUS",Json{
            {"state",link.state},
            {"rssi_dbm",link.rssi_valid?Json(static_cast<int>(link.rssi_dbm)):Json(nullptr)},
            {"ipv4",link.ipv4_valid?Json(std::string(link.ipv4)):Json(nullptr)},
            {"disconnect_reason",link.disconnect_reason_valid?
                Json(static_cast<unsigned>(link.disconnect_reason)):Json(nullptr)},
            {"startup_error",link.startup_error_valid?
                Json(static_cast<unsigned>(link.startup_error)):Json(nullptr)},
            {"startup_attempted",link.startup_attempted}}).dump()+'\n';
        if(!emit(line.data(),line.size(),sink))return false;
        sent_wifi_link_status_=true;last_wifi_link_status_ms_=ms;
    }
    if (motor_diag_ready) {
        auto values=[&](const auto& source,std::uint8_t mask) {
            Json out=Json::array();
            for(std::size_t i=0;i<adcs::kWheelCount;++i) {
                const bool fresh=motor_diag.sample_valid[i]&&motor_diag.sample_timestamp_us[i]<=kMaxWireInteger&&
                    ctx.now_us>=motor_diag.sample_timestamp_us[i]&&
                    ctx.now_us-motor_diag.sample_timestamp_us[i]<=500000;
                if(fresh&&(motor_diag.valid_fields[i]&mask))out.push_back(source[i]);
                else out.push_back(nullptr);
            }
            return out;
        };
        Json masks=Json::array(),modes=Json::array(),faults=Json::array();
        Json samples=Json::array(),valid=Json::array(),firmware_versions=Json::array();
        const auto count_array=[](const auto& source) {
            Json out=Json::array();
            for(const auto value:source)out.push_back(value);
            return out;
        };
        for(std::size_t i=0;i<adcs::kWheelCount;++i) {
            const bool fresh=motor_diag.sample_valid[i]&&motor_diag.sample_timestamp_us[i]<=kMaxWireInteger&&
                ctx.now_us>=motor_diag.sample_timestamp_us[i]&&
                ctx.now_us-motor_diag.sample_timestamp_us[i]<=500000;
            valid.push_back(fresh);
            samples.push_back(fresh?Json(motor_diag.sample_timestamp_us[i]):Json(nullptr));
            masks.push_back(fresh?Json(motor_diag.valid_fields[i]):Json(0));
            modes.push_back(fresh?Json(motor_diag.mode[i]):Json(nullptr));
            faults.push_back(fresh?Json(motor_diag.fault[i]):Json(nullptr));
            firmware_versions.push_back(fresh&&motor_diag.firmware_version_valid[i]?
                Json(motor_diag.firmware_version[i]):Json(nullptr));
        }
        const auto line=envelope(next_,ms,"MOTOR_DIAGNOSTICS",Json{
            {"timestamp_us",motor_diag.meta.timestamp_us},
            {"wheel_indices",Json::array({1,2,3})},
            {"sample_timestamp_us",std::move(samples)},
            {"controller_valid",std::move(valid)},
            {"mode",std::move(modes)},{"fault",std::move(faults)},
            {"valid_fields",std::move(masks)},
            {"firmware_version",std::move(firmware_versions)},
            {"output_torque_nm",values(motor_diag.output_torque_nm,adcs::kMotorDiagTorqueValid)},
            {"measured_q_current_a",values(motor_diag.measured_q_current_a,adcs::kMotorDiagQCurrentValid)},
            {"input_voltage_v",values(motor_diag.input_voltage_v,adcs::kMotorDiagVoltageValid)},
            {"board_temperature_c",values(motor_diag.board_temperature_c,adcs::kMotorDiagBoardTemperatureValid)},
            {"motor_temperature_c",values(motor_diag.motor_temperature_c,adcs::kMotorDiagMotorTemperatureValid)},
            {"poll_stats",Json{
                {"wheel_queries_sent",count_array(motor_diag.poll_queries_sent)},
                {"wheel_replies_accepted",count_array(motor_diag.poll_replies_accepted)},
                {"wheel_reply_timeouts",count_array(motor_diag.poll_reply_timeouts)},
                {"wheel_reply_errors",count_array(motor_diag.poll_reply_errors)},
                {"bus_receive_errors",count_array(motor_diag.poll_bus_receive_errors)},
                {"bus_rx_overflows",count_array(motor_diag.poll_bus_rx_overflows)},
                {"bus_drained_frames",count_array(motor_diag.poll_bus_drained_frames)},
                {"bus_unmatched_frames",count_array(motor_diag.poll_bus_unmatched_frames)},
                {"bus_tx_error_count",count_array(motor_diag.poll_bus_tx_error_count)},
                {"bus_rx_error_count",count_array(motor_diag.poll_bus_rx_error_count)},
                {"bus_error_status",count_array(motor_diag.poll_bus_error_status)},
                {"bus_tx_fifo_status",count_array(motor_diag.poll_bus_tx_fifo_status)},
                {"bus_diagnostic_valid",count_array(motor_diag.poll_bus_diagnostic_valid)},
                {"bus_diagnostic_timestamp_us",count_array(motor_diag.poll_bus_diagnostic_timestamp_us)}}}}).dump()+'\n';
        if(line.size()>kMaxMessageBytes){error_=SessionError::InvalidSnapshot;return false;}
        if(!emit(line.data(),line.size(),sink))return false;
        sent_motor_diagnostics_=true;
        last_motor_diagnostics_timestamp_us_=motor_diag.meta.timestamp_us;
    }
    if (motor_poll_timing_due) {
        const auto count_array=[](const auto& source) {
            Json out=Json::array();
            for(const auto value:source)out.push_back(value);
            return out;
        };
        const auto line=envelope(next_,ms,"MOTOR_POLL_TIMING",Json{
            {"timestamp_us",ctx.now_us},
            {"wheel_indices",Json::array({1,2,3})},
            {"latency_basis","poller_observed_query_to_read"},
            {"poller_calls",motor_diag.poller_calls},
            {"poller_state",motor_diag.poller_state},
            {"poller_fault",motor_diag.poller_fault},
            {"poll_stats",Json{
                {"wheel_queries_sent",count_array(motor_diag.poll_queries_sent)},
                {"wheel_query_attempts",count_array(motor_diag.poll_query_attempts)},
                {"wheel_query_send_busy",count_array(motor_diag.poll_query_send_busy)},
                {"wheel_query_send_errors",count_array(motor_diag.poll_query_send_errors)},
                {"wheel_query_encode_errors",count_array(motor_diag.poll_query_encode_errors)},
                {"wheel_replies_accepted",count_array(motor_diag.poll_replies_accepted)},
                {"wheel_reply_timeouts",count_array(motor_diag.poll_reply_timeouts)},
                {"wheel_reply_errors",count_array(motor_diag.poll_reply_errors)},
                {"wheel_reply_latency_count",count_array(motor_diag.poll_reply_latency_count)},
                {"wheel_reply_latency_sum_us",count_array(motor_diag.poll_reply_latency_sum_us)},
                {"wheel_reply_latency_min_us",count_array(motor_diag.poll_reply_latency_min_us)},
                {"wheel_reply_latency_max_us",count_array(motor_diag.poll_reply_latency_max_us)},
                {"wheel_reply_latency_last_us",count_array(motor_diag.poll_reply_latency_last_us)},
                {"bus_receive_errors",count_array(motor_diag.poll_bus_receive_errors)},
                {"bus_rx_overflows",count_array(motor_diag.poll_bus_rx_overflows)},
                {"bus_drained_frames",count_array(motor_diag.poll_bus_drained_frames)},
                {"bus_unmatched_frames",count_array(motor_diag.poll_bus_unmatched_frames)},
                {"bus_tx_error_count",count_array(motor_diag.poll_bus_tx_error_count)},
                {"bus_rx_error_count",count_array(motor_diag.poll_bus_rx_error_count)},
                {"bus_error_status",count_array(motor_diag.poll_bus_error_status)},
                {"bus_tx_fifo_status",count_array(motor_diag.poll_bus_tx_fifo_status)},
                {"bus_diagnostic_valid",count_array(motor_diag.poll_bus_diagnostic_valid)},
                {"bus_diagnostic_timestamp_us",count_array(motor_diag.poll_bus_diagnostic_timestamp_us)}}}}).dump()+'\n';
        if(line.size()>kMaxMessageBytes){error_=SessionError::InvalidSnapshot;return false;}
        if(!emit(line.data(),line.size(),sink))return false;
        sent_motor_poll_timing_=true;
        last_motor_poll_timing_ms_=ms;
    }
    if (motor_speeds_due) {
        const auto& wheel = s.wheels;
        const bool source_ok=wheel.meta.timestamp_us<=kMaxWireInteger&&
            (wheel.meta.source==adcs::DataSource::Hardware||wheel.meta.source==adcs::DataSource::Simulated)&&
            ctx.now_us<=kMaxWireInteger;
        Json sample_times=Json::array(),speeds=Json::array(),valid=Json::array();
        for(std::size_t i=0;i<adcs::kWheelCount;++i){
            const bool aggregate=wheel.meta.validity==adcs::SampleValidity::Valid&&
                adcs::check_wheel_speeds(wheel,ctx)==adcs::DataCheck::Usable;
            const bool per_wheel=wheel.sample_valid[i]&&wheel.sample_timestamp_us[i]<=kMaxWireInteger;
            const auto stamp=per_wheel?wheel.sample_timestamp_us[i]:wheel.meta.timestamp_us;
            const bool available=source_ok&&(per_wheel||aggregate)&&ctx.now_us>=stamp&&
                ctx.now_us-stamp<=500000&&std::isfinite(wheel.relative_rad_s[i]);
            sample_times.push_back(available?Json(stamp):Json(nullptr));
            speeds.push_back(available?Json(wheel.relative_rad_s[i]):Json(nullptr));
            valid.push_back(available);
        }
        const auto line = envelope(next_, ms, "MOTOR_SPEEDS", Json{
            {"timestamp_us", ctx.now_us},
            {"source", wheel.meta.source == adcs::DataSource::Simulated ? "SIMULATED" : "HARDWARE"},
            {"wheel_indices", Json::array({1, 2, 3})},
            {"sample_timestamp_us",std::move(sample_times)},
            {"relative_rad_s",std::move(speeds)},
            {"valid",std::move(valid)}}).dump() + '\n';
        if (line.size() > kMaxMessageBytes) { error_ = SessionError::InvalidSnapshot; return false; }
        if (!emit(line.data(), line.size(), sink)) return false;
        sent_motor_speeds_ = true;
        last_motor_speeds_ms_ = ms;
    }
    if (!attitude) return true;  // motor feedback can remain useful without a valid estimate
    if (yaw) {
        const auto line = envelope(next_, ms, "ATTITUDE_DATA", Json{{"yaw_rad",legacy.yaw_rad},
                                  {"yaw_rate_rad_s",legacy.body_yaw_rate_rad_s}}).dump() + '\n';
        if (!emit(line.data(),line.size(),sink)) return false;
    }
    if (full) {
        const auto& q=s.attitude.body_to_world; const auto& w=s.attitude.body_rate_rad_s;
        const auto line = envelope(next_,ms,"ATTITUDE_3D_DATA",Json{
            {"quaternion_wxyz",Json::array({q.w,q.x,q.y,q.z})},
            {"body_rate_rad_s",Json::array({w.x,w.y,w.z})},
            {"wheel_speed_relative_rad_s",Json::array({s.wheels.relative_rad_s[0],s.wheels.relative_rad_s[1],s.wheels.relative_rad_s[2]})}}).dump()+'\n';
        if (!emit(line.data(),line.size(),sink)) return false;
    }
    return true;
}
}  // namespace adcs_tmtc
