#pragma once
#include <array>
#include <cstddef>
#include <cstdint>
#include "adcs/command_dispatch.hpp"
#include "adcs/sample_validation.hpp"
namespace adcs_tmtc {
inline constexpr std::size_t kMaxMessageBytes = 1024;
inline constexpr std::uint64_t kMaxWireInteger = 9007199254740991ULL;
struct OutputSink {
    // Must consume/copy bytes synchronously. False is a fatal transport failure.
    bool (*write)(void*, const char*, std::size_t) = nullptr;
    void* context = nullptr;
};
enum class SessionError { None, InvalidInput, Oversized, InvalidMessage, WrongDirection,
                          SequenceExhausted, InvalidSnapshot, OutputFailed };
struct ReceiveResult { std::size_t completed = 0; SessionError error = SessionError::None; };

enum class CommandReject : std::uint8_t { None, BadPayload, OutOfRange, Unsupported, NotAllowedNow };
enum class MotorCheckWireState : std::uint8_t { Idle, Running, Complete, Aborted, Fault };
struct MotorCheckStatus {
    MotorCheckWireState state = MotorCheckWireState::Idle;
    std::uint8_t motor_number = 0;
    std::uint8_t power_percent = 0;
    const char* detail = "Idle";
};
struct MotorCheckHandler {
    void* context = nullptr;
    std::uint8_t max_power_percent = 0;
    bool (*start)(void*, std::uint8_t, MotorCheckStatus&, CommandReject&) = nullptr;
    bool (*abort)(void*, MotorCheckStatus&, CommandReject&) = nullptr;
    bool (*status)(void*, MotorCheckStatus&) = nullptr;
    void (*link_lost)(void*) = nullptr;
};
// Separate command owner for the isolated, fixed-configuration one-motor test.
// Start and abort carry no user-selected current, slot or duration.
struct MotorPulseHandler {
    void* context = nullptr;
    bool (*start)(void*, MotorCheckStatus&, CommandReject&) = nullptr;
    bool (*abort)(void*, MotorCheckStatus&, CommandReject&) = nullptr;
    bool (*status)(void*, MotorCheckStatus&) = nullptr;
    void (*link_lost)(void*) = nullptr;
};
// Device-side owner for the direct wheel-speed path. A missing handler keeps
// both commands unsupported; no parsing layer may bypass the verified profile.
struct WheelRpmHandler {
    void* context = nullptr;
    double maximum_rpm = 0.0;
    bool (*set_target)(void*, std::uint8_t, double, CommandReject&) = nullptr;
    bool (*stop_all)(void*, CommandReject&) = nullptr;
    void (*link_lost)(void*) = nullptr;
    std::uint16_t minimum_feedback_timeout_ms = 0;
    std::uint16_t maximum_feedback_timeout_ms = 0;
    bool (*get_feedback_timeout)(void*, std::uint16_t&, CommandReject&) = nullptr;
    bool (*set_feedback_timeout)(void*, std::uint16_t, std::uint16_t&, CommandReject&) = nullptr;
    const char* (*last_rejection_detail)(void*) = nullptr;
    // One-based wheel indices authorized by the active board output profile.
    // CAPABILITIES mirrors this mask so the Ground Station enables only the
    // wheel slots this firmware image can command.
    std::uint8_t commandable_wheel_mask = 0;
};
struct MoteusConfigResult {
    std::uint8_t wheel_index = 0;
    std::uint8_t node_id = 0;
    std::uint8_t bus_index = 0;
    char value[160]{};
};
// Fixed-key, read-only moteus conf-get path. The implementation must share
// the established CAN receive owner and must never expose conf-set/write.
struct MoteusConfigHandler {
    void* context = nullptr;
    bool (*read)(void*, std::uint8_t, adcs::MoteusConfigParameter,
                 MoteusConfigResult&, CommandReject&) = nullptr;
};
struct PidPresetHandler {
    void* context = nullptr;
    adcs::PidPresetStatus (*list)(void*, adcs::PidPresetList&) = nullptr;
    adcs::PidPresetStatus (*save)(void*, const adcs::PidConfiguration&,
                                  adcs::PidConfiguration*) = nullptr;
    adcs::PidPresetStatus (*activate)(void*, const char*, adcs::PidConfiguration*) = nullptr;
    adcs::PidPresetStatus (*erase)(void*, const char*) = nullptr;
};
// Optional owner-task queue/apply seam. Success means accepted for deferred
// estimator reconfiguration; it must never mean control was armed.
struct ApplyCalibrationHandler {
    void* context = nullptr;
    bool (*apply)(void*, const adcs::GroundStationCalibrationTransferV1&,
                  CommandReject&) = nullptr;
};
// Optional async control seam. Submit must perform device-side calibration,
// freshness, preset and hardware-profile checks before queueing START. Success
// means QUEUED/STOP accepted, never that the target has been reached.
struct StabilizationHandler {
    void* context = nullptr;
    bool (*submit)(void*, const adcs::StabilizationRequest&,
                   adcs::StabilizationStatus&, CommandReject&) = nullptr;
    bool (*status)(void*, adcs::StabilizationStatus&) = nullptr;
    void (*link_lost)(void*) = nullptr;
};
struct EstimatorSourcesSelection {
    bool gyro_enabled = true;
    bool magnetometer_enabled = true;
    bool camera_enabled = false;
};
struct EstimatorSourcesStatus {
    bool gyro_enabled = true;
    bool gyro_configurable = false;
    bool magnetometer_enabled = true;
    bool magnetometer_configurable = false;
    bool camera_enabled = false;
    bool camera_configurable = false;
    bool applied = false;
    const char* detail = "Estimator source state unavailable";
};
struct EstimatorSourcesHandler {
    void* context = nullptr;
    bool (*get)(void*, EstimatorSourcesStatus&) = nullptr;
    bool (*set)(void*, const EstimatorSourcesSelection&, EstimatorSourcesStatus&,
                CommandReject&) = nullptr;
};
inline constexpr std::size_t kCameraChunkBytes = 510;
inline constexpr std::size_t kCameraMaxFrameBytes = 180000;
struct CameraFrameView {
    std::uint32_t frame_id = 0;
    std::uint64_t timestamp_us = 0;
    std::uint16_t width = 0, height = 0;
    const std::uint8_t* jpeg = nullptr;
    std::size_t jpeg_bytes = 0;
    std::uint32_t crc32 = 0;
};

// One active logical connection. Reconnect clears framing/fatal state but never
// the sender sequence. The owner supplies clocks and a coherent S1 snapshot.
class Session {
public:
    explicit Session(std::uint64_t first_sequence = 0,
                     MotorCheckHandler motor_check = {},
                     PidPresetHandler pid_presets = {},
                     ApplyCalibrationHandler calibration = {},
                     StabilizationHandler stabilization = {},
                     EstimatorSourcesHandler estimator_sources = {},
                     MotorPulseHandler motor_pulse = {},
                     WheelRpmHandler wheel_rpm = {},
                     MoteusConfigHandler moteus_config = {}) noexcept
        : next_(first_sequence), motor_check_(motor_check), pid_presets_(pid_presets),
          calibration_(calibration), stabilization_(stabilization),
          estimator_sources_(estimator_sources), motor_pulse_(motor_pulse), wheel_rpm_(wheel_rpm),
          moteus_config_(moteus_config) {}
    void reconnect() noexcept {
        used_ = 0; error_ = SessionError::None;
        sent_imu_ = sent_mag_ = sent_battery_ = false;
        sent_motor_diagnostics_ = false;
        sent_motor_speeds_ = false;
        sent_sensor_diagnostics_ = false;
        sent_wifi_link_status_ = false;
        sent_motor_poll_timing_ = false;
        last_motor_diagnostics_timestamp_us_ = 0;
        last_sensor_diagnostics_ms_ = 0;
        last_wifi_link_status_ms_ = 0;
        last_motor_poll_timing_ms_ = 0;
        have_camera_frame_ = false; camera_frame_id_ = camera_chunk_index_ = 0;
        camera_chunk_count_ = camera_width_ = camera_height_ = 0;
        camera_timestamp_us_ = camera_frame_bytes_ = 0; camera_crc32_ = 0;
    }
    [[nodiscard]] SessionError error() const noexcept { return error_; }
    [[nodiscard]] std::size_t pending_bytes() const noexcept { return used_; }
    [[nodiscard]] std::uint64_t next_sequence() const noexcept { return next_; }
    ReceiveResult receive(const char* bytes, std::size_t size, const adcs::TelemetrySnapshot& snapshot,
                          std::uint64_t sender_ms, OutputSink sink);
    [[nodiscard]] bool motor_check_enabled() const noexcept {
        return motor_check_.start && motor_check_.abort && motor_check_.status &&
               motor_check_.max_power_percent > 0 && motor_check_.max_power_percent <= 50;
    }
    [[nodiscard]] bool motor_pulse_enabled() const noexcept {
        return motor_pulse_.start && motor_pulse_.abort && motor_pulse_.status;
    }
    [[nodiscard]] bool wheel_rpm_enabled() const noexcept {
        return wheel_rpm_.set_target && wheel_rpm_.stop_all &&
               wheel_rpm_.maximum_rpm > 0.0 && wheel_rpm_.maximum_rpm <= 3000.0;
    }
    [[nodiscard]] bool motor_feedback_timeout_enabled() const noexcept {
        return wheel_rpm_enabled() && wheel_rpm_.get_feedback_timeout &&
               wheel_rpm_.set_feedback_timeout &&
               wheel_rpm_.minimum_feedback_timeout_ms >= 1 &&
               wheel_rpm_.minimum_feedback_timeout_ms <= wheel_rpm_.maximum_feedback_timeout_ms;
    }
    [[nodiscard]] bool pid_presets_enabled() const noexcept {
        return pid_presets_.list && pid_presets_.save && pid_presets_.activate && pid_presets_.erase;
    }
    [[nodiscard]] bool calibration_enabled() const noexcept { return calibration_.apply != nullptr; }
    [[nodiscard]] bool stabilization_enabled() const noexcept {
        return stabilization_.submit && stabilization_.status;
    }
    [[nodiscard]] bool estimator_sources_enabled() const noexcept {
        return estimator_sources_.get && estimator_sources_.set;
    }
    void motor_check_link_lost() noexcept {
        if (motor_check_.link_lost) motor_check_.link_lost(motor_check_.context);
    }
    void motor_pulse_link_lost() noexcept {
        if (motor_pulse_.link_lost) motor_pulse_.link_lost(motor_pulse_.context);
    }
    void wheel_rpm_link_lost() noexcept {
        if (wheel_rpm_.link_lost) wheel_rpm_.link_lost(wheel_rpm_.context);
    }
    void stabilization_link_lost() noexcept {
        if (stabilization_.link_lost) stabilization_.link_lost(stabilization_.context);
    }
    bool publish_motor_check_status(const MotorCheckStatus&, std::uint64_t sender_ms, OutputSink);
    bool publish_current_motor_check_status(std::uint64_t sender_ms, OutputSink);
    bool publish_motor_pulse_status(const MotorCheckStatus&, std::uint64_t sender_ms, OutputSink);
    bool publish_current_motor_pulse_status(std::uint64_t sender_ms, OutputSink);
    bool publish_stabilization_status(const adcs::StabilizationStatus&, std::uint64_t sender_ms,
                                      OutputSink);
    bool publish_current_stabilization_status(std::uint64_t sender_ms, OutputSink);
    // Emits at most one bounded JPEG fragment per call; the caller supplies a
    // stable frame view for the duration of this synchronous call.
    bool publish_camera_frame_chunk(const CameraFrameView&, std::uint64_t sender_ms, OutputSink);
    // An opportunity, not a scheduler. Both packet sequences are reserved
    // together. Full 3D requires usable, same-source attitude and wheel feedback.
    bool publish_attitude(const adcs::TelemetrySnapshot&, const adcs::TimeContext&,
                          std::uint64_t sender_ms, OutputSink);
private:
    bool reserve(std::size_t count);
    bool emit(const char* bytes, std::size_t size, OutputSink);
    std::array<char, kMaxMessageBytes> buffer_{};
    std::size_t used_ = 0;
    std::uint64_t next_ = 0;
    std::uint64_t last_imu_timestamp_us_ = 0, last_mag_timestamp_us_ = 0, last_battery_timestamp_us_ = 0;
    std::uint64_t last_motor_diagnostics_timestamp_us_ = 0;
    std::uint64_t last_motor_speeds_ms_ = 0;
    std::uint64_t last_sensor_diagnostics_ms_ = 0;
    std::uint64_t last_wifi_link_status_ms_ = 0;
    std::uint64_t last_motor_poll_timing_ms_ = 0;
    bool sent_imu_ = false, sent_mag_ = false, sent_battery_ = false, sent_sensor_diagnostics_ = false;
    bool sent_motor_diagnostics_ = false;
    bool sent_motor_speeds_ = false;
    bool sent_wifi_link_status_ = false;
    bool sent_motor_poll_timing_ = false;
    std::uint32_t camera_frame_id_ = 0, camera_chunk_index_ = 0;
    std::uint16_t camera_chunk_count_ = 0, camera_width_ = 0, camera_height_ = 0;
    std::uint64_t camera_timestamp_us_ = 0;
    std::size_t camera_frame_bytes_ = 0;
    std::uint32_t camera_crc32_ = 0;
    bool have_camera_frame_ = false;
    SessionError error_ = SessionError::None;
    MotorCheckHandler motor_check_{};
    PidPresetHandler pid_presets_{};
    ApplyCalibrationHandler calibration_{};
    StabilizationHandler stabilization_{};
    EstimatorSourcesHandler estimator_sources_{};
    MotorPulseHandler motor_pulse_{};
    WheelRpmHandler wheel_rpm_{};
    MoteusConfigHandler moteus_config_{};
};
}  // namespace adcs_tmtc
