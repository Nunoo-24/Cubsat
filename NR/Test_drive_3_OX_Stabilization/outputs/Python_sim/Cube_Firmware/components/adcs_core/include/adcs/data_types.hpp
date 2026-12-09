#pragma once

// Canonical shared firmware data types (S1, Sensing-owned).
//
// Implements the 3D semantics of SHARED_CONTRACT_v0.2 (full attitude, three
// wheel speeds) on top of the v0.1 sample metadata, time and validity rules.
// The v0.1 scalar Yaw type is kept as an explicit PROJECTION (see
// attitude_projection.hpp). Decisions taken where v0.2 does not fix a layout
// are recorded in Docs/firmware/S1_SHARED_TYPES.md.
//
// Portable core rules: plain value types only. No heap allocation, no ESP-IDF,
// no FreeRTOS, no clocks, no JSON, no sockets, no device handles.
//
// Every consumer (Control, telemetry, simulator bridge) shares THIS definition.
// Do not create parallel copies of these types.

#include <array>
#include <cstddef>
#include <cstdint>
#include <type_traits>

namespace adcs {

static_assert(__cplusplus >= 201703L, "adcs_core requires C++17");

// ---------------------------------------------------------------------------
// Metadata enums
// ---------------------------------------------------------------------------

// Simulation time is caller supplied and may advance independently of wall
// time. Monotonic time belongs to one runtime and cannot be compared across
// devices.
enum class ClockDomain : std::uint8_t { Simulation, Monotonic };

// Where the data came from. Fixture is the default because no device or model
// has provided anything yet; it does not make a sample usable.
enum class DataSource : std::uint8_t { Fixture, Simulated, Hardware };

// Unavailable: no measurement exists (default).
// Valid:       the producer vouches for the representation.
// Invalid:     the producer reports the sample as unusable.
enum class SampleValidity : std::uint8_t { Unavailable, Valid, Invalid };

// C6 / shared contract 0.3. Effective mode is Standby until explicitly armed.
// The selected reference is separate; wire mapping is explicit (ICD 0.4).
enum class OperatingMode : std::uint8_t { Standby, WheelSpeed, BodyRate, Attitude };

// ---------------------------------------------------------------------------
// Primitive value types
// ---------------------------------------------------------------------------

// The containing field supplies unit and frame.
struct Vector3 {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
};

// Hamilton, scalar-first quaternion [w, x, y, z]. q and -q are the same
// rotation. The default is all zeros on purpose: that is NOT a rotation, so a
// consumer that ignores validity cannot mistake default storage for an identity
// attitude. Use Quaternion::identity() for the identity rotation.
struct Quaternion {
    double w = 0.0;
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;

    [[nodiscard]] static constexpr Quaternion identity() noexcept { return {1.0, 0.0, 0.0, 0.0}; }
};

// ---------------------------------------------------------------------------
// Sample metadata
// ---------------------------------------------------------------------------

struct SampleMeta {
    // Acquisition / state-estimate instant in the declared domain, microseconds.
    // NOT the message send time. Zero is a valid instant when validity is Valid.
    std::uint64_t timestamp_us = 0;
    ClockDomain clock_domain = ClockDomain::Monotonic;
    DataSource source = DataSource::Fixture;
    SampleValidity validity = SampleValidity::Unavailable;
    // Run/reset epoch (contract v0.2). "now" and sample time must share the
    // clock domain AND the epoch. A reset starts a new epoch so that samples of
    // a previous run are never treated as current.
    std::uint32_t epoch = 0;
};

// ---------------------------------------------------------------------------
// Sensor samples (driver/adaptor output: normalized units, body frame)
// ---------------------------------------------------------------------------

// Static calibration / bias removal belongs to Sensing's documented calibration
// stage. Do not apply it twice (driver AND estimator).
struct ImuSample {
    SampleMeta meta;
    Vector3 gyro_rad_s;           // angular rate, body frame
    Vector3 specific_force_m_s2;  // accelerometer specific force, body frame
};

struct MagnetometerSample {
    SampleMeta meta;
    Vector3 field_T;  // magnetic flux density, body frame, tesla
};

// ---------------------------------------------------------------------------
// Estimated state
// ---------------------------------------------------------------------------

// Full attitude (canonical, contract v0.2). An estimated state or an explicitly
// labelled fixture; never plant ground truth silently fed back as a sensor.
struct Attitude3DEstimate {
    SampleMeta meta;
    Quaternion body_to_world;  // Hamilton [w,x,y,z]; rotates body vectors into world
    Vector3 body_rate_rad_s;   // body angular velocity about body X/Y/Z (not Euler rates)
};

// Number of reaction wheels supplied (user-reported: three).
inline constexpr std::size_t kWheelCount = 3;

// Wheel spin rates RELATIVE to the body, order W1/W2/W3, rad/s, positive about
// each wheel's declared mounting axis. Mounting axes, signs and scales belong to
// the experiment configuration and are NOT defined here. The absolute axial rate
// is relative_i + axis_i . body_rate.
struct WheelSpeedSample {
    SampleMeta meta;
    std::array<double, kWheelCount> relative_rad_s{};
    // Independent acquisition data for telemetry. Control still gates on meta,
    // which is valid only when the complete wheel set is usable.
    std::array<std::uint64_t, kWheelCount> sample_timestamp_us{};
    std::array<bool, kWheelCount> sample_valid{};
};

inline constexpr std::uint8_t kMotorDiagTorqueValid = 1U << 0;
inline constexpr std::uint8_t kMotorDiagQCurrentValid = 1U << 1;
inline constexpr std::uint8_t kMotorDiagVoltageValid = 1U << 2;
inline constexpr std::uint8_t kMotorDiagBoardTemperatureValid = 1U << 3;
inline constexpr std::uint8_t kMotorDiagMotorTemperatureValid = 1U << 4;
inline constexpr std::uint8_t kMotorDiagKnownMask = kMotorDiagTorqueValid | kMotorDiagQCurrentValid |
    kMotorDiagVoltageValid | kMotorDiagBoardTemperatureValid | kMotorDiagMotorTemperatureValid;

// Controller feedback used for motor-range characterization. valid_fields is
// per wheel so an unsupported/absent diagnostic never becomes a numeric zero.
// W1/W2/W3 are indices only; axis mapping is a separate hardware decision.
struct MotorDiagnosticSample {
    SampleMeta meta;
    // Per-controller presence/timestamp. A missing controller is not a zero
    // mode/fault reply and must be represented explicitly on the wire.
    std::array<std::uint64_t, kWheelCount> sample_timestamp_us{};
    std::array<bool, kWheelCount> sample_valid{};
    std::array<double, kWheelCount> output_torque_nm{};
    std::array<double, kWheelCount> measured_q_current_a{};
    std::array<double, kWheelCount> input_voltage_v{};
    std::array<double, kWheelCount> board_temperature_c{};
    std::array<double, kWheelCount> motor_temperature_c{};
    // Raw moteus firmware version (register 0x101), independently optional.
    std::array<std::uint32_t, kWheelCount> firmware_version{};
    std::array<bool, kWheelCount> firmware_version_valid{};
    std::array<std::uint8_t, kWheelCount> valid_fields{};
    std::array<std::uint8_t, kWheelCount> mode{};
    std::array<std::uint8_t, kWheelCount> fault{};
    // Lifetime counters from the read-only MotorPoller. Per-wheel counters
    // use X/Y/Z indices; the `poll_bus_*` counters use physical bus indices
    // 0..2. These distinguish absent replies from local receive-path errors.
    std::array<std::uint32_t, kWheelCount> poll_queries_sent{};
    std::array<std::uint32_t, kWheelCount> poll_query_attempts{};
    std::array<std::uint32_t, kWheelCount> poll_query_send_busy{};
    std::array<std::uint32_t, kWheelCount> poll_query_send_errors{};
    std::array<std::uint32_t, kWheelCount> poll_query_encode_errors{};
    std::array<std::uint32_t, kWheelCount> poll_replies_accepted{};
    std::array<std::uint32_t, kWheelCount> poll_reply_timeouts{};
    std::array<std::uint32_t, kWheelCount> poll_reply_errors{};
    std::array<std::uint32_t, kWheelCount> poll_reply_latency_count{};
    std::array<std::uint64_t, kWheelCount> poll_reply_latency_sum_us{};
    std::array<std::uint64_t, kWheelCount> poll_reply_latency_min_us{};
    std::array<std::uint64_t, kWheelCount> poll_reply_latency_max_us{};
    std::array<std::uint64_t, kWheelCount> poll_reply_latency_last_us{};
    std::array<std::uint32_t, 3> poll_bus_receive_errors{};
    std::array<std::uint32_t, 3> poll_bus_rx_overflows{};
    std::array<std::uint32_t, 3> poll_bus_drained_frames{};
    std::array<std::uint32_t, 3> poll_bus_unmatched_frames{};
    // Read-only MCP2518FD status per physical bus. Status bits follow the
    // driver's MCP251XFD CiTREC and FIFO status register definitions.
    std::array<std::uint8_t, 3> poll_bus_tx_error_count{};
    std::array<std::uint8_t, 3> poll_bus_rx_error_count{};
    std::array<std::uint8_t, 3> poll_bus_error_status{};
    std::array<std::uint8_t, 3> poll_bus_tx_fifo_status{};
    std::array<bool, 3> poll_bus_diagnostic_valid{};
    std::array<std::uint64_t, 3> poll_bus_diagnostic_timestamp_us{};
    std::uint32_t poller_calls = 0;
    // Wire values mirror MotorPollState/MotorPollFault ordinal values from
    // adcs_runtime/motor_poll.hpp; 255 means unavailable.
    std::uint8_t poller_state = 255;
    std::uint8_t poller_fault = 255;
};

// Device-level sensor diagnostics. Codes are stable wire values in TMTC ICD
// 0.6; counters distinguish an absent/uninitialized sensor from one that was
// initialized but is not producing fresh samples.
enum class SensorInitCode : std::uint8_t {
    NotConfigured = 0, Ready = 1, InvalidConfig = 2, BusError = 3,
    WrongIdentity = 4, ConfigReadbackMismatch = 5
};
enum class SensorReadCode : std::uint8_t { NoSample = 0, Ok = 1, NotReady = 2, BusError = 3, Invalid = 4 };
struct SensorChannelDiagnostics {
    SensorInitCode init = SensorInitCode::NotConfigured;
    SensorReadCode last_read = SensorReadCode::NoSample;
    std::uint32_t samples = 0;
    std::uint32_t not_ready = 0;
    std::uint32_t bus_errors = 0;
    std::uint32_t invalid = 0;
};
struct SensorReadTimingDiagnostics {
    std::uint64_t calls = 0;
    std::uint64_t total_us = 0;
    std::uint64_t max_us = 0;
};
struct ObservationTimingDiagnostics {
    std::uint32_t period_us = 0;
    std::uint64_t starts = 0;
    std::uint64_t skipped = 0;
    std::uint64_t max_lateness_us = 0;
    std::uint64_t max_duration_us = 0;
    std::uint64_t overruns = 0;
    bool clock_fault = false;
    SensorReadTimingDiagnostics imu_read;
    SensorReadTimingDiagnostics magnetometer_read;
};
enum class CanBusInitStage : std::uint8_t {
    NotAttempted = 0,
    InvalidBusCount = 1,
    SpiHostInitFailed = 2,
    ChipSelectRegistrationFailed = 3,
    ControllerInitFailed = 4,
    Ready = 5,
};
struct SensorDiagnostics {
    SensorChannelDiagnostics imu;
    SensorChannelDiagnostics magnetometer;
    SensorChannelDiagnostics battery;
    ObservationTimingDiagnostics observation_timing;
    std::uint8_t imu_init_stage = 0;
    std::uint8_t mpu_probe_68_status = 255, mpu_probe_68_who_am_i = 255;
    std::uint8_t mpu_probe_69_status = 255, mpu_probe_69_who_am_i = 255;
    std::uint8_t mcp_spi_status = 0; // 0 not probed, 1 register reads completed, 2 SPI init failed, 3 read failed
    std::uint8_t mcp_spi_mode = 255; // 255 unavailable; MCP2518FD supports modes 0 and 3
    std::uint8_t mcp_devid = 255; // 255 unavailable; MCP2518FD normally reports 0
    std::uint32_t mcp_oscillator = 0, mcp_controller = 0;
    std::uint8_t mcp_ram_test_status = 0; // MCP RAM read/test/restore result; see SENSOR_STATUS ICD
    std::uint32_t mcp_ram_test_readback = 0, mcp_ram_restore_readback = 0;
    // Runtime CAN startup evidence. `can_bus_ready_mask` uses physical bus
    // slots 0..2; init-stage values use CanBusInitStage wire codes.
    std::uint8_t can_bus_count = 0;
    std::uint8_t can_bus_ready_mask = 0;
    std::array<CanBusInitStage, 3> can_bus_init_stage{};
    bool can_init_attempted = false;
    bool can_bus_count_valid = false;
    bool can_spi_host_ready = false;
    bool motor_poller_ready = false;
};
struct WifiLinkDiagnostics {
    // 0 unavailable, 1 connecting/disconnected, 2 associated without IPv4,
    // 3 connected with IPv4. Never include SSID or credentials in telemetry.
    std::uint8_t state = 0;
    bool status_valid = false;
    std::int8_t rssi_dbm = 0;
    bool rssi_valid = false;
    bool ipv4_valid = false;
    char ipv4[16]{};
    std::uint16_t disconnect_reason = 0; // ESP-IDF / IEEE 802.11 reason; only valid after disconnect
    bool disconnect_reason_valid = false;
    std::uint8_t startup_error = 0; // 1..14 identifies the Wi-Fi initialization stage that failed
    bool startup_error_valid = false;
    bool startup_attempted = false;
};
struct BatteryBuzzerDiagnostics {
    bool initialized = false;
    std::uint32_t init_error = 0;
    std::uint32_t request_count = 0;
    std::uint32_t completed_pulses = 0;
    bool pulse_active = false;
    std::int8_t gpio_readback = -1; // -1 unavailable; 0 low; 1 high
    std::uint32_t output_error_count = 0;
    std::uint32_t last_output_error = 0;
};

struct BatteryTelemetry {
    SampleMeta meta;
    double voltage_V = 0.0;
    double raw_voltage_V = 0.0;
    double adc_pin_mV = 0.0;
    std::uint8_t event = 1; // adcs::BatteryEvent numeric value; 1 = NotConfigured
    bool available = false;
    bool adc_pin_valid = false;
    bool low_warning = false; // Cube-local 6S pack warning with threshold hysteresis
    bool critical_shutdown = false; // active 6S inhibit; clears after safe-voltage recovery dwell
    bool critical_shutdown_request_pending = false; // output STOP not yet accepted
    bool motion_safe = false; // voltage is valid/safe and no critical STOP is pending
    bool warning_assert_pending = false;
    std::uint32_t warning_assert_elapsed_ms = 0;
    std::uint32_t warning_entry_count = 0;
    BatteryBuzzerDiagnostics buzzer;
};

// Raw sensor-axis values used by Ground Station diagnostics/calibration.
// Kept distinct from ImuSample/ MagnetometerSample, whose vectors are in the
// calibrated body frame.
struct RawImuTelemetry {
    SampleMeta meta;
    Vector3 gyro_rad_s_sensor;
    Vector3 specific_force_m_s2_sensor;
};

struct RawMagTelemetry {
    SampleMeta meta;
    Vector3 field_T_sensor;
};

// Legacy scalar Yaw projection (contract v0.1 / ICD ATTITUDE_DATA): the Euler
// yaw of Rz(yaw) Ry(pitch) Rx(roll) and its derivative. It is derived, not the
// integrated state, and it is unavailable at the Euler singularity.
struct AttitudeEstimate {
    SampleMeta meta;
    double yaw_rad = 0.0;              // normalized to [-pi, pi)
    double body_yaw_rate_rad_s = 0.0;  // derivative of the Euler yaw projection
};

// ---------------------------------------------------------------------------
// Telemetry snapshot
// ---------------------------------------------------------------------------

// Coherent set of values supplied by the caller for one call. Creating it does
// not query any device, network or hidden clock.
struct TelemetrySnapshot {
    // Time since program start, supplied by the runtime. NOT a sensor timestamp.
    std::uint64_t uptime_ms = 0;
    OperatingMode operating_mode = OperatingMode::Standby;
    Attitude3DEstimate attitude;
    WheelSpeedSample wheels;
    MotorDiagnosticSample motor_diagnostics;
    RawImuTelemetry raw_imu;
    RawMagTelemetry raw_mag;
    SensorDiagnostics sensor_diagnostics;
    WifiLinkDiagnostics wifi_link;
    BatteryTelemetry battery;
    bool camera_available = false;
};

// Plain data only: copyable by value and safe to hand to a later C ABI mapping.
static_assert(std::is_trivially_copyable_v<SampleMeta>);
static_assert(std::is_trivially_copyable_v<Attitude3DEstimate>);
static_assert(std::is_trivially_copyable_v<WheelSpeedSample>);
static_assert(std::is_trivially_copyable_v<MotorDiagnosticSample>);
static_assert(std::is_trivially_copyable_v<RawImuTelemetry>);
static_assert(std::is_trivially_copyable_v<RawMagTelemetry>);
static_assert(std::is_trivially_copyable_v<SensorDiagnostics>);
static_assert(std::is_trivially_copyable_v<WifiLinkDiagnostics>);
static_assert(std::is_trivially_copyable_v<BatteryBuzzerDiagnostics>);
static_assert(std::is_trivially_copyable_v<BatteryTelemetry>);
static_assert(std::is_trivially_copyable_v<TelemetrySnapshot>);
static_assert(std::is_standard_layout_v<TelemetrySnapshot>);

}  // namespace adcs
