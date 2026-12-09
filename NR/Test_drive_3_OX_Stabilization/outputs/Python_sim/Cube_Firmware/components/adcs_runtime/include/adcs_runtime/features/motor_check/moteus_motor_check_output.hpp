#pragma once

#include "adcs_runtime/features/motor_check/motor_check.hpp"
#include "adcs/data_types.hpp"
#include "adcs/command_dispatch.hpp"
#include "motor_transport/mcp_bus.hpp"

#include <array>
#include <cstdint>

namespace adcs_runtime {

struct MoteusMotorCheckProfile {
    bool profile_verified = false;
    bool mapping_verified = false;
    bool output_limit_verified = false;
    bool stop_behavior_verified = false;
    bool velocity_profile_verified = false;
    std::array<std::uint8_t, 3> nodes{};
    std::array<std::uint8_t, 3> buses{};
    // Bit 0/1/2 authorize X/Y/Z command output. Zero is fail-closed. A
    // single-axis commissioning image sets only the X bit and cannot command
    // either of the other wheels.
    std::uint8_t commandable_wheel_mask = 0;
    std::uint8_t host = 0;
    // Legacy current-mode test settings. Zero leaves that path disabled. The
    // velocity motor check does not use a project-side Q-current threshold.
    std::array<double, 3> verified_motor_continuous_current_limit_a{};
    std::array<double, 3> safe_max_current_a{};
    std::uint8_t safe_max_percent = 0;
    // Runtime feedback is copied from the single MotorPoller owner; do not add
    // a second receive path for motor-check replies on the shared CAN FIFO.
    // Default is a 500 ms fresh-feedback stop window. Commanded builds may
    // adjust it at runtime only within the advertised 250..1500 ms bounds.
    std::uint64_t feedback_max_age_us = 500'000;
    // Must be set from observed wheel coast-down and accepted by the operator.
    // Left zero by default, which keeps physical output disabled.
    std::uint64_t stop_confirmation_timeout_us = 0;
    // A stop is confirmed only after distinct fresh feedback samples remain
    // inside the stop band for this whole interval. Zero keeps output disabled.
    std::uint64_t stop_confirmation_dwell_us = 0;
    double preflight_idle_current_limit_a = 0.0;
    double stop_speed_tolerance_rad_s = 0.0;
    // Measured/accepted controller input-bus range. This is distinct from the
    // motor's phase-voltage limit and must be set from the fitted pack and
    // controller requirements; a positive voltage alone is not enough.
    double minimum_input_voltage_v = 0.0;
    double maximum_input_voltage_v = 0.0;
    // Observed output-shaft speed ceiling derived from an accepted motor
    // voltage/Kv envelope and verified controller output ratio. Runtime uses
    // this as a feedback abort threshold only; it is not a clamp between
    // samples. Verify a controller-side servo.max_velocity/derate separately.
    double maximum_output_speed_rad_s = 0.0;
    // Signed wheel radians per moteus output-shaft turn, matching MotorPoller's
    // wheel-speed conversion. Zero defaults keep RPM output disabled.
    std::array<double, 3> wheel_radians_per_output_turn{};
    std::array<double, 3> velocity_acceleration_limit_turns_s2{};
    // NaN delegates maximum torque to moteus' configured global limit.
    std::array<double, 3> velocity_torque_limit_nm{};
    double maximum_wheel_rpm = 0.0;
};

// Return false for invalid limits, non-finite telemetry, or a bus voltage
// outside the profile's explicitly accepted supply window.
bool moteus_input_voltage_in_range(const MoteusMotorCheckProfile&,
                                   double voltage_v) noexcept;
bool moteus_output_speed_in_range(const MoteusMotorCheckProfile&,
                                  double speed_rad_s) noexcept;
bool moteus_wheel_speed_in_range(const MoteusMotorCheckProfile&,
                                 double wheel_speed_rad_s) noexcept;
bool moteus_feedback_is_after(std::uint64_t sample_us,
                              std::uint64_t command_us) noexcept;
MotorCheckIo::Feedback validate_moteus_motor_check_feedback(
    const MoteusMotorCheckProfile&, bool preflight, std::uint8_t wheel,
    std::uint8_t expected_mode, std::uint64_t after_us, std::uint64_t now_us,
    const adcs::WheelSpeedSample&, const adcs::MotorDiagnosticSample&,
    const char** detail = nullptr) noexcept;

struct MotorCheckCanOutput {
    void* context = nullptr;
    motor_transport::BusResult (*send)(void*, std::uint8_t bus,
                                       const motor_transport::Frame&) = nullptr;
    MotorCheckIo::Feedback (*feedback)(void*, const MoteusMotorCheckProfile&,
                                       bool preflight, std::uint8_t wheel,
                                       std::uint8_t expected_mode,
                                       std::uint64_t after_us,
                                       std::uint64_t now_us) = nullptr;
    std::uint64_t (*now_us)(void*) = nullptr;
    std::uint64_t (*feedback_timestamp_us)(void*, std::uint8_t wheel) = nullptr;
    bool (*set_feedback_freshness_us)(void*, std::uint64_t) = nullptr;
    const char* (*feedback_detail)(void*, const MoteusMotorCheckProfile&, bool,
                                   std::uint8_t, std::uint8_t, std::uint64_t,
                                   std::uint64_t) = nullptr;
    // Refines a failed send result (e.g. lock timeout vs. full MCP TX FIFO).
    const char* (*send_detail)(void*) = nullptr;
};

// Adapts the bounded sequential check to explicit moteus nodes and CAN buses.
// Every physical verification field defaults false. This adapter only writes
// commands; the shared MotorPoller owns CAN responses. A successful run waits
// for fresh mode-0/fault-0/near-zero-speed feedback after each stop.
class MoteusMotorCheckOutput {
public:
    MoteusMotorCheckOutput(const MoteusMotorCheckProfile&, MotorCheckCanOutput) noexcept;
    bool configured() const noexcept { return configured_; }
    bool velocity_configured() const noexcept { return velocity_configured_; }
    bool wheel_allowed(std::uint8_t wheel) const noexcept {
        return wheel < profile_.nodes.size() &&
            (profile_.commandable_wheel_mask & (1U << wheel)) != 0;
    }
    std::uint8_t commandable_wheel_mask() const noexcept {
        return profile_.commandable_wheel_mask;
    }
    double maximum_wheel_rpm() const noexcept {
        return velocity_configured_ ? profile_.maximum_wheel_rpm : 0.0;
    }
    std::uint64_t feedback_max_age_us() const noexcept { return profile_.feedback_max_age_us; }
    bool set_feedback_max_age_us(std::uint64_t age_us) noexcept;
    std::uint64_t stop_confirmation_timeout_us() const noexcept {
        return profile_.stop_confirmation_timeout_us;
    }
    double safe_current_for_slot(std::uint8_t wheel) const noexcept {
        return configured_ && wheel < profile_.safe_max_current_a.size() ?
            profile_.safe_max_current_a[wheel] : 0.0;
    }
    std::uint8_t safe_max_percent() const noexcept {
        return configured_ ? profile_.safe_max_percent : static_cast<std::uint8_t>(0);
    }
    MotorCheckConfig sequencer_config() const noexcept;
    MotorCheckIo io() noexcept;
    bool send_fixed_current(std::uint8_t wheel, double q_current_a,
                            std::uint32_t watchdog_us) noexcept;
    bool send_velocity_target(std::uint8_t wheel, double target_rpm,
                              std::uint32_t watchdog_us) noexcept;
    bool send_stop(std::uint8_t wheel) noexcept;
    bool send_stop_all() noexcept;
    const char* last_output_detail() const noexcept { return last_output_detail_; }
    const char* feedback_detail(bool preflight, std::uint8_t wheel,
                                std::uint8_t expected_mode, std::uint64_t after_us,
                                std::uint64_t now_us) const noexcept;
    MotorCheckIo::Feedback idle_feedback(std::uint64_t now_us) noexcept;
    MotorCheckIo::Feedback slot_feedback(std::uint8_t wheel, std::uint8_t expected_mode,
                                         std::uint64_t after_us,
                                         std::uint64_t now_us) noexcept;
    // Validate the newest hardware sample after a host target began, without
    // requiring it to be newer than every Cube-local watchdog refresh frame.
    MotorCheckIo::Feedback target_feedback(std::uint8_t wheel,
                                           std::uint8_t expected_mode,
                                           std::uint64_t target_started_us,
                                           std::uint64_t now_us) noexcept;

private:
    static bool set_power(void*, std::uint8_t, std::uint8_t, std::uint32_t);
    static bool stop(void*, std::uint8_t);
    static MotorCheckIo::Feedback preflight(void*, std::uint64_t);
    static MotorCheckIo::Feedback feedback(void*, std::uint8_t, std::uint8_t,
                                           std::uint64_t, std::uint64_t);
    bool set_power(std::uint8_t, std::uint8_t, std::uint32_t);
    bool stop(std::uint8_t);
    void reset_stop_dwell(std::uint8_t) noexcept;
    MotorCheckIo::Feedback apply_stop_dwell(std::uint8_t,
                                            MotorCheckIo::Feedback,
                                            std::uint64_t) noexcept;

    MoteusMotorCheckProfile profile_;
    MotorCheckCanOutput can_;
    std::array<std::uint64_t, 3> last_power_command_us_{};
    std::array<std::uint64_t, 3> last_stop_command_us_{};
    std::array<std::uint64_t, 3> stop_dwell_started_us_{};
    std::array<std::uint64_t, 3> stop_last_sample_us_{};
    std::array<bool, 3> stop_dwell_active_{};
    bool configured_ = false;
    bool velocity_configured_ = false;
    const char* last_output_detail_ = "none";
    char output_detail_buffer_[96]{};
};

}  // namespace adcs_runtime
