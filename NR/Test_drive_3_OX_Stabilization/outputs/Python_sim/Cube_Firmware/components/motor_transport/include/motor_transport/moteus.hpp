#pragma once
#include "adcs/actuator.hpp"
#include <array>
#include <cstdint>
namespace motor_transport {
struct Frame { std::uint32_t id=0; std::array<std::uint8_t,64> data{}; std::uint8_t size=0; bool fd=true,brs=true,extended=true; };
// Encoders are atomic on failure. IDs are explicitly supplied, never broadcast.
bool query(std::uint8_t node,std::uint8_t host,Frame& out) noexcept;
// Expanded read-only request for range characterization. Keeps query() and its
// narrow control-feedback contract unchanged. Motor temperature is optional:
// moteus reports it only when a correctly configured motor NTC is present.
bool query_diagnostics(std::uint8_t node,std::uint8_t host,Frame& out) noexcept;
bool stop(std::uint8_t node,std::uint8_t host,Frame& out) noexcept;
// Current mode 9, with explicit Q/D phase currents and a bounded watchdog.
bool current(std::uint8_t node,std::uint8_t host,double q_current_a,double d_current_a,
             double watchdog_s,Frame& out) noexcept;
// Pure encoding only: this function does not grant physical actuation permission.
// Torque-mode encoder is reserved for a separately reviewed future feature;
// the three-axis commissioning check uses velocity() instead.
bool torque(std::uint8_t node,std::uint8_t host,double nm,double limit_nm,double watchdog_s,Frame& out) noexcept;
// Position-mode velocity control (NaN position sentinel), with an explicit
// velocity bound, acceleration bound, and short controller watchdog. A NaN
// torque_limit_nm selects moteus' configured global maximum torque. Speeds are
// moteus output revolutions per second; this pure encoder does not authorize
// motion.
bool velocity(std::uint8_t node,std::uint8_t host,double output_turns_s,
              double maximum_output_turns_s,double acceleration_limit_turns_s2,
              double torque_limit_nm,double watchdog_s,Frame& out) noexcept;
// Convert a signed wheel-output RPM target to moteus output rev/s using the
// configured radians-per-controller-output-turn scale. The project limit is
// enforced here as a hard command bound; this is not a measured-speed clamp.
inline constexpr double kMaximumWheelTargetRpm = 3000.0;
bool wheel_rpm_to_output_turns_s(double target_rpm,double radians_per_turn,
                                 double& output_turns_s) noexcept;
struct Reply { double output_turns_s=0; std::uint8_t mode=0,fault=0; };
bool decode(const Frame&,std::uint8_t node,std::uint8_t host,Reply&) noexcept;
struct DiagnosticsReply {
    Reply control;
    double output_torque_nm=0;
    double measured_q_current_a=0;
    double input_voltage_v=0;
    double board_temperature_c=0;
    double motor_temperature_c=0;
    // Raw 32-bit firmware version register (0x101); this is read-only and
    // optional so controllers without that register still provide diagnostics.
    std::uint32_t firmware_version=0;
    bool firmware_version_valid=false;
    // Independent availability bits: an unavailable diagnostic never invalidates
    // the core mode/velocity/fault reply.
    std::uint8_t valid_fields=0;
};
inline constexpr std::uint8_t kDiagTorqueValid=1U<<0;
inline constexpr std::uint8_t kDiagQCurrentValid=1U<<1;
inline constexpr std::uint8_t kDiagVoltageValid=1U<<2;
inline constexpr std::uint8_t kDiagBoardTemperatureValid=1U<<3;
inline constexpr std::uint8_t kDiagMotorTemperatureValid=1U<<4;
bool decode_diagnostics(const Frame&,std::uint8_t node,std::uint8_t host,
                        DiagnosticsReply&) noexcept;
struct FeedbackConfig {
    std::array<std::uint8_t,3> nodes{};
    std::uint8_t host=0;
    // Explicit signed conversion: wheel-relative rad per output-shaft turn.
    std::array<double,3> radians_per_turn{};
    // Per-request deadline; this determines whether a reply belongs to the
    // active CAN query. It is intentionally separate from sample freshness.
    std::uint64_t reply_timeout_us=0;
    // Maximum accepted age of the last real sample for telemetry. This may be
    // longer than the poll period/reply deadline so 10 Hz publication does
    // not alternate valid and stale between successful 10 Hz acquisitions.
    std::uint64_t freshness_timeout_us=500'000;
    std::uint32_t epoch=0;
    // A node is unique within its physical bus, not across separate buses.
    // Default: all wheels share bus 0. Bus indices are explicit, 0..2.
    std::array<std::uint8_t,3> buses{};
};
class FeedbackBank {
public:
    explicit FeedbackBank(const FeedbackConfig&) noexcept;
    bool expect(std::size_t wheel,std::uint64_t now) noexcept;
    bool accept(const Frame&,std::uint64_t now) noexcept;
    bool accept_on_bus(std::uint8_t bus,const Frame&,std::uint64_t now) noexcept;
    // Cancel a timed-out request without discarding earlier replies from
    // independent controllers. A subsequent expect() may retry that slot.
    bool cancel_pending(std::size_t wheel) noexcept;
    bool set_freshness_timeout_us(std::uint64_t timeout_us) noexcept;
    adcs::MotorFeedback feedback(std::uint64_t now) const noexcept;
    adcs::MotorDiagnosticSample diagnostics(std::uint64_t now) const noexcept;
    void reset(std::uint32_t epoch) noexcept;
private:
    FeedbackConfig cfg_;
    std::array<Reply,3> replies_{};
    std::array<DiagnosticsReply,3> diagnostic_replies_{};
    std::array<std::uint64_t,3> sent_{},received_{};
    std::array<bool,3> pending_{},seen_{};
    bool configured_=false;
};
} // namespace motor_transport
