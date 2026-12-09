#pragma once

#include "adcs/actuator.hpp"
#include "motor_transport/mcp_bus.hpp"

#include <array>
#include <cstdint>

namespace adcs_runtime {

struct MoteusStabilizationProfile {
    // All hardware authorization is explicit and false by default.
    bool profile_verified = false;
    bool mapping_verified = false;
    bool torque_limit_verified = false;
    bool stop_behavior_verified = false;
    std::array<std::uint8_t, 3> nodes{};
    std::array<std::uint8_t, 3> buses{};
    std::uint8_t host = 0;
    std::array<double, 3> rated_max_torque_nm{};
    std::array<double, 3> hard_torque_limit_nm{};
    std::array<double, 3> wheel_radians_per_output_turn{};
    double stop_speed_tolerance_rad_s = 0.0;
    std::uint64_t stop_confirmation_dwell_us = 0;
    double command_watchdog_s = 0.0;
    std::uint64_t command_max_age_us = 0;
    std::uint32_t epoch = 0;
    std::uint64_t stop_confirm_timeout_us = 0;
};

struct MoteusStabilizationCanIo {
    void* context = nullptr;
    motor_transport::BusResult (*send)(void*, std::uint8_t,
                                       const motor_transport::Frame&) = nullptr;
    motor_transport::BusResult (*receive)(void*, std::uint8_t,
                                          motor_transport::Frame&) = nullptr;
    std::uint64_t (*now_us)(void*) = nullptr;
    void (*wait_1ms)(void*) = nullptr;
    bool (*begin_stop_transaction)(void*) = nullptr;
    void (*end_stop_transaction)(void*) = nullptr;
};

// Maps already limited wheel torques to explicit moteus node/bus addresses.
// apply_torque refuses stale, simulated, malformed or over-cap commands and
// best-effort stops all wheels after any partial transport failure. stop_all
// succeeds only after every node reports mode 0, fault 0 and fresh near-zero
// speed continuously through the configured confirmation dwell.
class MoteusStabilizationOutput {
public:
    MoteusStabilizationOutput(const MoteusStabilizationProfile&,
                              MoteusStabilizationCanIo) noexcept;

    [[nodiscard]] bool configured() const noexcept { return configured_; }
    [[nodiscard]] bool apply_torque(const adcs::WheelTorqueRequest&) noexcept;
    [[nodiscard]] bool stop_all() noexcept;

private:
    bool stop_all_impl() noexcept;

    MoteusStabilizationProfile profile_;
    MoteusStabilizationCanIo io_;
    bool configured_ = false;
};

}  // namespace adcs_runtime
