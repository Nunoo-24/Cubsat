#pragma once
#include "adcs/actuator.hpp"

namespace adcs {
struct WheelSpeedReference {
    SampleMeta meta;
    bool enabled=false;
    std::array<double,kWheelCount> relative_rad_s{};
};
struct WheelSpeedGains {
    // Per-wheel gains: kp N m/(rad/s), ki N m/rad, kd N m*s^2/rad.
    // Integral state is already in N m. kd=0 explicitly disables D action.
    std::array<double,kWheelCount> kp{},ki{},integral_limit_nm{};
    std::uint64_t max_dt_us=0;
    std::array<double,kWheelCount> kd{};
};
struct WheelControlOutput {
    WheelTorqueRequest request;
    AppliedActuation applied;
    std::array<double,kWheelCount> error_rad_s{},derivative_rad_s2{},integral_nm{};
};
[[nodiscard]] bool wheel_speed_gains_ok(const WheelSpeedGains&) noexcept;
class WheelSpeedController {
public:
    explicit WheelSpeedController(const WheelSpeedGains& gains) noexcept : gains_(gains) {}
    void reset() noexcept {
        integral_={}; previous_measured_rad_s_={}; has_time_=false;
        has_previous_measurement_=false;
    }
    [[nodiscard]] WheelControlOutput step(const WheelSpeedReference&,const MotorFeedback&,
                                          const TimeContext&,std::uint64_t dt_us,
                                          const ActuatorPolicy&) noexcept;
private:
    WheelSpeedGains gains_;
    std::array<double,kWheelCount> integral_{};
    std::array<double,kWheelCount> previous_measured_rad_s_{};
    std::uint64_t next_us_=0;
    std::uint32_t epoch_=0;
    ClockDomain domain_=ClockDomain::Monotonic;
    DataSource source_=DataSource::Fixture;
    bool has_time_=false;
    bool has_previous_measurement_=false;
};
} // namespace adcs
