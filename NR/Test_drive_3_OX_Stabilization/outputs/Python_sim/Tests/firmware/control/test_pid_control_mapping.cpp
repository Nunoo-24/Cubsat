#include "adcs/pid_control_mapping.hpp"
#include <cmath>
#include <cstdio>
#include <cstring>

int main() {
    using namespace adcs;
    int failures = 0;
    PidConfiguration preset{};
    std::strcpy(preset.name, "Lab PD");
    preset.kp_nm_rad = 0.08;
    preset.ki_nm_per_rad_s = 0.0;
    preset.kd_nm_s_rad = 0.06;
    BodyControlGains gains{};
    auto check = [&](bool condition, const char* expression) {
        if (!condition) {
            std::fprintf(stderr, "failed: %s\n", expression);
            ++failures;
        }
    };

    check(pid_preset_to_body_control_gains(preset, 50000, gains), "valid PD mapping");
    check(std::abs(gains.angle_gain_s_inv.x - (0.08 / 0.06)) < 1e-12, "Kp/Kd angle gain");
    check(std::abs(gains.angle_gain_s_inv.y - (0.08 / 0.06)) < 1e-12, "same scalar PID gains on y");
    check(std::abs(gains.angle_gain_s_inv.z - (0.08 / 0.06)) < 1e-12, "same scalar PID gains on z");
    check(std::abs(gains.rate_gain_nm_s.x - 0.06) < 1e-12, "Kd rate gain");
    check(std::abs(gains.max_rate_rad_s.x - 30.0 * kPi / 180.0) < 1e-12, "degree to radian bound");
    check(gains.attitude_max_age_us == 50000, "attitude age propagated");

    BodyControlGains unchanged = gains;
    preset.kd_nm_s_rad = 0.0;
    check(!pid_preset_to_body_control_gains(preset, 50000, gains), "reject invalid damping gain");
    preset.kd_nm_s_rad = 0.06;
    check(gains.angle_gain_s_inv.x == unchanged.angle_gain_s_inv.x,
          "failed conversion leaves output unchanged");
    preset.ki_nm_per_rad_s = 0.01;
    check(!pid_preset_to_body_control_gains(preset, 50000, gains),
          "reject unsupported integral term explicitly");
    preset.ki_nm_per_rad_s = 0.0;
    check(!pid_preset_to_body_control_gains(preset, 0, gains),
          "reject missing attitude freshness bound");
    return failures ? 1 : 0;
}
