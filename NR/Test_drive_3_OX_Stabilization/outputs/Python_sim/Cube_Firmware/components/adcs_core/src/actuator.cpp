#include "adcs/actuator.hpp"
#include <algorithm>

// Maps body torque requests through wheel-axis geometry and rejects unsafe data.
namespace adcs {
bool mounting_ok(const WheelMounting& m) noexcept {
    for (const auto& a : m.axes_body) {
        if (!is_finite(a) || std::abs(norm(a)-1.0)>1e-6) return false;
    }
    return std::abs(dot(m.axes_body[0],cross(m.axes_body[1],m.axes_body[2])))>1e-6;
}
bool allocate_body_reaction(const WheelMounting& m,const Vector3& t,
                            std::array<double,kWheelCount>& out) noexcept {
    if (!mounting_ok(m) || !is_finite(t)) return false;
    const auto& a=m.axes_body;
    const double det=dot(a[0],cross(a[1],a[2]));
    const std::array<double,kWheelCount> u{
        -dot(t,cross(a[1],a[2]))/det, -dot(t,cross(a[2],a[0]))/det, -dot(t,cross(a[0],a[1]))/det};
    for (const auto v : u) if (!std::isfinite(v)) return false;
    out=u; return true;
}
bool actuator_policy_ok(const ActuatorPolicy& p) noexcept {
    if (p.source!=DataSource::Simulated && p.source!=DataSource::Hardware) return false;
    if (!p.command_max_age_us || !p.feedback_max_age_us) return false;
    for (std::size_t i=0;i<kWheelCount;++i) {
        if (!(p.max_torque_nm[i]>0) || !std::isfinite(p.max_torque_nm[i]) ||
            !(p.max_relative_speed_rad_s[i]>0) || !std::isfinite(p.max_relative_speed_rad_s[i])) return false;
    }
    return true;
}
AppliedActuation limit_motor_command(const WheelTorqueRequest& r,const MotorFeedback& f,
                                     const TimeContext& now,const ActuatorPolicy& p) noexcept {
    AppliedActuation out;
    if (!r.enabled) return out; // always allow an immediate disable
    if (!actuator_policy_ok(p)) { out.state=ActuatorState::InvalidConfig; return out; }
    auto ctx=now; ctx.max_age_us=p.command_max_age_us;
    bool finite=true;
    for (const auto u:r.motor_torque_nm) finite=finite && std::isfinite(u);
    if (classify_sample(r.meta,finite,ctx)!=DataCheck::Usable || r.meta.source!=p.source) {
        out.state=ActuatorState::InvalidCommand; return out;
    }
    ctx.max_age_us=p.feedback_max_age_us;
    if (check_wheel_speeds(f.speeds,ctx)!=DataCheck::Usable || f.speeds.meta.source!=p.source || !f.faults_known) {
        out.state=ActuatorState::FeedbackUnavailable; return out;
    }
    if (f.fault_mask) { out.state=ActuatorState::DeviceFault; return out; }
    out.state=ActuatorState::Enabled;
    for (std::size_t i=0;i<kWheelCount;++i) {
        double u=std::clamp(r.motor_torque_nm[i],-p.max_torque_nm[i],p.max_torque_nm[i]);
        const double speed=f.speeds.relative_rad_s[i];
        // At/beyond the configured guard, permit only inward electromagnetic
        // torque. This cannot guarantee an absolute speed bound under coupled
        // body motion, delay or external acceleration; no fictitious brake.
        if ((speed>=p.max_relative_speed_rad_s[i] && u>0) ||
            (speed<=-p.max_relative_speed_rad_s[i] && u<0)) u=0;
        out.motor_torque_nm[i]=u;
        if (u!=r.motor_torque_nm[i]) out.limited_mask|=static_cast<std::uint8_t>(1U<<i);
    }
    return out;
}
AppliedActuation simulate_actuator(const WheelTorqueRequest& r,const MotorFeedback& f,
                                  const TimeContext& now,const ActuatorPolicy& p) noexcept {
    if (p.source!=DataSource::Simulated) return {ActuatorState::InvalidConfig,{},0};
    return limit_motor_command(r,f,now,p);
}
} // namespace adcs
