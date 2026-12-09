#include "adcs/wheel_speed_control.hpp"
#include <algorithm>
#include <limits>

namespace adcs {
bool wheel_speed_gains_ok(const WheelSpeedGains& g) noexcept {
    if(!g.max_dt_us) return false;
    for(std::size_t i=0;i<kWheelCount;++i) {
        if(!(g.kp[i]>0) || !std::isfinite(g.kp[i]) || !(g.ki[i]>=0) || !std::isfinite(g.ki[i]) ||
           !(g.kd[i]>=0) || !std::isfinite(g.kd[i]) ||
           !(g.integral_limit_nm[i]>=0) || !std::isfinite(g.integral_limit_nm[i])) return false;
    }
    return true;
}
WheelControlOutput WheelSpeedController::step(const WheelSpeedReference& ref,const MotorFeedback& feedback,
                                              const TimeContext& now,std::uint64_t dt_us,
                                              const ActuatorPolicy& policy) noexcept {
    WheelControlOutput out;
    out.request.meta={now.now_us,now.clock_domain,policy.source,SampleValidity::Valid,now.epoch};
    auto fail=[&](ActuatorState reason) {
        reset(); out.request.enabled=false; out.request.motor_torque_nm={};
        out.applied={reason,{},0}; out.integral_nm={}; return out;
    };
    if(!ref.enabled) return fail(ActuatorState::Disabled);
    if(!wheel_speed_gains_ok(gains_) || !actuator_policy_ok(policy)) return fail(ActuatorState::InvalidConfig);
    if(!dt_us || dt_us>gains_.max_dt_us || dt_us>std::numeric_limits<std::uint64_t>::max()-now.now_us)
        return fail(ActuatorState::InvalidCommand);
    // Context changes are explicit new runs; no integral/history crosses them.
    if(has_time_ && (epoch_!=now.epoch || domain_!=now.clock_domain || source_!=policy.source)) reset();
    if(has_time_ && now.now_us!=next_us_) return fail(ActuatorState::InvalidCommand);
    auto ref_ctx=now; ref_ctx.max_age_us=policy.command_max_age_us;
    bool representation=true;
    for(std::size_t i=0;i<kWheelCount;++i) {
        representation=representation && std::isfinite(ref.relative_rad_s[i]) &&
            std::abs(ref.relative_rad_s[i])<=policy.max_relative_speed_rad_s[i];
    }
    if(classify_sample(ref.meta,representation,ref_ctx)!=DataCheck::Usable || ref.meta.source!=policy.source)
        return fail(ActuatorState::InvalidCommand);
    out.request.enabled=true;
    // Gate feedback/faults before computing error or changing integrals.
    auto gate=limit_motor_command(out.request,feedback,now,policy);
    if(gate.state!=ActuatorState::Enabled) return fail(gate.state);
    const double dt=static_cast<double>(dt_us)*1e-6;
    std::array<double,kWheelCount> candidate{};
    for(std::size_t i=0;i<kWheelCount;++i) {
        out.error_rad_s[i]=ref.relative_rad_s[i]-feedback.speeds.relative_rad_s[i];
        // Derivative is on measured speed, not error, to avoid a torque kick
        // when a commanded RPM target changes. First sample has D=0.
        out.derivative_rad_s2[i]=has_previous_measurement_ ?
            -(feedback.speeds.relative_rad_s[i]-previous_measured_rad_s_[i])/dt : 0.0;
        const double update=integral_[i]+gains_.ki[i]*out.error_rad_s[i]*dt;
        if(!std::isfinite(update) || !std::isfinite(out.error_rad_s[i]) ||
           !std::isfinite(out.derivative_rad_s2[i])) return fail(ActuatorState::InvalidCommand);
        candidate[i]=std::clamp(update,-gains_.integral_limit_nm[i],gains_.integral_limit_nm[i]);
        out.request.motor_torque_nm[i]=gains_.kp[i]*out.error_rad_s[i]+candidate[i]+
            gains_.kd[i]*out.derivative_rad_s2[i];
    }
    auto limited=limit_motor_command(out.request,feedback,now,policy);
    if(limited.state!=ActuatorState::Enabled) return fail(limited.state);
    for(std::size_t i=0;i<kWheelCount;++i) {
        // Conditional integration: do not build torque in the direction that
        // the actuator cannot supply. An unwinding update is still allowed.
        const double excess=out.request.motor_torque_nm[i]-limited.motor_torque_nm[i];
        const bool winding=(out.error_rad_s[i]>0 && excess>0) || (out.error_rad_s[i]<0 && excess<0);
        if(!winding) integral_[i]=candidate[i];
        out.request.motor_torque_nm[i]=gains_.kp[i]*out.error_rad_s[i]+integral_[i]+
            gains_.kd[i]*out.derivative_rad_s2[i];
    }
    out.applied=limit_motor_command(out.request,feedback,now,policy);
    if(out.applied.state!=ActuatorState::Enabled) return fail(out.applied.state);
    out.integral_nm=integral_; has_time_=true; next_us_=now.now_us+dt_us; epoch_=now.epoch;
    for(std::size_t i=0;i<kWheelCount;++i)
        previous_measured_rad_s_[i]=feedback.speeds.relative_rad_s[i];
    has_previous_measurement_=true;
    domain_=now.clock_domain; source_=policy.source;
    return out;
}
} // namespace adcs
