#include "adcs/body_control.hpp"
#include <algorithm>

// Converts quaternion/rate error to bounded wheel requests; the adapter owns actuation authorization.
namespace adcs {
bool body_control_gains_ok(const BodyControlGains& g) noexcept {
    for(int i=0;i<3;++i) {
        const double a=component(g.angle_gain_s_inv,i),r=component(g.rate_gain_nm_s,i),m=component(g.max_rate_rad_s,i);
        if(!(a>0) || !std::isfinite(a) || !(r>0) || !std::isfinite(r) || !(m>0) || !std::isfinite(m))return false;
    }
    return g.attitude_max_age_us>0;
}
namespace {
BodyControlOutput disabled(ActuatorState state) noexcept {BodyControlOutput out;out.applied.state=state;return out;}
BodyControlOutput rate(const BodyRateReference& ref,const Attitude3DEstimate& estimate,const MotorFeedback& feedback,
                       const TimeContext& now,const BodyControlGains& g,const WheelMounting& mounting,
                       const ActuatorPolicy& policy) noexcept {
    if(!ref.enabled)return disabled(ActuatorState::Disabled);
    if(!body_control_gains_ok(g) || !actuator_policy_ok(policy) || !mounting_ok(mounting))
        return disabled(ActuatorState::InvalidConfig);
    auto ctx=now;ctx.max_age_us=policy.command_max_age_us;
    bool representation=is_finite(ref.rate_rad_s);
    for(int i=0;i<3;++i) representation=representation && std::abs(component(ref.rate_rad_s,i))<=component(g.max_rate_rad_s,i);
    if(classify_sample(ref.meta,representation,ctx)!=DataCheck::Usable || ref.meta.source!=policy.source)
        return disabled(ActuatorState::InvalidCommand);
    ctx.max_age_us=g.attitude_max_age_us;
    if(check_attitude_3d(estimate,ctx)!=DataCheck::Usable || estimate.meta.source!=policy.source)
        return disabled(ActuatorState::FeedbackUnavailable);
    BodyControlOutput out;out.request.meta={now.now_us,now.clock_domain,policy.source,SampleValidity::Valid,now.epoch};
    out.request.enabled=true;out.rate_reference_rad_s=ref.rate_rad_s;
    for(int i=0;i<3;++i) set_component(out.body_reaction_torque_nm,i,
        component(g.rate_gain_nm_s,i)*(component(ref.rate_rad_s,i)-component(estimate.body_rate_rad_s,i)));
    if(!allocate_body_reaction(mounting,out.body_reaction_torque_nm,out.request.motor_torque_nm))
        return disabled(ActuatorState::InvalidCommand);
    out.applied=limit_motor_command(out.request,feedback,now,policy);
    if(out.applied.state!=ActuatorState::Enabled){out.request.enabled=false;out.request.motor_torque_nm={};}
    return out;
}
}
BodyControlOutput control_body_rate(const BodyRateReference& ref,const Attitude3DEstimate& estimate,
                                   const MotorFeedback& feedback,const TimeContext& now,const BodyControlGains& g,
                                   const WheelMounting& mounting,const ActuatorPolicy& policy) noexcept {
    return rate(ref,estimate,feedback,now,g,mounting,policy);
}
BodyControlOutput control_attitude(const AttitudeReference& ref,const Attitude3DEstimate& estimate,
                                  const MotorFeedback& feedback,const TimeContext& now,const BodyControlGains& g,
                                  const WheelMounting& mounting,const ActuatorPolicy& policy) noexcept {
    if(!ref.enabled)return disabled(ActuatorState::Disabled);
    if(!body_control_gains_ok(g) || !actuator_policy_ok(policy) || !mounting_ok(mounting))
        return disabled(ActuatorState::InvalidConfig);
    auto ctx=now;ctx.max_age_us=policy.command_max_age_us;
    if(classify_sample(ref.meta,is_unit_quaternion(ref.body_to_world),ctx)!=DataCheck::Usable || ref.meta.source!=policy.source)
        return disabled(ActuatorState::InvalidCommand);
    ctx.max_age_us=g.attitude_max_age_us;
    if(check_attitude_3d(estimate,ctx)!=DataCheck::Usable || estimate.meta.source!=policy.source)
        return disabled(ActuatorState::FeedbackUnavailable);
    auto q=multiply(conjugate(estimate.body_to_world),ref.body_to_world);
    // Make the exact 180-degree tie deterministic for q and -q as well.
    if(q.w<0 || (q.w==0 && (q.x<0 || (q.x==0 && (q.y<0 || (q.y==0 && q.z<0)))))) q={-q.w,-q.x,-q.y,-q.z};
    const auto error=rotation_vector_from_quaternion(q);
    if(!is_finite(error))return disabled(ActuatorState::InvalidCommand);
    BodyRateReference demand;demand.meta=ref.meta;demand.enabled=true;
    for(int i=0;i<3;++i) {
        const double value=component(g.angle_gain_s_inv,i)*component(error,i);
        if(!std::isfinite(value))return disabled(ActuatorState::InvalidCommand);
        const double bound=component(g.max_rate_rad_s,i);
        set_component(demand.rate_rad_s,i,std::clamp(value,-bound,bound));
    }
    auto out=rate(demand,estimate,feedback,now,g,mounting,policy);out.error_rotation_body=error;return out;
}
} // namespace adcs
