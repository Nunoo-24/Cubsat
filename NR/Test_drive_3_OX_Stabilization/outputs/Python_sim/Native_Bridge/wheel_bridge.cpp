#include "adcs_wheel_bridge.h"
#include "adcs/wheel_speed_control.hpp"
#include <limits>
#include <new>
struct AdcsWheelHandle {
    adcs::ActuatorPolicy policy;
    adcs::WheelSpeedController controller;
    std::uint64_t next_us=0;
    std::uint32_t epoch=0;
    AdcsWheelHandle(const adcs::ActuatorPolicy& p,const adcs::WheelSpeedGains& g) noexcept :policy(p),controller(g){}
};
static_assert(sizeof(AdcsWheelConfig)==152 && sizeof(AdcsWheelInput)==104);
namespace {
template<class T> bool valid(const T* p) noexcept {return p && p->version==1 && p->size==sizeof(T);}
std::uint32_t state(adcs::ActuatorState s) noexcept {
    switch(s) {
        case adcs::ActuatorState::Disabled:return 0;
        case adcs::ActuatorState::Enabled:return 1;
        case adcs::ActuatorState::InvalidConfig:return 2;
        case adcs::ActuatorState::InvalidCommand:return 3;
        case adcs::ActuatorState::FeedbackUnavailable:return 4;
        case adcs::ActuatorState::DeviceFault:return 5;
    }
    return 2;
}
}
int32_t ADCS_CALL adcs_wheel_sizes(uint32_t sizes[3]) noexcept {
    if(!sizes)return ADCS_BAD_ARGUMENT;
    sizes[0]=sizeof(AdcsWheelConfig); sizes[1]=sizeof(AdcsWheelInput); sizes[2]=sizeof(AdcsActuatorOutput); return ADCS_OK;
}
int32_t ADCS_CALL adcs_wheel_create(const AdcsWheelConfig* c,AdcsWheelHandle** out) noexcept {
    if(!c || !out)return ADCS_BAD_ARGUMENT;
    if(!valid(c))return ADCS_BAD_ABI;
    adcs::ActuatorPolicy p; p.source=adcs::DataSource::Simulated;
    p.command_max_age_us=c->command_max_age_us; p.feedback_max_age_us=c->feedback_max_age_us;
    adcs::WheelSpeedGains g; g.max_dt_us=c->max_dt_us;
    for(std::size_t i=0;i<3;++i) {
        p.max_torque_nm[i]=c->max_torque_nm[i]; p.max_relative_speed_rad_s[i]=c->max_relative_speed_rad_s[i];
        g.kp[i]=c->kp[i]; g.ki[i]=c->ki[i]; g.integral_limit_nm[i]=c->integral_limit_nm[i];
    }
    if(!adcs::actuator_policy_ok(p) || !adcs::wheel_speed_gains_ok(g))return ADCS_BAD_ARGUMENT;
    auto* h=new(std::nothrow) AdcsWheelHandle(p,g);
    if(!h)return ADCS_NO_MEMORY;
    *out=h; return ADCS_OK;
}
void ADCS_CALL adcs_wheel_destroy(AdcsWheelHandle* h) noexcept {delete h;}
int32_t ADCS_CALL adcs_wheel_reset(AdcsWheelHandle* h,uint32_t epoch) noexcept {
    if(!h || epoch<=h->epoch)return ADCS_BAD_ARGUMENT;
    h->controller.reset(); h->next_us=0; h->epoch=epoch; return ADCS_OK;
}
int32_t ADCS_CALL adcs_wheel_step(AdcsWheelHandle* h,const AdcsWheelInput* in,AdcsActuatorOutput* out) noexcept {
    if(!h || !in || !out)return ADCS_BAD_ARGUMENT;
    if(!valid(in) || !valid(out))return ADCS_BAD_ABI;
    if(in->enabled>1 || in->faults_known>1 || in->wheel_validity>2 || in->reserved)return ADCS_BAD_ARGUMENT;
    if(in->now_us!=h->next_us || in->epoch!=h->epoch || !in->dt_us ||
       in->dt_us>std::numeric_limits<uint64_t>::max()-in->now_us)return ADCS_BAD_TIME;
    adcs::WheelSpeedReference ref; ref.enabled=in->enabled==1;
    ref.meta={in->now_us,adcs::ClockDomain::Simulation,adcs::DataSource::Simulated,adcs::SampleValidity::Valid,h->epoch};
    adcs::MotorFeedback f; f.speeds.meta=ref.meta; f.speeds.meta.timestamp_us=in->wheel_timestamp_us;
    switch(in->wheel_validity) {
        case 0:f.speeds.meta.validity=adcs::SampleValidity::Unavailable;break;
        case 1:f.speeds.meta.validity=adcs::SampleValidity::Valid;break;
        case 2:f.speeds.meta.validity=adcs::SampleValidity::Invalid;break;
    }
    for(std::size_t i=0;i<3;++i) {
        ref.relative_rad_s[i]=in->reference_relative_rad_s[i]; f.speeds.relative_rad_s[i]=in->measured_relative_rad_s[i];
    }
    f.faults_known=in->faults_known==1; f.fault_mask=in->fault_mask;
    const auto result=h->controller.step(ref,f,{in->now_us,adcs::ClockDomain::Simulation,h->epoch,0},in->dt_us,h->policy);
    AdcsActuatorOutput value{}; value.version=1; value.size=sizeof(value); value.next_us=in->now_us+in->dt_us;
    value.epoch=h->epoch; value.state=state(result.applied.state); value.limited_mask=result.applied.limited_mask;
    for(std::size_t i=0;i<3;++i)value.motor_torque_nm[i]=result.applied.motor_torque_nm[i];
    *out=value; h->next_us=value.next_us; return ADCS_OK;
}
