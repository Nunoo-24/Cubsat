#include "adcs_bridge.h"
#include "adcs/actuator.hpp"
#include <limits>
#include <new>
#include <type_traits>

struct AdcsActuatorHandle {
    adcs::WheelMounting mounting;
    adcs::ActuatorPolicy policy;
    std::uint64_t next_us=0;
    std::uint32_t epoch=0;
};
static_assert(sizeof(double)==8 && std::numeric_limits<double>::is_iec559);
static_assert(sizeof(AdcsActuatorConfig)==144 && sizeof(AdcsActuatorInput)==104 && sizeof(AdcsActuatorOutput)==56);
static_assert(std::is_standard_layout_v<AdcsActuatorInput>);
namespace {
template<class T> bool header_ok(const T* p) noexcept { return p && p->version==ADCS_ABI_VERSION && p->size==sizeof(T); }
std::uint32_t state_code(adcs::ActuatorState s) noexcept {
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
uint32_t ADCS_CALL adcs_bridge_abi_version(void) noexcept { return ADCS_ABI_VERSION; }
int32_t ADCS_CALL adcs_actuator_sizes(uint32_t sizes[3]) noexcept {
    if(!sizes) return ADCS_BAD_ARGUMENT;
    sizes[0]=sizeof(AdcsActuatorConfig); sizes[1]=sizeof(AdcsActuatorInput); sizes[2]=sizeof(AdcsActuatorOutput);
    return ADCS_OK;
}
int32_t ADCS_CALL adcs_actuator_create(const AdcsActuatorConfig* c,AdcsActuatorHandle** out) noexcept {
    if(!c || !out) return ADCS_BAD_ARGUMENT;
    if(!header_ok(c)) return ADCS_BAD_ABI;
    AdcsActuatorHandle value;
    value.policy.source=adcs::DataSource::Simulated;
    for(std::size_t i=0;i<3;++i) {
        value.mounting.axes_body[i]={c->axes_body[3*i],c->axes_body[3*i+1],c->axes_body[3*i+2]};
        value.policy.max_torque_nm[i]=c->max_torque_nm[i];
        value.policy.max_relative_speed_rad_s[i]=c->max_relative_speed_rad_s[i];
    }
    value.policy.command_max_age_us=c->command_max_age_us;
    value.policy.feedback_max_age_us=c->feedback_max_age_us;
    if(!adcs::mounting_ok(value.mounting) || !adcs::actuator_policy_ok(value.policy)) return ADCS_BAD_ARGUMENT;
    auto* instance=new(std::nothrow) AdcsActuatorHandle(value);
    if(!instance) return ADCS_NO_MEMORY;
    *out=instance; return ADCS_OK;
}
void ADCS_CALL adcs_actuator_destroy(AdcsActuatorHandle* h) noexcept { delete h; }
int32_t ADCS_CALL adcs_actuator_reset(AdcsActuatorHandle* h,uint32_t epoch) noexcept {
    if(!h || epoch<=h->epoch) return ADCS_BAD_ARGUMENT;
    h->next_us=0; h->epoch=epoch; return ADCS_OK;
}
int32_t ADCS_CALL adcs_actuator_step(AdcsActuatorHandle* h,const AdcsActuatorInput* in,AdcsActuatorOutput* out) noexcept {
    if(!h || !in || !out) return ADCS_BAD_ARGUMENT;
    if(!header_ok(in) || !header_ok(out)) return ADCS_BAD_ABI;
    if(in->enabled>1 || in->faults_known>1 || in->wheel_validity>2 || in->reserved) return ADCS_BAD_ARGUMENT;
    if(in->now_us!=h->next_us || in->epoch!=h->epoch || !in->dt_us ||
       in->dt_us>std::numeric_limits<uint64_t>::max()-in->now_us) return ADCS_BAD_TIME;
    adcs::WheelTorqueRequest request;
    request.meta={in->now_us,adcs::ClockDomain::Simulation,adcs::DataSource::Simulated,adcs::SampleValidity::Valid,h->epoch};
    request.enabled=in->enabled==1;
    const adcs::Vector3 body{in->body_reaction_torque_nm[0],in->body_reaction_torque_nm[1],in->body_reaction_torque_nm[2]};
    if(request.enabled && !adcs::allocate_body_reaction(h->mounting,body,request.motor_torque_nm)) return ADCS_BAD_ARGUMENT;
    adcs::MotorFeedback f;
    f.speeds.meta=request.meta; f.speeds.meta.timestamp_us=in->wheel_timestamp_us;
    switch(in->wheel_validity) {
        case 0:f.speeds.meta.validity=adcs::SampleValidity::Unavailable;break;
        case 1:f.speeds.meta.validity=adcs::SampleValidity::Valid;break;
        case 2:f.speeds.meta.validity=adcs::SampleValidity::Invalid;break;
    }
    for(std::size_t i=0;i<3;++i) f.speeds.relative_rad_s[i]=in->relative_wheel_speed_rad_s[i];
    f.faults_known=in->faults_known==1; f.fault_mask=in->fault_mask;
    const auto result=adcs::simulate_actuator(request,f,{in->now_us,adcs::ClockDomain::Simulation,h->epoch,0},h->policy);
    AdcsActuatorOutput value{}; value.version=ADCS_ABI_VERSION; value.size=sizeof(value);
    value.next_us=in->now_us+in->dt_us; value.epoch=h->epoch; value.state=state_code(result.state);
    value.limited_mask=result.limited_mask;
    for(std::size_t i=0;i<3;++i) value.motor_torque_nm[i]=result.motor_torque_nm[i];
    *out=value; h->next_us=value.next_us; return ADCS_OK;
}
