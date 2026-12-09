#include "adcs_application_bridge.h"
#include "adcs/control_application.hpp"
#include <limits>
#include <new>
struct AdcsApplicationHandle {
    adcs::ControlApplication application;
    std::uint32_t epoch = 0;
    explicit AdcsApplicationHandle(const adcs::ControlApplicationConfig& c) noexcept : application(c) {}
};
static_assert(sizeof(AdcsSampleStamp) == 24 && sizeof(AdcsApplicationConfig) == 320);
static_assert(sizeof(AdcsApplicationInput) == 296 && sizeof(AdcsApplicationOutput) == 120);
namespace {
template<class T> bool valid(const T* p) noexcept { return p && p->version == 1 && p->size == sizeof(T); }
adcs::Vector3 vector(const double* v) noexcept { return {v[0],v[1],v[2]}; }
adcs::SampleMeta stamp(const AdcsSampleStamp& s) noexcept {
    const auto source = s.source == 0 ? adcs::DataSource::Fixture : s.source == 1 ? adcs::DataSource::Simulated :
        s.source == 2 ? adcs::DataSource::Hardware : static_cast<adcs::DataSource>(255);
    const auto domain = s.domain == 0 ? adcs::ClockDomain::Simulation : s.domain == 1 ? adcs::ClockDomain::Monotonic :
        static_cast<adcs::ClockDomain>(255);
    const auto validity = s.validity == 0 ? adcs::SampleValidity::Unavailable : s.validity == 1 ? adcs::SampleValidity::Valid :
        s.validity == 2 ? adcs::SampleValidity::Invalid : static_cast<adcs::SampleValidity>(255);
    return {s.timestamp_us,domain,source,validity,s.epoch};
}
adcs::OperatingMode mode(std::uint32_t v) noexcept {
    switch (v) {case 0:return adcs::OperatingMode::Standby;case 1:return adcs::OperatingMode::WheelSpeed;
        case 2:return adcs::OperatingMode::BodyRate;case 3:return adcs::OperatingMode::Attitude;}
    return static_cast<adcs::OperatingMode>(255);
}
std::uint32_t mode_code(adcs::OperatingMode v) noexcept {
    switch (v) {case adcs::OperatingMode::Standby:return 0;case adcs::OperatingMode::WheelSpeed:return 1;
        case adcs::OperatingMode::BodyRate:return 2;case adcs::OperatingMode::Attitude:return 3;}
    return 0;
}
adcs::ControlAction action(std::uint32_t v) noexcept {
    switch (v) {case 0:return adcs::ControlAction::None;case 1:return adcs::ControlAction::SelectReference;
        case 2:return adcs::ControlAction::Arm;case 3:return adcs::ControlAction::Disarm;case 4:return adcs::ControlAction::ClearFault;}
    return static_cast<adcs::ControlAction>(255);
}
std::uint32_t stop_code(adcs::ControlStop v) noexcept {
    switch (v) {case adcs::ControlStop::None:return 0;case adcs::ControlStop::OperatorDisarm:return 1;
        case adcs::ControlStop::InvalidConfig:return 2;case adcs::ControlStop::HardwareDisabled:return 3;
        case adcs::ControlStop::ReferenceExpired:return 4;case adcs::ControlStop::WheelFeedback:return 5;
        case adcs::ControlStop::AttitudeFeedback:return 6;case adcs::ControlStop::DriverFault:return 7;
        case adcs::ControlStop::Timing:return 8;case adcs::ControlStop::ControllerRejected:return 9;}
    return 9;
}
std::uint32_t reply_code(adcs::ControlReply v) noexcept {
    switch (v) {case adcs::ControlReply::None:return 0;case adcs::ControlReply::Accepted:return 1;
        case adcs::ControlReply::InvalidReference:return 2;case adcs::ControlReply::OldSequence:return 3;
        case adcs::ControlReply::Denied:return 4;case adcs::ControlReply::FaultLatched:return 5;}
    return 4;
}
}
int32_t ADCS_CALL adcs_application_sizes(uint32_t sizes[3]) noexcept {
    if (!sizes) return ADCS_BAD_ARGUMENT;
    sizes[0]=sizeof(AdcsApplicationConfig);sizes[1]=sizeof(AdcsApplicationInput);sizes[2]=sizeof(AdcsApplicationOutput);return ADCS_OK;
}
int32_t ADCS_CALL adcs_application_create(const AdcsApplicationConfig* c, AdcsApplicationHandle** out) noexcept {
    if (!c || !out) return ADCS_BAD_ARGUMENT;
    if (!valid(c) || !valid(&c->actuator)) return ADCS_BAD_ABI;
    adcs::ControlApplicationConfig value;
    auto& p = value.actuator; p.source = adcs::DataSource::Simulated;
    p.command_max_age_us=c->actuator.command_max_age_us;p.feedback_max_age_us=c->actuator.feedback_max_age_us;
    for (std::size_t i=0;i<3;++i) {
        value.mounting.axes_body[i]=vector(c->actuator.axes_body+3*i);
        p.max_torque_nm[i]=c->actuator.max_torque_nm[i];p.max_relative_speed_rad_s[i]=c->actuator.max_relative_speed_rad_s[i];
        value.wheel_gains.kp[i]=c->wheel_kp[i];value.wheel_gains.ki[i]=c->wheel_ki[i];
        value.wheel_gains.integral_limit_nm[i]=c->integral_limit_nm[i];
    }
    value.max_step_us=c->max_step_us;value.wheel_gains.max_dt_us=c->max_step_us;
    value.reference_timeout_us=c->reference_timeout_us;
    value.body_gains={vector(c->angle_gain_s_inv),vector(c->rate_gain_nm_s),vector(c->max_body_rate_rad_s),c->attitude_max_age_us};
    if (!adcs::control_application_config_ok(value)) return ADCS_BAD_ARGUMENT;
    auto* h = new(std::nothrow) AdcsApplicationHandle(value);
    if (!h) return ADCS_NO_MEMORY;
    *out=h;return ADCS_OK;
}
void ADCS_CALL adcs_application_destroy(AdcsApplicationHandle* h) noexcept { delete h; }
int32_t ADCS_CALL adcs_application_reset(AdcsApplicationHandle* h,uint32_t epoch) noexcept {
    if (!h || !h->application.reset(epoch)) return ADCS_BAD_ARGUMENT;
    h->epoch=epoch;return ADCS_OK;
}
int32_t ADCS_CALL adcs_application_step(AdcsApplicationHandle* h,const AdcsApplicationInput* in,AdcsApplicationOutput* out) noexcept {
    if (!h || !in || !out) return ADCS_BAD_ARGUMENT;
    if (!valid(in) || !valid(out)) return ADCS_BAD_ABI;
    if (in->reserved || in->reserved2 || in->faults_known>1) return ADCS_BAD_ARGUMENT;
    adcs::ControlInputs signals;
    signals.attitude.meta=stamp(in->attitude_stamp);
    signals.attitude.body_to_world={in->estimated_wxyz[0],in->estimated_wxyz[1],in->estimated_wxyz[2],in->estimated_wxyz[3]};
    signals.attitude.body_rate_rad_s=vector(in->estimated_body_rate_rad_s);
    signals.motor.speeds.meta=stamp(in->wheel_stamp);
    signals.motor.faults_known=in->faults_known==1;signals.motor.fault_mask=in->fault_mask;
    adcs::ControlReference r;r.meta=stamp(in->reference_stamp);r.sequence=in->reference_sequence;r.mode=mode(in->reference_mode);
    r.body_rate_rad_s=vector(in->reference_body_rate_rad_s);
    r.body_to_world={in->reference_wxyz[0],in->reference_wxyz[1],in->reference_wxyz[2],in->reference_wxyz[3]};
    for (std::size_t i=0;i<3;++i) {signals.motor.speeds.relative_rad_s[i]=in->relative_wheel_rad_s[i];r.wheel_rad_s[i]=in->reference_wheel_rad_s[i];}
    const auto result=h->application.step(signals,in->now_us,in->dt_us,in->uptime_ms,action(in->action),r);
    AdcsApplicationOutput value{};value.version=1;value.size=sizeof(value);
    auto& a=value.actuation;a.version=1;a.size=sizeof(a);a.epoch=h->epoch;
    a.next_us=in->dt_us<=std::numeric_limits<uint64_t>::max()-in->now_us ? in->now_us+in->dt_us : in->now_us;
    a.state=result.request.enabled ? 1 : 0;a.limited_mask=result.applied.limited_mask;
    for (std::size_t i=0;i<3;++i) {a.motor_torque_nm[i]=result.request.motor_torque_nm[i];value.integral_nm[i]=result.integral_nm[i];}
    value.effective_mode=mode_code(result.snapshot.operating_mode);value.selected_mode=mode_code(result.selected_mode);
    value.armed=result.armed ? 1 : 0;value.fault_latched=result.fault_latched ? 1 : 0;
    value.stop=stop_code(result.stop);value.reply=reply_code(result.reply);value.uptime_ms=result.snapshot.uptime_ms;
    *out=value;return ADCS_OK;
}
