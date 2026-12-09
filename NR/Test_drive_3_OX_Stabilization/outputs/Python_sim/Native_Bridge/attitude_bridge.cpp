#include "adcs_attitude_bridge.h"
#include "adcs/body_control.hpp"
#include "adcs/estimation_pipeline.hpp"
#include <limits>
#include <new>
struct AdcsAttitudeHandle {
    adcs::WheelMounting mounting;
    adcs::ActuatorPolicy policy;
    adcs::BodyControlGains gains;
    adcs::EstimationPipeline sensing;
    std::uint64_t next_us=0,max_dt_us;
    std::uint32_t epoch=0;
    AdcsAttitudeHandle(const adcs::WheelMounting& m,const adcs::ActuatorPolicy& p,const adcs::BodyControlGains& g,
                       const adcs::EstimationPipelineConfig& s,std::uint64_t dt) noexcept
        :mounting(m),policy(p),gains(g),sensing(s),max_dt_us(dt){}
};
static_assert(sizeof(AdcsAttitudeConfig)==264 && sizeof(AdcsAttitudeInput)==232 && sizeof(AdcsAttitudeOutput)==136);
namespace {
template<class T> bool valid(const T* p) noexcept{return p && p->version==1 && p->size==sizeof(T);}
adcs::Vector3 vector(const double* v) noexcept{return {v[0],v[1],v[2]};}
adcs::RawReadStatus raw_status(std::uint32_t s) noexcept {
    return s==1?adcs::RawReadStatus::Ok:s==2?adcs::RawReadStatus::BusError:adcs::RawReadStatus::NotReady;
}
std::uint32_t state(adcs::ActuatorState s) noexcept {
    switch(s){case adcs::ActuatorState::Disabled:return 0;case adcs::ActuatorState::Enabled:return 1;
        case adcs::ActuatorState::InvalidConfig:return 2;case adcs::ActuatorState::InvalidCommand:return 3;
        case adcs::ActuatorState::FeedbackUnavailable:return 4;case adcs::ActuatorState::DeviceFault:return 5;}
    return 2;
}
std::uint32_t validity(adcs::SampleValidity v) noexcept {
    switch(v){case adcs::SampleValidity::Unavailable:return 0;case adcs::SampleValidity::Valid:return 1;
        case adcs::SampleValidity::Invalid:return 2;}return 2;
}
std::uint32_t estimator_state(adcs::EstimatorState s) noexcept {
    switch(s){case adcs::EstimatorState::WaitingForData:return 0;case adcs::EstimatorState::Initializing:return 1;
        case adcs::EstimatorState::Running:return 2;}return 0;
}
}
int32_t ADCS_CALL adcs_attitude_sizes(uint32_t sizes[3]) noexcept {
    if(!sizes)return ADCS_BAD_ARGUMENT;
    sizes[0]=sizeof(AdcsAttitudeConfig);sizes[1]=sizeof(AdcsAttitudeInput);sizes[2]=sizeof(AdcsAttitudeOutput);return ADCS_OK;
}
int32_t ADCS_CALL adcs_attitude_create(const AdcsAttitudeConfig* c,AdcsAttitudeHandle** out) noexcept {
    if(!c || !out)return ADCS_BAD_ARGUMENT;
    if(!valid(c) || !valid(&c->actuator))return ADCS_BAD_ABI;
    adcs::WheelMounting m;adcs::ActuatorPolicy p;p.source=adcs::DataSource::Simulated;
    p.command_max_age_us=c->actuator.command_max_age_us;p.feedback_max_age_us=c->actuator.feedback_max_age_us;
    for(std::size_t i=0;i<3;++i){m.axes_body[i]=vector(c->actuator.axes_body+3*i);
        p.max_torque_nm[i]=c->actuator.max_torque_nm[i];p.max_relative_speed_rad_s[i]=c->actuator.max_relative_speed_rad_s[i];}
    adcs::BodyControlGains g{vector(c->angle_gain_s_inv),vector(c->rate_gain_nm_s),vector(c->max_body_rate_rad_s),c->attitude_max_age_us};
    if(!adcs::mounting_ok(m) || !adcs::actuator_policy_ok(p) || !adcs::body_control_gains_ok(g) || !c->max_dt_us)return ADCS_BAD_ARGUMENT;
    adcs::EstimationPipelineConfig s;
    s.imu.timing={adcs::DataSource::Simulated,adcs::ClockDomain::Simulation,0,10000,0};s.mag.timing=s.imu.timing;
    s.imu_calibration=adcs::ImuCalibration::identity();s.mag_calibration=adcs::MagCalibration::identity();
    s.estimator=adcs::mpu6050_lis3mdl_starting_config(adcs::ClockDomain::Simulation,0);
    s.estimator.heading_reference=adcs::HeadingReference::FixedMagneticReference;
    s.estimator.magnetic_reference_world=vector(c->magnetic_reference_world_T);
    if(!adcs::estimator_config_ok(s.estimator))return ADCS_BAD_ARGUMENT;
    auto* h=new(std::nothrow) AdcsAttitudeHandle(m,p,g,s,c->max_dt_us);
    if(!h)return ADCS_NO_MEMORY;
    if(!h->sensing.configured()){delete h;return ADCS_BAD_ARGUMENT;}
    *out=h;return ADCS_OK;
}
void ADCS_CALL adcs_attitude_destroy(AdcsAttitudeHandle* h) noexcept{delete h;}
int32_t ADCS_CALL adcs_attitude_reset(AdcsAttitudeHandle* h,uint32_t epoch) noexcept {
    if(!h || epoch<=h->epoch)return ADCS_BAD_ARGUMENT;
    h->sensing.reset(epoch);h->next_us=0;h->epoch=epoch;return ADCS_OK;
}
int32_t ADCS_CALL adcs_attitude_step(AdcsAttitudeHandle* h,const AdcsAttitudeInput* in,AdcsAttitudeOutput* out) noexcept {
    if(!h || !in || !out)return ADCS_BAD_ARGUMENT;
    if(!valid(in) || !valid(out))return ADCS_BAD_ABI;
    if(in->operation>2 || in->imu_status>2 || in->mag_status>2 || in->wheel_validity>2 || in->faults_known>1 || in->reserved)return ADCS_BAD_ARGUMENT;
    if(in->now_us!=h->next_us || in->epoch!=h->epoch || !in->dt_us || in->dt_us>h->max_dt_us ||
       in->dt_us>std::numeric_limits<uint64_t>::max()-in->now_us ||
       (in->imu_status==1 && in->imu_timestamp_us>in->now_us) || (in->mag_status==1 && in->mag_timestamp_us>in->now_us))return ADCS_BAD_TIME;
    h->sensing.process_imu({in->imu_timestamp_us,raw_status(in->imu_status),vector(in->gyro_sensor_rad_s),vector(in->specific_force_sensor_m_s2)},in->now_us);
    h->sensing.process_mag({in->mag_timestamp_us,raw_status(in->mag_status),vector(in->magnetic_sensor_T)},in->now_us);
    const auto estimate=h->sensing.estimate();
    const adcs::SampleMeta meta{in->now_us,adcs::ClockDomain::Simulation,adcs::DataSource::Simulated,adcs::SampleValidity::Valid,h->epoch};
    adcs::MotorFeedback f;f.speeds.meta=meta;f.speeds.meta.timestamp_us=in->wheel_timestamp_us;
    f.speeds.meta.validity=in->wheel_validity==1?adcs::SampleValidity::Valid:
        in->wheel_validity==2?adcs::SampleValidity::Invalid:adcs::SampleValidity::Unavailable;
    for(std::size_t i=0;i<3;++i)f.speeds.relative_rad_s[i]=in->relative_wheel_rad_s[i];
    f.faults_known=in->faults_known==1;f.fault_mask=in->fault_mask;
    const adcs::TimeContext now{in->now_us,adcs::ClockDomain::Simulation,h->epoch,0};
    adcs::BodyControlOutput result;
    if(in->operation==1)result=adcs::control_body_rate({meta,true,vector(in->reference_body_rate_rad_s)},estimate,f,now,h->gains,h->mounting,h->policy);
    if(in->operation==2)result=adcs::control_attitude({meta,true,{in->reference_wxyz[0],in->reference_wxyz[1],in->reference_wxyz[2],in->reference_wxyz[3]}},
        estimate,f,now,h->gains,h->mounting,h->policy);
    AdcsAttitudeOutput value{};value.version=1;value.size=sizeof(value);
    auto& a=value.actuation;a.version=1;a.size=sizeof(a);a.next_us=in->now_us+in->dt_us;a.epoch=h->epoch;
    a.state=state(result.applied.state);a.limited_mask=result.applied.limited_mask;
    for(std::size_t i=0;i<3;++i){a.motor_torque_nm[i]=result.applied.motor_torque_nm[i];
        value.estimated_body_rate_rad_s[i]=adcs::component(estimate.body_rate_rad_s,static_cast<int>(i));}
    const auto& q=estimate.body_to_world;value.estimated_wxyz[0]=q.w;value.estimated_wxyz[1]=q.x;value.estimated_wxyz[2]=q.y;value.estimated_wxyz[3]=q.z;
    value.estimate_timestamp_us=estimate.meta.timestamp_us;value.estimate_validity=validity(estimate.meta.validity);
    value.estimator_state=estimator_state(h->sensing.state());*out=value;h->next_us=a.next_us;return ADCS_OK;
}
