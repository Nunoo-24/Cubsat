#include "adcs_bridge.h"
#include "adcs/actuator.hpp"
#include <cstdio>
#include <cstring>
#include <limits>
namespace {
int failures=0;
#define CHECK(x) do { if(!(x)){std::fprintf(stderr,"line %d: %s\n",__LINE__,#x);++failures;} }while(false)
}
int main() {
    AdcsActuatorConfig config{}; config.version=1; config.size=sizeof(config);
    config.axes_body[0]=config.axes_body[4]=config.axes_body[8]=1;
    config.command_max_age_us=config.feedback_max_age_us=10000;
    for(int i=0;i<3;++i){config.max_torque_nm[i]=0.1;config.max_relative_speed_rad_s[i]=100;}
    AdcsActuatorHandle* h=nullptr;
    CHECK(adcs_actuator_create(&config,&h)==ADCS_OK && h);
    AdcsActuatorInput in{}; in.version=1; in.size=sizeof(in); in.dt_us=10000;
    in.enabled=1; in.wheel_validity=1; in.faults_known=1;
    in.body_reaction_torque_nm[0]=0.3; in.body_reaction_torque_nm[1]=-0.02;
    AdcsActuatorOutput out{}; out.version=1; out.size=sizeof(out);
    CHECK(adcs_actuator_step(h,&in,&out)==ADCS_OK);
    CHECK(out.motor_torque_nm[0]==-0.1 && out.motor_torque_nm[1]==0.02 && out.state==1);
    adcs::WheelMounting m{{adcs::Vector3{1,0,0},adcs::Vector3{0,1,0},adcs::Vector3{0,0,1}}};
    adcs::WheelTorqueRequest r; r.enabled=true;
    r.meta={0,adcs::ClockDomain::Simulation,adcs::DataSource::Simulated,adcs::SampleValidity::Valid,0};
    CHECK(adcs::allocate_body_reaction(m,{0.3,-0.02,0},r.motor_torque_nm));
    adcs::MotorFeedback f; f.speeds.meta=r.meta; f.faults_known=true;
    adcs::ActuatorPolicy policy; policy.source=adcs::DataSource::Simulated;
    policy.max_torque_nm={0.1,0.1,0.1}; policy.max_relative_speed_rad_s={100,100,100};
    policy.command_max_age_us=policy.feedback_max_age_us=10000;
    const auto direct=adcs::simulate_actuator(r,f,{0,adcs::ClockDomain::Simulation,0,0},policy);
    for(int i=0;i<3;++i) CHECK(out.motor_torque_nm[i]==direct.motor_torque_nm[i]);
    const auto old=out;
    CHECK(adcs_actuator_step(h,&in,&out)==ADCS_BAD_TIME && std::memcmp(&old,&out,sizeof(out))==0);
    in.now_us=10000; in.wheel_timestamp_us=10000; in.dt_us=0;
    CHECK(adcs_actuator_step(h,&in,&out)==ADCS_BAD_TIME);
    in.dt_us=10000; in.size=1;
    CHECK(adcs_actuator_step(h,&in,&out)==ADCS_BAD_ABI);
    in.size=sizeof(in); CHECK(adcs_actuator_step(h,&in,&out)==ADCS_OK);
    CHECK(adcs_actuator_reset(h,0)==ADCS_BAD_ARGUMENT);
    CHECK(adcs_actuator_reset(h,1)==ADCS_OK);
    in.now_us=0; in.wheel_timestamp_us=0;
    CHECK(adcs_actuator_step(h,&in,&out)==ADCS_BAD_TIME);
    in.epoch=1; CHECK(adcs_actuator_step(h,&in,&out)==ADCS_OK && out.epoch==1);
    CHECK(adcs_actuator_reset(h,2)==ADCS_OK);
    in.epoch=2; in.dt_us=std::numeric_limits<uint64_t>::max();
    CHECK(adcs_actuator_step(h,&in,&out)==ADCS_OK && out.next_us==in.dt_us);
    in.now_us=out.next_us; in.dt_us=1;
    CHECK(adcs_actuator_step(h,&in,&out)==ADCS_BAD_TIME);
    adcs_actuator_destroy(h);
    CHECK(adcs_actuator_create(nullptr,&h)==ADCS_BAD_ARGUMENT);
    CHECK(adcs_actuator_step(nullptr,&in,&out)==ADCS_BAD_ARGUMENT);
    return failures ? 1:0;
}
