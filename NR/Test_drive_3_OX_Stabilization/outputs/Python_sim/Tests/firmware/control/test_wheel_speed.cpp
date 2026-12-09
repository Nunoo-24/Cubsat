#include "adcs/wheel_speed_control.hpp"
#include "adcs_wheel_bridge.h"
#include <cstdio>
namespace { int failures=0;
#define CHECK(x) do {if(!(x)){std::fprintf(stderr,"line %d: %s\n",__LINE__,#x);++failures;}}while(false)
}
int main() {
    using namespace adcs;
    WheelSpeedGains gains; gains.kp={1,1,1}; gains.ki={1,1,1};
    gains.integral_limit_nm={0.5,0.5,0.5}; gains.max_dt_us=10000;
    WheelSpeedController controller(gains);
    ActuatorPolicy policy; policy.source=DataSource::Simulated; policy.max_torque_nm={1,1,1};
    policy.max_relative_speed_rad_s={100,100,100}; policy.command_max_age_us=policy.feedback_max_age_us=10000;
    WheelSpeedReference ref; ref.enabled=true; ref.relative_rad_s={50,0,0};
    ref.meta={0,ClockDomain::Simulation,DataSource::Simulated,SampleValidity::Valid,0};
    MotorFeedback f; f.speeds.meta=ref.meta; f.faults_known=true;
    TimeContext now{0,ClockDomain::Simulation,0,0};
    auto out=controller.step(ref,f,now,10000,policy);
    CHECK(out.applied.motor_torque_nm[0]==1 && out.integral_nm[0]==0); // no windup
    for(int i=1;i<100;++i) {
        now.now_us=static_cast<std::uint64_t>(i)*10000; ref.meta.timestamp_us=now.now_us; f.speeds.meta=ref.meta;
        out=controller.step(ref,f,now,10000,policy);
    }
    CHECK(out.integral_nm[0]==0);
    now.now_us+=10000; ref.meta.timestamp_us=now.now_us; f.speeds.meta=ref.meta; ref.relative_rad_s[0]=0.1;
    out=controller.step(ref,f,now,10000,policy);
    CHECK(out.integral_nm[0]>0 && out.applied.motor_torque_nm[0]>0.1);
    f.fault_mask=1; now.now_us+=10000; ref.meta.timestamp_us=now.now_us; f.speeds.meta=ref.meta;
    out=controller.step(ref,f,now,10000,policy);
    CHECK(out.applied.state==ActuatorState::DeviceFault && out.integral_nm[0]==0 && !out.request.enabled);
    f.fault_mask=0; ref.enabled=false;
    CHECK(controller.step(ref,f,now,10000,policy).applied.state==ActuatorState::Disabled);
    ref.enabled=true; ref.relative_rad_s[0]=101;
    CHECK(controller.step(ref,f,now,10000,policy).applied.state==ActuatorState::InvalidCommand);
    ref.relative_rad_s[0]=1; f.speeds.meta.validity=SampleValidity::Unavailable;
    CHECK(controller.step(ref,f,now,10000,policy).applied.state==ActuatorState::FeedbackUnavailable);
    f.speeds.meta=ref.meta;
    CHECK(controller.step(ref,f,now,0,policy).applied.state==ActuatorState::InvalidCommand);
    CHECK(controller.step(ref,f,now,10001,policy).applied.state==ActuatorState::InvalidCommand);
    out=controller.step(ref,f,now,10000,policy); CHECK(out.applied.state==ActuatorState::Enabled);
    CHECK(controller.step(ref,f,now,10000,policy).applied.state==ActuatorState::InvalidCommand); // duplicate control time
    controller.reset(); now.now_us=0; ref.meta.timestamp_us=0; f.speeds.meta=ref.meta;
    CHECK(controller.step(ref,f,now,5000,policy).applied.state==ActuatorState::Enabled);
    now.now_us=5000; ref.meta.timestamp_us=5000; f.speeds.meta=ref.meta;
    CHECK(controller.step(ref,f,now,10000,policy).applied.state==ActuatorState::Enabled); // upcoming interval may differ
    WheelSpeedGains pid_gains;
    pid_gains.kp={0.01,0.01,0.01}; pid_gains.ki={0,0,0};
    pid_gains.kd={0.1,0,0}; pid_gains.integral_limit_nm={0.5,0.5,0.5};
    pid_gains.max_dt_us=10'000;
    CHECK(wheel_speed_gains_ok(pid_gains));
    WheelSpeedController pid(pid_gains);
    WheelSpeedReference pid_ref; pid_ref.enabled=true; pid_ref.relative_rad_s={0,0,0};
    pid_ref.meta={0,ClockDomain::Simulation,DataSource::Simulated,SampleValidity::Valid,0};
    MotorFeedback pid_feedback; pid_feedback.speeds.meta=pid_ref.meta; pid_feedback.faults_known=true;
    TimeContext pid_time{0,ClockDomain::Simulation,0,0};
    auto pid_out=pid.step(pid_ref,pid_feedback,pid_time,10'000,policy);
    CHECK(pid_out.applied.state==ActuatorState::Enabled && pid_out.derivative_rad_s2[0]==0);
    pid_time.now_us=10'000; pid_ref.meta.timestamp_us=10'000;
    pid_feedback.speeds.meta=pid_ref.meta; pid_feedback.speeds.relative_rad_s[0]=0.1;
    pid_out=pid.step(pid_ref,pid_feedback,pid_time,10'000,policy);
    CHECK(std::abs(pid_out.derivative_rad_s2[0]+10.0)<1e-12);
    CHECK(pid_out.applied.state==ActuatorState::Enabled &&
          std::abs(pid_out.applied.motor_torque_nm[0]+1.0)<1e-12);
    auto invalid_derivative_gains=pid_gains;
    invalid_derivative_gains.kd[1]=-0.1;
    CHECK(!wheel_speed_gains_ok(invalid_derivative_gains));
    AdcsWheelConfig config{}; config.version=1; config.size=sizeof(config);
    config.max_dt_us=10000; config.command_max_age_us=config.feedback_max_age_us=10000;
    for(int i=0;i<3;++i) {
        config.max_torque_nm[i]=1; config.max_relative_speed_rad_s[i]=100;
        config.kp[i]=config.ki[i]=1; config.integral_limit_nm[i]=0.5;
    }
    AdcsWheelHandle* h=nullptr; CHECK(adcs_wheel_create(&config,&h)==ADCS_OK);
    AdcsWheelInput in{}; in.version=1; in.size=sizeof(in); in.dt_us=10000;
    in.enabled=in.faults_known=in.wheel_validity=1; in.reference_relative_rad_s[0]=0.1;
    AdcsActuatorOutput native{}; native.version=1; native.size=sizeof(native);
    controller.reset(); ref.relative_rad_s={0.1,0,0};
    for(int step=0;step<10;++step) {
        in.now_us=in.wheel_timestamp_us=static_cast<std::uint64_t>(step)*10000;
        now.now_us=in.now_us; ref.meta.timestamp_us=in.now_us; f.speeds.meta=ref.meta;
        const auto direct=controller.step(ref,f,now,10000,policy);
        CHECK(adcs_wheel_step(h,&in,&native)==ADCS_OK && native.state==1);
        for(int i=0;i<3;++i) CHECK(native.motor_torque_nm[i]==direct.applied.motor_torque_nm[i]);
    }
    CHECK(adcs_wheel_step(h,&in,&native)==ADCS_BAD_TIME);
    CHECK(adcs_wheel_reset(h,1)==ADCS_OK);
    in.now_us=in.wheel_timestamp_us=0; in.epoch=1;
    CHECK(adcs_wheel_step(h,&in,&native)==ADCS_OK);
    CHECK(std::abs(native.motor_torque_nm[0]-0.101)<1e-14);
    adcs_wheel_destroy(h);
    return failures ? 1:0;
}
