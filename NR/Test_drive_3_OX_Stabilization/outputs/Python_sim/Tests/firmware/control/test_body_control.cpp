#include "adcs/body_control.hpp"
#include <cstdio>
namespace {int failures=0;
#define CHECK(x) do {if(!(x)){std::fprintf(stderr,"line %d: %s\n",__LINE__,#x);++failures;}}while(false)
}
int main() {
    using namespace adcs;
    BodyControlGains g{{1.5,1.5,1.5},{0.12,0.15,0.18},{0.8,0.8,0.8},20000};
    WheelMounting mounting{{Vector3{1,0,0},Vector3{0,1,0},Vector3{0,0,1}}};
    ActuatorPolicy p;p.source=DataSource::Simulated;p.max_torque_nm={0.05,0.05,0.05};
    p.max_relative_speed_rad_s={400,400,400};p.command_max_age_us=p.feedback_max_age_us=20000;
    SampleMeta meta{0,ClockDomain::Simulation,DataSource::Simulated,SampleValidity::Valid,0};
    Attitude3DEstimate estimate;estimate.meta=meta;estimate.body_to_world=Quaternion::identity();
    MotorFeedback f;f.speeds.meta=meta;f.faults_known=true;
    AttitudeReference ref{meta,true,quaternion_from_rotation_vector({0,0,kPi/4})};
    TimeContext now{0,ClockDomain::Simulation,0,0};
    auto out=control_attitude(ref,estimate,f,now,g,mounting,p);
    CHECK(out.applied.state==ActuatorState::Enabled && out.applied.motor_torque_nm[2]<0);
    CHECK(out.rate_reference_rad_s.z==0.8 && std::abs(out.error_rotation_body.z-kPi/4)<1e-12);
    auto minus=ref;minus.body_to_world={-ref.body_to_world.w,0,0,-ref.body_to_world.z};
    CHECK(control_attitude(minus,estimate,f,now,g,mounting,p).applied.motor_torque_nm==out.applied.motor_torque_nm);
    ref.body_to_world={0,1,0,0};minus.body_to_world={0,-1,0,0};
    CHECK(control_attitude(minus,estimate,f,now,g,mounting,p).applied.motor_torque_nm==
          control_attitude(ref,estimate,f,now,g,mounting,p).applied.motor_torque_nm);
    // Crossing -pi/pi uses the short arc, without Euler wrapping/unwinding.
    ref.body_to_world=quaternion_from_rotation_vector({0,0,-179*kPi/180});
    estimate.body_to_world=quaternion_from_rotation_vector({0,0,179*kPi/180});
    out=control_attitude(ref,estimate,f,now,g,mounting,p);
    CHECK(std::abs(out.error_rotation_body.z-2*kPi/180)<1e-12);
    estimate.body_to_world=Quaternion::identity();estimate.body_rate_rad_s={0,0,0.2};
    BodyRateReference rate{meta,true,{0,0,0}};
    out=control_body_rate(rate,estimate,f,now,g,mounting,p);
    CHECK(out.body_reaction_torque_nm.z<0 && out.applied.motor_torque_nm[2]>0);
    f.fault_mask=1;out=control_body_rate(rate,estimate,f,now,g,mounting,p);
    CHECK(out.applied.state==ActuatorState::DeviceFault && !out.request.enabled);
    CHECK((out.request.motor_torque_nm==std::array<double,3>{}));
    f.fault_mask=0;estimate.meta.validity=SampleValidity::Unavailable;
    CHECK(control_body_rate(rate,estimate,f,now,g,mounting,p).applied.state==ActuatorState::FeedbackUnavailable);
    estimate.meta=meta;now.now_us=20001;rate.meta.timestamp_us=now.now_us;f.speeds.meta.timestamp_us=now.now_us;
    CHECK(control_body_rate(rate,estimate,f,now,g,mounting,p).applied.state==ActuatorState::FeedbackUnavailable);
    rate.enabled=false;CHECK(control_body_rate(rate,estimate,f,now,g,mounting,p).applied.state==ActuatorState::Disabled);
    ref.body_to_world={};CHECK(control_attitude(ref,estimate,f,{0,ClockDomain::Simulation,0,0},g,mounting,p).applied.state==ActuatorState::InvalidCommand);
    return failures?1:0;
}
