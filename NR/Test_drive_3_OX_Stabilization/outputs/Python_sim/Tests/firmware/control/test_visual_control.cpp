#include "adcs/visual_control.hpp"
#include <cstdio>
int main(){
    using namespace adcs;
    int failures=0;
    const auto check=[&](bool pass){if(!pass)++failures;};
    VisualControlConfig cfg;cfg.source=DataSource::Simulated;cfg.tracker.clock_domain=ClockDomain::Simulation;
    cfg.tracker.acquire_confirmations=1;cfg.reference_body={1,0,0};cfg.up_body=cfg.up_world={0,0,1};
    cfg.attitude_max_age_us=20000;cfg.max_step_us=10000;cfg.max_reference_rate_rad_s=1;
    VisualControl visual(cfg);
    Attitude3DEstimate a;a.meta={0,ClockDomain::Simulation,DataSource::Simulated,SampleValidity::Valid,0};
    a.body_to_world=Quaternion::identity();
    VisualObservation frame;frame.meta=a.meta;frame.status=TargetStatus::Detected;
    frame.direction_body={0,1,0};
    auto out=visual.step(a,&frame,0,10000);
    check(out.available&&out.state==VisualControlState::Tracking);
    check(rotation_angle_between(a.body_to_world,out.reference.body_to_world)<=0.010001);
    ControlApplicationConfig control;
    control.actuator.source=DataSource::Simulated;
    control.actuator.max_torque_nm={1,1,1};control.actuator.max_relative_speed_rad_s={400,400,400};
    control.actuator.command_max_age_us=control.actuator.feedback_max_age_us=20000;
    control.mounting.axes_body={Vector3{1,0,0},Vector3{0,1,0},Vector3{0,0,1}};
    control.wheel_gains={{1,1,1},{1,1,1},{0.5,0.5,0.5},20000};
    control.body_gains={{1.5,1.5,1.5},{0.12,0.15,0.18},{0.8,0.8,0.8},20000};
    control.max_step_us=20000;control.reference_timeout_us=100000;
    ControlApplication application(control);
    ControlInputs inputs;inputs.attitude=a;inputs.motor.speeds.meta=a.meta;inputs.motor.faults_known=true;
    check(application.step(inputs,0,10000,0,ControlAction::SelectReference,out.reference).reply==ControlReply::Accepted);
    inputs.attitude.meta.timestamp_us=inputs.motor.speeds.meta.timestamp_us=10000;
    const auto active=application.step(inputs,10000,10000,10,ControlAction::Arm);
    check(active.armed&&active.applied.state==ActuatorState::Enabled);
    check(active.request.motor_torque_nm[2]<0); // positive body yaw needs negative wheel torque
    for(std::uint64_t now=10000;now<=3100000;now+=10000){
        a.meta.timestamp_us=now;out=visual.step(a,nullptr,now,10000);
        check(out.available);
    }
    check(out.state==VisualControlState::DegradedHold);
    check(rotation_angle_between(out.reference.body_to_world,quaternion_from_rotation_vector({0,0,kPi/2}))<1e-6);
    const auto sequence=out.reference.sequence;
    a.meta.validity=SampleValidity::Invalid;out=visual.step(a,nullptr,3110000,10000);check(!out.available);
    a.meta.validity=SampleValidity::Valid;a.meta.timestamp_us=3120000;
    out=visual.step(a,nullptr,3120000,10000);check(!out.available);
    frame.meta=a.meta;out=visual.step(a,&frame,3130000,10000);
    check(out.available&&out.reference.sequence>sequence);
    visual.reset();a.meta.source=DataSource::Hardware;check(!visual.step(a,&frame,3140000,10000).available);
    std::printf("visual control failures=%d\n",failures);return failures?1:0;
}
