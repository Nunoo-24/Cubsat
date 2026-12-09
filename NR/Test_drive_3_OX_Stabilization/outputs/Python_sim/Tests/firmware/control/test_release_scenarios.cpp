#include "adcs/visual_control.hpp"
#include <cstdio>
using namespace adcs;
namespace {
int failures=0;
void check(bool condition){if(!condition)++failures;}
VisualControlConfig visual_config(){
    VisualControlConfig c;c.source=DataSource::Simulated;c.tracker.clock_domain=ClockDomain::Simulation;
    c.tracker.acquire_confirmations=1;c.reference_body={1,0,0};c.up_body=c.up_world={0,0,1};
    c.max_reference_rate_rad_s=1;c.attitude_max_age_us=20000;c.max_step_us=10000;return c;
}
ControlApplicationConfig control_config(){
    ControlApplicationConfig c;c.actuator.source=DataSource::Simulated;
    c.actuator.max_torque_nm={0.05,0.05,0.05};c.actuator.max_relative_speed_rad_s={400,400,400};
    c.actuator.command_max_age_us=c.actuator.feedback_max_age_us=20000;
    c.mounting.axes_body={Vector3{1,0,0},Vector3{0,1,0},Vector3{0,0,1}};
    c.wheel_gains={{1,1,1},{1,1,1},{0.5,0.5,0.5},20000};
    c.body_gains={{1.5,1.5,1.5},{0.12,0.15,0.18},{0.8,0.8,0.8},20000};
    c.max_step_us=20000;c.reference_timeout_us=100000;return c;
}
ControlInputs inputs(std::uint64_t now){
    ControlInputs in;in.attitude.meta={now,ClockDomain::Simulation,DataSource::Simulated,SampleValidity::Valid,0};
    in.attitude.body_to_world=Quaternion::identity();in.motor.speeds.meta=in.attitude.meta;in.motor.faults_known=true;return in;
}
VisualObservation target(std::uint64_t now){
    VisualObservation frame;frame.meta=inputs(now).attitude.meta;frame.status=TargetStatus::Detected;
    frame.direction_body={0,1,0};return frame;
}
}
int main(){
    VisualApplication app(visual_config(),control_config());auto frame=target(0);
    auto out=app.step(inputs(0),&frame,0,10000,0);
    check(out.visual.available&&!out.control.armed);
    out=app.step(inputs(10000),nullptr,10000,10000,10,ControlAction::Arm);check(out.control.armed);
    for(std::uint64_t now=20000;now<=3200000;now+=10000){
        out=app.step(inputs(now),nullptr,now,10000,now/1000);
        check(out.control.armed&&out.control.applied.state==ActuatorState::Enabled);
        for(double effort:out.control.applied.motor_torque_nm)check(std::isfinite(effort)&&std::abs(effort)<=0.0500001);
    }
    check(out.visual.state==VisualControlState::DegradedHold);
    auto broken=inputs(3210000);broken.motor.fault_mask=1;
    out=app.step(broken,nullptr,3210000,10000,3210);check(!out.control.armed&&out.control.fault_latched);
    out=app.step(inputs(3220000),nullptr,3220000,10000,3220);check(!out.control.armed&&out.control.fault_latched);
    out=app.step(inputs(3230000),nullptr,3230000,10000,3230,ControlAction::ClearFault);
    check(!out.control.armed&&!out.control.fault_latched);
    out=app.step(inputs(3240000),nullptr,3240000,10000,3240);check(!out.control.armed);
    out=app.step(inputs(3250000),nullptr,3250000,10000,3250,ControlAction::Arm);check(out.control.armed);
    broken=inputs(3260000);broken.attitude.meta.validity=SampleValidity::Invalid;
    out=app.step(broken,nullptr,3260000,10000,3260);check(!out.control.armed&&!out.visual.available);
    out=app.step(inputs(3270000),nullptr,3270000,10000,3270);check(!out.control.armed&&!out.visual.available);
    VisualApplication timing(visual_config(),control_config());frame=target(0);
    (void)timing.step(inputs(0),&frame,0,10000,0);
    out=timing.step(inputs(20000),nullptr,20000,10000,20,ControlAction::Arm);
    check(!out.control.armed&&out.control.stop==ControlStop::Timing);
    auto hardware=control_config();hardware.actuator.source=DataSource::Hardware;
    auto vision=visual_config();vision.source=DataSource::Hardware;
    VisualApplication physical(vision,hardware);auto measured=inputs(0);
    measured.attitude.meta.source=measured.motor.speeds.meta.source=DataSource::Hardware;
    frame=target(0);frame.meta.source=DataSource::Hardware;
    (void)physical.step(measured,&frame,0,10000,0);
    measured.attitude.meta.timestamp_us=measured.motor.speeds.meta.timestamp_us=10000;
    out=physical.step(measured,nullptr,10000,10000,10,ControlAction::Arm);
    check(!out.control.armed&&out.control.stop==ControlStop::HardwareDisabled);
    std::printf("C10 integrated fixture failures=%d; no physical or plant-performance claim\n",failures);
    return failures?1:0;
}
