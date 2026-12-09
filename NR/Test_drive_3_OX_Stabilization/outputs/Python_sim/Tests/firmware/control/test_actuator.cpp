#include "adcs/actuator.hpp"
#include <cstdio>
#include <limits>
namespace {
int failures=0;
#define CHECK(x) do { if(!(x)){std::fprintf(stderr,"line %d: %s\n",__LINE__,#x);++failures;} }while(false)
}
int main() {
    using namespace adcs;
    WheelMounting m{{Vector3{1,0,0},Vector3{0,1,0},Vector3{0,0,1}}};
    std::array<double,3> u{7,8,9};
    CHECK(allocate_body_reaction(m,{1,-2,3},u) && u[0]==-1 && u[1]==2 && u[2]==-3);
    const double s=std::sqrt(0.5); m.axes_body[1]={s,s,0};
    CHECK(allocate_body_reaction(m,{1,-2,3},u));
    const auto reaction=scale(add(add(scale(m.axes_body[0],u[0]),scale(m.axes_body[1],u[1])),scale(m.axes_body[2],u[2])),-1);
    CHECK(norm(sub(reaction,{1,-2,3}))<1e-12);
    m.axes_body[2]=m.axes_body[0]; const auto old=u;
    CHECK(!allocate_body_reaction(m,{1,2,3},u) && u==old);
    ActuatorPolicy p; p.source=DataSource::Simulated; p.max_torque_nm={0.1,0.2,0.3};
    p.max_relative_speed_rad_s={10,20,30}; p.command_max_age_us=50; p.feedback_max_age_us=100;
    WheelTorqueRequest r; r.enabled=true;
    r.meta={0,ClockDomain::Simulation,DataSource::Simulated,SampleValidity::Valid,3};
    r.motor_torque_nm={0.5,-0.4,0.3};
    MotorFeedback f; f.speeds.meta=r.meta; f.faults_known=true;
    TimeContext ctx{50,ClockDomain::Simulation,3,0};
    auto out=simulate_actuator(r,f,ctx,p);
    CHECK(out.state==ActuatorState::Enabled && out.limited_mask==3);
    CHECK(out.motor_torque_nm[0]==0.1 && out.motor_torque_nm[1]==-0.2 && out.motor_torque_nm[2]==0.3);
    f.speeds.relative_rad_s={10,-20,31}; out=simulate_actuator(r,f,ctx,p);
    CHECK((out.motor_torque_nm==std::array<double,3>{}));
    r.motor_torque_nm={-0.1,0.1,-0.1}; out=simulate_actuator(r,f,ctx,p);
    CHECK(out.motor_torque_nm==r.motor_torque_nm); // inward command remains possible
    f.fault_mask=1; CHECK(simulate_actuator(r,f,ctx,p).state==ActuatorState::DeviceFault);
    f.fault_mask=0; f.faults_known=false; CHECK(simulate_actuator(r,f,ctx,p).state==ActuatorState::FeedbackUnavailable);
    f.faults_known=true; ctx.now_us=51; CHECK(simulate_actuator(r,f,ctx,p).state==ActuatorState::InvalidCommand);
    ctx.now_us=0; ctx.epoch=4; CHECK(simulate_actuator(r,f,ctx,p).state==ActuatorState::InvalidCommand);
    ctx.epoch=3; r.motor_torque_nm[0]=std::numeric_limits<double>::quiet_NaN();
    CHECK(simulate_actuator(r,f,ctx,p).state==ActuatorState::InvalidCommand);
    r.enabled=false; CHECK(simulate_actuator(r,f,ctx,p).state==ActuatorState::Disabled);
    p.source=DataSource::Hardware; CHECK(simulate_actuator(r,f,ctx,p).state==ActuatorState::InvalidConfig);
    return failures ? 1:0;
}
