#include "adcs/control_application.hpp"
#include "adcs_tmtc/session.hpp"
#include <cstdio>
#include <limits>
#include <string>

namespace {
using namespace adcs;
int failures = 0;
#define CHECK(x) do { if (!(x)) { std::fprintf(stderr,"line %d: %s\n",__LINE__,#x); ++failures; } } while(false)
void check_status(const ControlOutput& out, const char* mode) {
    adcs_tmtc::Session session;
    std::string wire;
    const adcs_tmtc::OutputSink sink{[](void* p,const char* bytes,std::size_t n) {
        static_cast<std::string*>(p)->append(bytes,n); return true;
    },&wire};
    constexpr char request[] = "{\"version\":1,\"seq\":7,\"msg_id\":\"GET_STATUS\",\"t_ms\":0,\"data\":{}}\n";
    CHECK(session.receive(request,sizeof(request)-1,out.snapshot,19,sink).completed == 1);
    CHECK(wire.find("\"mode\":\"" + std::string(mode) + "\"") != std::string::npos);
    CHECK(wire.find("\"uptime_ms\":444") != std::string::npos);
    CHECK(wire.find("\"ACK\"") < wire.find("\"SYSTEM_STATUS\""));
}
ControlApplicationConfig config() {
    ControlApplicationConfig c;
    c.actuator.source = DataSource::Simulated;
    c.actuator.max_torque_nm = {1,1,1}; c.actuator.max_relative_speed_rad_s = {400,400,400};
    c.actuator.command_max_age_us = c.actuator.feedback_max_age_us = 20000;
    c.mounting.axes_body = {Vector3{1,0,0},Vector3{0,1,0},Vector3{0,0,1}};
    c.wheel_gains = {{1,1,1},{1,1,1},{0.5,0.5,0.5},20000};
    c.body_gains = {{1.5,1.5,1.5},{0.12,0.15,0.18},{0.8,0.8,0.8},20000};
    c.max_step_us = 20000; c.reference_timeout_us = 100000;
    return c;
}
ControlInputs frame(std::uint64_t now, std::uint32_t epoch = 0, DataSource source = DataSource::Simulated) {
    ControlInputs in;
    in.attitude.meta = {now,ClockDomain::Simulation,source,SampleValidity::Valid,epoch};
    in.attitude.body_to_world = Quaternion::identity();
    in.motor.speeds.meta = in.attitude.meta; in.motor.faults_known = true;
    return in;
}
struct Run {
    ControlApplication app;
    std::uint64_t now = 0, seq = 0;
    explicit Run(ControlApplicationConfig c = config()) : app(c) {}
    ControlReference reference(OperatingMode mode = OperatingMode::WheelSpeed) {
        ControlReference r; r.meta = frame(now).attitude.meta; r.sequence = seq++; r.mode = mode;
        r.wheel_rad_s = {0.1,0,0}; r.body_to_world = Quaternion::identity(); r.body_rate_rad_s = {0,0,0.2};
        return r;
    }
    ControlOutput tick(ControlAction action = ControlAction::None, const ControlReference& r = {}) {
        const auto out = app.step(frame(now),now,10000,444,action,r); now += 10000; return out;
    }
};
void modes_and_references() {
    Run r;
    auto out = r.tick(ControlAction::Arm);
    CHECK(!out.armed && out.reply == ControlReply::Denied && out.snapshot.operating_mode == OperatingMode::Standby);
    check_status(out,"STANDBY");
    auto ref = r.reference(); out = r.tick(ControlAction::SelectReference,ref);
    CHECK(!out.armed && out.selected_mode == OperatingMode::WheelSpeed);
    out = r.tick(ControlAction::Arm);
    CHECK(out.armed && out.snapshot.operating_mode == OperatingMode::WheelSpeed && out.snapshot.uptime_ms == 444);
    check_status(out,"WHEEL_SPEED");
    CHECK(out.request.enabled && out.request.motor_torque_nm == out.applied.motor_torque_nm);
    CHECK(out.integral_nm[0] > 0 && out.integral_nm[0] < 0.002);
    const auto first_integral = out.integral_nm[0];
    ref = r.reference(); out = r.tick(ControlAction::SelectReference,ref);
    CHECK(out.integral_nm[0] > first_integral); // renewal is not a reset
    ref = r.reference(); ref.wheel_rad_s[0] = 0.2;
    out = r.tick(ControlAction::SelectReference,ref);
    CHECK(out.armed && std::abs(out.integral_nm[0] - 0.002) < 1e-12); // changed goal resets integral
    ref = r.reference(); ref.wheel_rad_s[0] = 401;
    out = r.tick(ControlAction::SelectReference,ref);
    CHECK(out.reply == ControlReply::InvalidReference && out.armed && out.integral_nm[0] > 0.002);
    ref = r.reference(OperatingMode::Attitude);
    out = r.tick(ControlAction::SelectReference,ref);
    CHECK(!out.armed && out.selected_mode == OperatingMode::Attitude && out.snapshot.operating_mode == OperatingMode::Standby);
    out = r.tick(ControlAction::Arm); CHECK(out.armed && out.snapshot.operating_mode == OperatingMode::Attitude);
    check_status(out,"ATTITUDE");
    ref = r.reference(OperatingMode::BodyRate); r.tick(ControlAction::SelectReference,ref);
    out = r.tick(ControlAction::Arm);
    CHECK(out.armed && out.snapshot.operating_mode == OperatingMode::BodyRate && out.applied.motor_torque_nm[2] < 0);
    check_status(out,"BODY_RATE");
    out = r.tick(ControlAction::Disarm); CHECK(!out.armed && out.stop == ControlStop::OperatorDisarm);
    out = r.tick(ControlAction::Arm); CHECK(!out.armed); // disarm clears the old goal
    Run zero; auto goal = zero.reference(); goal.wheel_rad_s = {};
    zero.tick(ControlAction::SelectReference,goal); out = zero.tick(ControlAction::Arm);
    CHECK(out.armed && out.request.enabled && (out.applied.motor_torque_nm == std::array<double,3>{}));
}
void lease_and_fault_recovery() {
    Run r; auto ref = r.reference();
    r.tick(ControlAction::SelectReference,ref); r.tick(ControlAction::Arm);
    while (r.now <= 100000) CHECK(r.tick().armed); // equality usable
    ref = r.reference(); auto out = r.tick(ControlAction::SelectReference,ref);
    CHECK(!out.armed && out.fault_latched && out.stop == ControlStop::ReferenceExpired);
    CHECK(out.reply == ControlReply::FaultLatched && !out.request.enabled);
    out = r.tick(ControlAction::ClearFault); CHECK(!out.fault_latched && !out.armed);
    CHECK(!r.tick(ControlAction::Arm).armed);
    ref = r.reference(); r.tick(ControlAction::SelectReference,ref);
    CHECK(r.tick(ControlAction::Arm).armed);
    auto in = frame(r.now); in.motor.fault_mask = 1;
    out = r.app.step(in,r.now,10000,1); r.now += 10000;
    CHECK(!out.armed && out.stop == ControlStop::DriverFault && out.fault_latched);
    in = frame(r.now); in.motor.fault_mask = 1;
    out = r.app.step(in,r.now,10000,1,ControlAction::ClearFault); r.now += 10000;
    CHECK(out.reply == ControlReply::Denied && out.fault_latched);
    CHECK(r.tick().fault_latched); // healthy readings alone cannot restart
    out = r.tick(ControlAction::ClearFault); CHECK(!out.fault_latched && !out.armed);
    ref = r.reference(); ref.sequence = 0;
    CHECK(r.tick(ControlAction::SelectReference,ref).reply == ControlReply::OldSequence);
}
void data_guards() {
    // Each corrupted feedback case must stop an already armed application.
    for (int variant = 0; variant < 12; ++variant) {
        Run r; auto ref = r.reference(OperatingMode::Attitude);
        r.tick(ControlAction::SelectReference,ref); r.tick(ControlAction::Arm); r.tick();
        auto in = frame(r.now);
        if (variant == 0) in.attitude.meta.validity = SampleValidity::Unavailable;
        if (variant == 1) in.attitude.meta.source = DataSource::Hardware;
        if (variant == 2) in.attitude.meta.epoch = 1;
        if (variant == 3) in.attitude.meta.timestamp_us = r.now + 1;
        if (variant == 4) in.attitude.body_to_world = {};
        if (variant == 5) in.motor.speeds.meta.clock_domain = ClockDomain::Monotonic;
        if (variant == 6) in.motor.faults_known = false;
        if (variant == 7) in.motor.speeds.relative_rad_s[0] = std::numeric_limits<double>::infinity();
        if (variant == 8) in.attitude.meta.timestamp_us = r.now - 20001;
        if (variant == 9) in.motor.speeds.meta.timestamp_us = r.now - 20001;
        if (variant == 10) in.attitude.meta.source = static_cast<DataSource>(255);
        if (variant == 11) in.motor.speeds.meta.clock_domain = static_cast<ClockDomain>(255);
        const auto out = r.app.step(in,r.now,10000,2);
        CHECK(!out.armed && out.fault_latched && out.snapshot.operating_mode == OperatingMode::Standby);
        CHECK(!out.request.enabled && (out.request.motor_torque_nm == std::array<double,3>{}));
    }
    // Wheel mode deliberately does not depend on attitude availability.
    Run r; r.tick(ControlAction::SelectReference,r.reference());
    auto in = frame(r.now); in.attitude = {};
    CHECK(r.app.step(in,r.now,10000,2,ControlAction::Arm).armed);
    // Reference replay/future/epoch/source/shape cannot renew the old lease.
    for (int variant = 0; variant < 5; ++variant) {
        Run v; v.tick(ControlAction::SelectReference,v.reference()); v.tick(ControlAction::Arm);
        auto ref = v.reference();
        if (variant == 0) ref.sequence = 0;
        if (variant == 1) ++ref.meta.timestamp_us;
        if (variant == 2) ++ref.meta.epoch;
        if (variant == 3) ref.meta.source = DataSource::Hardware;
        if (variant == 4) ref.wheel_rad_s[0] = std::numeric_limits<double>::quiet_NaN();
        CHECK(v.tick(ControlAction::SelectReference,ref).armed);
        while (v.now <= 100000) v.tick();
        CHECK(v.tick().stop == ControlStop::ReferenceExpired);
    }
}
void time_and_hardware() {
    Run r; r.tick(ControlAction::SelectReference,r.reference()); r.tick(ControlAction::Arm);
    auto out = r.app.step(frame(r.now),r.now+1,10000,0);
    CHECK(out.stop == ControlStop::Timing && out.fault_latched && !out.armed);
    CHECK(r.tick(ControlAction::ClearFault).fault_latched);
    CHECK(!r.app.reset(0) && r.app.reset(1));
    out = r.app.step(frame(0,1),0,10000,0);
    CHECK(!out.armed && !out.fault_latched);
    ControlApplication invalid(ControlApplicationConfig{});
    CHECK(invalid.step(frame(0),0,10000,0,ControlAction::Arm).stop == ControlStop::InvalidConfig);
    auto c = config(); c.actuator.source = DataSource::Hardware;
    ControlApplication physical(c); auto ref = Run{}.reference(); ref.meta.source = DataSource::Hardware;
    CHECK(physical.step(frame(0,0,DataSource::Hardware),0,10000,0,ControlAction::SelectReference,ref).reply == ControlReply::Accepted);
    out = physical.step(frame(10000,0,DataSource::Hardware),10000,10000,0,ControlAction::Arm);
    CHECK(!out.armed && out.stop == ControlStop::HardwareDisabled);
    ControlApplication overflow(config());
    CHECK(overflow.step(frame(UINT64_MAX),UINT64_MAX,1,0).stop == ControlStop::Timing);
    for (const auto dt : {0ULL,20001ULL}) {
        ControlApplication bad_interval(config());
        CHECK(bad_interval.step(frame(0),0,dt,0).stop == ControlStop::Timing);
    }
    Run bad_action; bad_action.tick(ControlAction::SelectReference,bad_action.reference()); bad_action.tick(ControlAction::Arm);
    CHECK(bad_action.tick(static_cast<ControlAction>(255)).stop == ControlStop::ControllerRejected);
}
} // namespace
int main() { modes_and_references(); lease_and_fault_recovery(); data_guards(); time_and_hardware(); return failures ? 1 : 0; }
