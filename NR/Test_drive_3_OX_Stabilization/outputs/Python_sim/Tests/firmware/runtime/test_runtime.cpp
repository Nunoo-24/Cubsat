#include "adcs_runtime/connection.hpp"
#include "adcs_runtime/can_bus_profile.hpp"
#include "adcs_runtime/motor_poll.hpp"
#include "adcs_runtime/observation.hpp"
#include "motor_transport/moteus_diagnostic.hpp"
#include <cstdio>
#include <cstring>
#include <deque>
#include <string>
#include <vector>
namespace {
int failures=0;
#define CHECK(x) do{if(!(x)){std::fprintf(stderr,"line %d: %s\n",__LINE__,#x);++failures;}}while(false)
constexpr const char* request="{\"version\":1,\"seq\":7,\"msg_id\":\"GET_STATUS\",\"t_ms\":0,\"data\":{}}\n";
struct FakeBus {
    std::deque<motor_transport::Frame> rx;
    std::vector<std::uint32_t> sent_ids;
    unsigned sent=0,fail_at=0,rx_successes=0,rx_error_after=0;
    bool rx_error=false,rx_overflow=false,queries_only=true;
    static motor_transport::BusResult send(void* p,const motor_transport::Frame& f){
        auto& b=*static_cast<FakeBus*>(p);++b.sent;
        b.sent_ids.push_back(f.id);
        b.queries_only=b.queries_only&&f.size==16&&f.data[0]==0x11&&f.data[2]==0x1d&&
            f.data[4]==0x11&&f.data[6]==0x1e&&f.data[7]==3&&f.data[8]==0x1e&&
            f.data[9]==0x0d&&f.data[10]==0x1d&&f.data[11]==0x0a&&
            f.data[12]==0x19&&f.data[13]==0x81&&f.data[14]==2;
        return b.fail_at==b.sent?motor_transport::BusResult::Busy:motor_transport::BusResult::Ok;
    }
    static motor_transport::BusResult receive(void* p,motor_transport::Frame& f){
        auto& b=*static_cast<FakeBus*>(p);
        if(b.rx_error&&(!b.rx_error_after||b.rx_successes>=b.rx_error_after))
            return b.rx_overflow?motor_transport::BusResult::Overflow:motor_transport::BusResult::IoError;
        if(b.rx.empty())return motor_transport::BusResult::Empty;
        f=b.rx.front();b.rx.pop_front();++b.rx_successes;return motor_transport::BusResult::Ok;
    }
    adcs_runtime::MotorBus ops(){return {this,send,receive};}
};
struct FakeConfigBus {
    std::deque<motor_transport::Frame> rx;
    bool saw_allowed_get=false, saw_mode_command=false;
    bool blank_response=false;
    unsigned polls=0;
    static motor_transport::BusResult send(void* p,const motor_transport::Frame& frame) {
        auto& self=*static_cast<FakeConfigBus*>(p);
        if(frame.data[0]==motor_transport::kDiagnosticClientToServer) {
            constexpr char expected[]="conf get servo.max_velocity\n";
            self.saw_allowed_get=frame.data[2]==sizeof(expected)-1 &&
                std::memcmp(&frame.data[3],expected,sizeof(expected)-1)==0;
        } else if(frame.data[0]==motor_transport::kDiagnosticClientPollServer) {
            ++self.polls;
            motor_transport::Frame response;response.id=0x0100;response.fd=true;
            response.extended=true;response.size=8;
            if (self.blank_response) {
                constexpr std::uint8_t bytes[]{0x41,1,2,'\r','\n'};
                std::memcpy(response.data.data(),bytes,sizeof(bytes));
            } else {
                constexpr std::uint8_t bytes[]{0x41,1,5,'4','2','.','0','\n'};
                std::memcpy(response.data.data(),bytes,sizeof(bytes));
            }
            self.rx.push_back(response);
        } else self.saw_mode_command=true;
        return motor_transport::BusResult::Ok;
    }
    static motor_transport::BusResult receive(void* p,motor_transport::Frame& frame) {
        auto& self=*static_cast<FakeConfigBus*>(p);
        if(self.rx.empty())return motor_transport::BusResult::Empty;
        frame=self.rx.front();self.rx.pop_front();return motor_transport::BusResult::Ok;
    }
    adcs_runtime::MotorBus ops(){return {this,send,receive};}
};
struct FakeClock { std::uint64_t now=0; };
std::uint64_t fake_now(void* p){return static_cast<FakeClock*>(p)->now;}
void fake_wait_1ms(void* p){static_cast<FakeClock*>(p)->now+=1000;}
motor_transport::Frame reply(unsigned node,unsigned host=0){
    motor_transport::Frame frame;frame.id=(node<<8)|host;frame.size=12;
    const unsigned char bytes[]={0x21,0,0,0x2d,2,0,0,0,0x40,0x21,0x0f,0};
    std::memcpy(frame.data.data(),bytes,12);return frame;
}
adcs::RawImuReading imu(void*,std::uint64_t t){return {t,adcs::RawReadStatus::Ok,{}, {0,0,9.80665}};}
adcs::RawMagReading mag(void*,std::uint64_t t){return {t,adcs::RawReadStatus::Ok,{25e-6,0,-40e-6}};}
struct FakeSensorTimingClock { std::uint64_t now=0; };
std::uint64_t sensor_timing_now(void* p){return static_cast<FakeSensorTimingClock*>(p)->now;}
adcs::RawImuReading timed_imu(void* p,std::uint64_t t){
    static_cast<FakeSensorTimingClock*>(p)->now+=60;return imu(nullptr,t);
}
adcs::RawMagReading timed_mag(void* p,std::uint64_t t){
    static_cast<FakeSensorTimingClock*>(p)->now+=40;return mag(nullptr,t);
}
struct FakeBattery { double pin_mV=0.0; };
adcs::BatteryReading battery(void* context,std::uint64_t t){
    return {t,true,static_cast<FakeBattery*>(context)->pin_mV};
}
struct FakeMotorCommand { int starts=0,aborts=0,link_losses=0; adcs_tmtc::MotorCheckStatus current; };
bool fake_motor_start(void* p,std::uint8_t power,adcs_tmtc::MotorCheckStatus& status,
                      adcs_tmtc::CommandReject& reject){
    auto& f=*static_cast<FakeMotorCommand*>(p);++f.starts;
    f.current={adcs_tmtc::MotorCheckWireState::Running,1,power,"fake wheel 1"};
    status=f.current;reject=adcs_tmtc::CommandReject::None;return true;
}
bool fake_motor_abort(void* p,adcs_tmtc::MotorCheckStatus& status,
                      adcs_tmtc::CommandReject& reject){
    auto& f=*static_cast<FakeMotorCommand*>(p);++f.aborts;
    f.current={adcs_tmtc::MotorCheckWireState::Aborted,0,0,"fake aborted"};
    status=f.current;reject=adcs_tmtc::CommandReject::None;return true;
}
bool fake_motor_status(void* p,adcs_tmtc::MotorCheckStatus& status){
    status=static_cast<FakeMotorCommand*>(p)->current;return true;
}
void fake_motor_link_lost(void* p){
    auto& f=*static_cast<FakeMotorCommand*>(p);++f.link_losses;
    f.current={adcs_tmtc::MotorCheckWireState::Aborted,0,0,"fake link-loss stop"};
}
struct FakeStabilization { int starts=0,stops=0,link_losses=0; adcs::StabilizationStatus current; };
bool fake_stabilization_submit(void* p,const adcs::StabilizationRequest& request,
                               adcs::StabilizationStatus& status,
                               adcs_tmtc::CommandReject& reject){
    auto& f=*static_cast<FakeStabilization*>(p);
    status={}; status.accepted=true;
    if(request.intent==adcs::StabilizationIntent::Start){
        ++f.starts; status.state=adcs::StabilizationExecutionState::Running;
        status.intent=request.intent; status.face=request.face; status.origin_axis=request.origin_axis;
        std::memcpy(status.pid_preset,request.pid_preset,sizeof(status.pid_preset));
        status.detail="fake running";
    } else {
        ++f.stops; status.state=adcs::StabilizationExecutionState::Stopped;
        status.intent=adcs::StabilizationIntent::Stop; status.detail="fake stopped";
    }
    f.current=status; status=f.current; reject=adcs_tmtc::CommandReject::None; return true;
}
bool fake_stabilization_status(void* p,adcs::StabilizationStatus& status){
    status=static_cast<FakeStabilization*>(p)->current; return true;
}
void fake_stabilization_link_lost(void* p){
    auto& f=*static_cast<FakeStabilization*>(p); ++f.link_losses;
}
}
int main(){
    using namespace adcs_runtime;
    MCP251XFD_Config common_can{};
    std::array<MCP251XFD_Config,3> bus_overrides{};
    std::array<bool,3> bus_override_enabled{{false,false,false}};
    bus_override_enabled[1]=true;
    CHECK(select_can_bus_configuration(common_can,bus_overrides,bus_override_enabled,0)==&common_can);
    CHECK(select_can_bus_configuration(common_can,bus_overrides,bus_override_enabled,1)==&bus_overrides[1]);
    CHECK(select_can_bus_configuration(common_can,bus_overrides,bus_override_enabled,2)==&common_can);
    CHECK(select_can_bus_configuration(common_can,bus_overrides,bus_override_enabled,3)==nullptr);
    adcs::TelemetrySnapshot snapshot;
    Connection connection({100,200,0});connection.connect(0);
    connection.receive(request,10,snapshot,0);CHECK(connection.pending()==0);
    connection.receive(request+10,std::strlen(request)-10,snapshot,99);CHECK(connection.pending()>0);
    const std::string expected(connection.output(),connection.pending());
    CHECK(expected.find("ACK")<expected.find("SYSTEM_STATUS"));CHECK(connection.next_sequence()==2);
    std::string delivered;
    while(connection.pending()){const auto n=std::min<std::size_t>(7,connection.pending());delivered.append(connection.output(),n);connection.consume(n);}
    CHECK(delivered==expected);
    const std::string prefix=std::string(request)+"{}\n"+request;
    connection.receive(prefix.data(),prefix.size(),snapshot,100);
    CHECK(connection.closing()&&connection.next_sequence()==4);
    connection.consume(connection.pending());CHECK(!connection.active());
    connection.connect(200);CHECK(connection.next_sequence()==4);
    connection.receive("{",1,snapshot,200);connection.receive(" ",1,snapshot,299);
    connection.poll(snapshot,{},300);CHECK(!connection.active()&&connection.reason()==DisconnectReason::PartialTimeout);
    connection.connect(400);connection.receive(request,std::strlen(request),snapshot,400);
    connection.consume(1);connection.poll(snapshot,{},600);CHECK(connection.reason()==DisconnectReason::OutputTimeout);
    connection.connect(700);connection.poll(snapshot,{},699);CHECK(connection.reason()==DisconnectReason::Clock);
    connection.connect(800);connection.receive(request,std::strlen(request),snapshot,800);
    connection.finish_input();CHECK(connection.closing());connection.consume(connection.pending());CHECK(!connection.active());
    connection.connect(900);
    for(unsigned i=0;i<100&&connection.active()&&!connection.closing();++i)connection.receive(request,std::strlen(request),snapshot,900);
    CHECK(connection.closing()&&connection.reason()==DisconnectReason::OutputOverflow&&connection.pending()<=Connection::kOutputCapacity);
    Connection publish({100,200,10});publish.connect(0);publish.poll(snapshot,{},10);CHECK(publish.pending()>0);
    CHECK(std::string(publish.output(),publish.pending()).find("LINK_STATUS")!=std::string::npos);
    publish.consume(publish.pending());
    snapshot.attitude.meta={20,adcs::ClockDomain::Monotonic,adcs::DataSource::Hardware,adcs::SampleValidity::Valid,0};
    snapshot.attitude.body_to_world=adcs::Quaternion::identity();snapshot.wheels.meta=snapshot.attitude.meta;
    publish.poll(snapshot,{20,adcs::ClockDomain::Monotonic,0,0},20);CHECK(publish.next_sequence()==5);
    publish.consume(publish.pending());publish.poll(snapshot,{30,adcs::ClockDomain::Monotonic,0,0},30);CHECK(publish.pending()==0);
    // The same connection/session layer used by USB can inject a verified
    // handler, advertise its limit, accept a bounded command and abort on loss.
    FakeMotorCommand fake_motor;
    adcs_tmtc::MotorCheckHandler motor_handler{&fake_motor,10,fake_motor_start,fake_motor_abort,
                                                fake_motor_status,fake_motor_link_lost};
    Connection motor_connection({100000,200000,100000},motor_handler);
    motor_connection.connect(0);
    const char caps[]="{\"version\":1,\"seq\":1,\"msg_id\":\"GET_CAPABILITIES\",\"t_ms\":0,\"data\":{}}\n";
    motor_connection.receive(caps,sizeof(caps)-1,snapshot,0);
    std::string motor_wire(motor_connection.output(),motor_connection.pending());
    CHECK(motor_wire.find("MOTOR_CHECK_START")!=std::string::npos&&motor_wire.find("[1,10]")!=std::string::npos);
    motor_connection.consume(motor_connection.pending());
    const char start[]="{\"version\":1,\"seq\":2,\"msg_id\":\"MOTOR_CHECK_START\",\"t_ms\":0,\"data\":{\"power_percent\":10}}\n";
    motor_connection.receive(start,sizeof(start)-1,snapshot,1);
    motor_wire.assign(motor_connection.output(),motor_connection.pending());
    CHECK(fake_motor.starts==1&&motor_wire.find("\"accepted\":true")!=std::string::npos);
    CHECK(motor_wire.find("\"state\":\"RUNNING\"")!=std::string::npos);
    motor_connection.consume(motor_connection.pending());
    motor_connection.poll(snapshot,{},100000);
    motor_wire.assign(motor_connection.output(),motor_connection.pending());
    CHECK(motor_wire.find("MOTOR_CHECK_STATUS")!=std::string::npos);
    motor_connection.disconnect(DisconnectReason::Peer);
    CHECK(fake_motor.link_losses==1&&fake_motor.current.state==adcs_tmtc::MotorCheckWireState::Aborted);
    FakeStabilization fake_stabilization;
    adcs_tmtc::StabilizationHandler stabilization_handler{&fake_stabilization,
        fake_stabilization_submit,fake_stabilization_status,fake_stabilization_link_lost};
    Connection stabilization_connection({100000,200000,100000},{},{},{},stabilization_handler);
    stabilization_connection.connect(0);
    const char stabilization_caps[]="{\"version\":1,\"seq\":1,\"msg_id\":\"GET_CAPABILITIES\",\"t_ms\":0,\"data\":{}}\n";
    stabilization_connection.receive(stabilization_caps,sizeof(stabilization_caps)-1,snapshot,0);
    std::string stabilization_wire(stabilization_connection.output(),stabilization_connection.pending());
    CHECK(stabilization_wire.find("STABILIZATION_COMMAND")!=std::string::npos&&
          stabilization_wire.find("GET_STABILIZATION_STATUS")!=std::string::npos);
    stabilization_connection.consume(stabilization_connection.pending());
    const char stabilization_start[]="{\"version\":1,\"seq\":2,\"msg_id\":\"STABILIZATION_COMMAND\",\"t_ms\":0,\"data\":{\"intent\":\"START\",\"face\":\"+Z\",\"origin_axis\":\"+OX\",\"pid_preset\":\"Low power\"}}\n";
    stabilization_connection.receive(stabilization_start,sizeof(stabilization_start)-1,snapshot,1);
    stabilization_wire.assign(stabilization_connection.output(),stabilization_connection.pending());
    CHECK(fake_stabilization.starts==1&&stabilization_wire.find("\"accepted\":true")!=std::string::npos&&
          stabilization_wire.find("\"state\":\"RUNNING\"")!=std::string::npos);
    stabilization_connection.consume(stabilization_connection.pending());
    stabilization_connection.disconnect(DisconnectReason::Peer);
    CHECK(fake_stabilization.link_losses==1);
    Periodic periodic(10);CHECK(periodic.begin(100));periodic.finish(103);CHECK(!periodic.begin(109));
    CHECK(periodic.begin(135));periodic.finish(147);CHECK(periodic.stats().skipped==2&&periodic.stats().max_lateness_us==25);
    CHECK(periodic.stats().max_duration_us==12&&periodic.stats().overruns==1);
    CHECK(!periodic.begin(146)&&periodic.stats().clock_fault);
    Periodic overflow(10);CHECK(!overflow.begin(UINT64_MAX)&&overflow.stats().clock_fault);
    FakeBus bus;MotorPollConfig cfg;cfg.feedback.nodes={1,2,3};cfg.feedback.radians_per_turn={1,-1,2};
    cfg.feedback.reply_timeout_us=10;cfg.period_us=20;MotorPoller motor(cfg,bus.ops());
    bus.rx.push_back(reply(1));motor.poll(0);motor.poll(9);CHECK(bus.sent==0);
    motor.poll(10);CHECK(bus.sent==3&&motor.state()==MotorPollState::Waiting);
    for(unsigned i=1;i<=3;++i){bus.rx.push_back(reply(i));}
    motor.poll(11);
    CHECK(motor.feedback(11).faults_known&&motor.feedback(11).speeds.relative_rad_s[1]==-2);

    FakeConfigBus config_bus;auto config_ops=config_bus.ops();
    auto config_cfg=cfg;config_cfg.feedback.nodes={1,2,3};
    config_cfg.feedback.buses={0,0,0};
    const std::array<MotorBus,3> config_buses={config_ops,MotorBus{},MotorBus{}};
    MotorPoller config_poller(config_cfg,config_buses);FakeClock config_clock{100};
    char config_value[32]{};
    CHECK(config_poller.read_controller_config(true,0,"servo.max_velocity",config_value,
        sizeof(config_value),10000,&config_clock,fake_now,fake_wait_1ms));
    CHECK(config_bus.saw_allowed_get&&!config_bus.saw_mode_command&&config_bus.polls==1);
    CHECK(std::strcmp(config_value,"42.0\n")==0&&config_poller.state()==MotorPollState::Draining);
    CHECK(config_poller.feedback(12).diagnostics.meta.epoch==0);
    config_bus.blank_response=true;
    CHECK(!config_poller.read_controller_config(true,0,"servo.max_velocity",config_value,
        sizeof(config_value),10000,&config_clock,fake_now,fake_wait_1ms));
    CHECK(config_poller.state()==MotorPollState::Draining&&config_bus.polls==2&&
          config_poller.feedback(12).diagnostics.meta.epoch==0);
    config_bus.blank_response=false;
    const auto prior_polls=config_bus.polls;
    CHECK(!config_poller.read_controller_config(true,0,"conf set servo.max_velocity 10",config_value,
        sizeof(config_value),10000,&config_clock,fake_now,fake_wait_1ms));
    CHECK(config_bus.polls==prior_polls&&!config_bus.saw_mode_command);
    CHECK(!config_poller.read_controller_config(false,0,"servo.max_velocity",config_value,
        sizeof(config_value),10000,&config_clock,fake_now,fake_wait_1ms));
    CHECK(config_bus.polls==prior_polls);
    motor.poll(30);CHECK(bus.sent==6);motor.poll(41);CHECK(motor.fault()==MotorPollFault::Timeout);
    CHECK(!motor.feedback(41).faults_known&&motor.feedback(41).speeds.meta.validity==adcs::SampleValidity::Invalid);
    // Opt-in timeout recovery is limited to read-only diagnostics. It retries
    // only the missing controller slots, preserving independently received
    // wheel samples while the missed slot is recovered.
    FakeBus retry_bus;auto retry_cfg=cfg;retry_cfg.timeout_retry_delay_us=30;
    retry_cfg.feedback.freshness_timeout_us=40; // explicit test window: X is stale at t=52
    MotorPoller retrying(retry_cfg,retry_bus.ops());
    retrying.poll(0);retrying.poll(10);
    CHECK(retrying.state()==MotorPollState::Waiting&&retry_bus.sent==3);
    CHECK(retrying.feedback(10).diagnostics.poller_calls==2&&
          retrying.feedback(10).diagnostics.poll_query_attempts[0]==1&&
          retrying.feedback(10).diagnostics.poll_queries_sent[2]==1);
    retry_bus.rx.push_back(reply(1));retrying.poll(11);
    auto partial=retrying.feedback(11);
    CHECK(partial.speeds.sample_valid[0]&&!partial.speeds.sample_valid[1]&&
          !partial.speeds.sample_valid[2]&&!partial.faults_known);
    CHECK(partial.diagnostics.poll_reply_latency_count[0]==1&&
          partial.diagnostics.poll_reply_latency_sum_us[0]==1&&
          partial.diagnostics.poll_reply_latency_min_us[0]==1&&
          partial.diagnostics.poll_reply_latency_max_us[0]==1&&
          partial.diagnostics.poll_reply_latency_last_us[0]==1);
    CHECK(partial.diagnostics.poll_reply_latency_count[1]==0&&
          partial.diagnostics.poll_reply_latency_sum_us[1]==0);
    retrying.poll(21);
    CHECK(retrying.state()==MotorPollState::Draining&&retrying.fault()==MotorPollFault::Timeout);
    CHECK(retrying.feedback(21).diagnostics.poller_fault==
          static_cast<std::uint8_t>(MotorPollFault::Timeout));
    partial=retrying.feedback(21);
    CHECK(partial.speeds.sample_valid[0]&&!partial.speeds.sample_valid[1]&&
          partial.speeds.relative_rad_s[0]==2&&partial.speeds.meta.validity==adcs::SampleValidity::Unavailable);
    retrying.poll(31);CHECK(retrying.state()==MotorPollState::Idle&&retry_bus.sent==3);
    retrying.poll(50);CHECK(retry_bus.sent==3);
    retrying.poll(51);CHECK(retrying.state()==MotorPollState::Waiting&&retry_bus.sent==5);
    retry_bus.rx.push_back(reply(2));retry_bus.rx.push_back(reply(3));
    retrying.poll(52);
    CHECK(retrying.state()==MotorPollState::Idle&&retrying.fault()==MotorPollFault::None);
    partial=retrying.feedback(52);
    CHECK(partial.speeds.sample_valid[0]&&partial.speeds.sample_valid[1]&&
          partial.speeds.sample_valid[2]&&partial.speeds.meta.validity==adcs::SampleValidity::Invalid);
    CHECK(partial.diagnostics.poll_reply_latency_count[1]==1&&
          partial.diagnostics.poll_reply_latency_last_us[1]==1&&
          partial.diagnostics.poll_reply_latency_count[2]==1&&
          partial.diagnostics.poll_reply_latency_last_us[2]==1);
    retrying.poll(71);CHECK(retrying.state()==MotorPollState::Waiting&&retry_bus.sent==8);
    retry_bus.rx.push_back(reply(1));retry_bus.rx.push_back(reply(2));retry_bus.rx.push_back(reply(3));
    retrying.poll(72);
    CHECK(retrying.feedback(72).speeds.meta.validity==adcs::SampleValidity::Valid);
    CHECK(retrying.set_freshness_timeout_us(100));
    CHECK(retrying.feedback(113).speeds.meta.validity==adcs::SampleValidity::Valid);
    CHECK(!retrying.set_freshness_timeout_us(0));
    CHECK(retry_bus.queries_only);
    retry_bus.rx_error=true;retrying.poll(100);
    CHECK(retrying.state()==MotorPollState::Draining&&retrying.fault()==MotorPollFault::Bus);
    CHECK(retrying.feedback(100).diagnostics.poll_bus_receive_errors[0]==1);
    retrying.poll(110);CHECK(retrying.state()==MotorPollState::Draining&&retry_bus.sent==8);
    retry_bus.rx_error=false;retrying.poll(120);
    CHECK(retrying.state()==MotorPollState::Idle&&retry_bus.sent==8);
    retrying.poll(140);CHECK(retrying.state()==MotorPollState::Waiting&&retry_bus.sent==11);
    retry_bus.rx.push_back(reply(1));retry_bus.rx.push_back(reply(2));retry_bus.rx.push_back(reply(3));
    retrying.poll(141);
    CHECK(retrying.state()==MotorPollState::Idle&&retrying.fault()==MotorPollFault::None);
    CHECK(retrying.feedback(141).speeds.meta.validity==adcs::SampleValidity::Valid);
    CHECK(retry_bus.queries_only);
    // A receive failure after X has replied retries only the still-missing Y/Z
    // queries; a single bus error must not create another request for X.
    FakeBus selective_bus;auto selective_config=cfg;selective_config.timeout_retry_delay_us=20;
    MotorPoller selective(selective_config,selective_bus.ops());
    selective.poll(0);selective.poll(10);
    selective_bus.rx.push_back(reply(1));selective_bus.rx_error=true;
    selective_bus.rx_error_after=1;selective.poll(11);
    CHECK(selective.state()==MotorPollState::Draining);
    CHECK(selective.feedback(11).diagnostics.poll_replies_accepted[0]==1);
    selective_bus.rx_error=false;selective.poll(32);
    CHECK(selective.state()==MotorPollState::Waiting&&selective_bus.sent==5);
    const auto selective_stats=selective.feedback(32).diagnostics;
    CHECK(selective_stats.poll_queries_sent[0]==1&&selective_stats.poll_queries_sent[1]==2&&
          selective_stats.poll_queries_sent[2]==2);
    selective_bus.rx_error=true;selective_bus.rx_overflow=true;
    selective.poll(33);
    CHECK(selective.feedback(33).diagnostics.poll_bus_rx_overflows[0]==1);
    // A repeatedly silent independent bus must not stall normal polling on
    // healthy buses. X/Y receive their next cycle while Z is still draining
    // and waiting for its retry window.
    FakeBus fair_buses[3];
    auto fair_config=cfg;fair_config.feedback.nodes={1,1,1};
    fair_config.feedback.buses={0,1,2};fair_config.timeout_retry_delay_us=10;
    const std::array<MotorBus,3> fair_owners={fair_buses[0].ops(),fair_buses[1].ops(),
                                               fair_buses[2].ops()};
    MotorPoller fair(fair_config,fair_owners);
    fair.poll(0);fair.poll(10);
    CHECK(fair_buses[0].sent==1&&fair_buses[1].sent==1&&fair_buses[2].sent==1);
    fair_buses[0].rx.push_back(reply(1));fair_buses[1].rx.push_back(reply(1));
    fair.poll(11);
    CHECK(fair.feedback(11).diagnostics.poll_replies_accepted[0]==1&&
          fair.feedback(11).diagnostics.poll_replies_accepted[1]==1&&
          fair.feedback(11).diagnostics.poll_replies_accepted[2]==0);
    fair.poll(21); // Z times out; only bus 2 enters drain/retry.
    fair.poll(30); // Healthy buses issue their next regular queries.
    CHECK(fair_buses[0].sent==2&&fair_buses[1].sent==2&&fair_buses[2].sent==1);
    fair_buses[0].rx.push_back(reply(1));fair_buses[1].rx.push_back(reply(1));
    fair.poll(31);
    const auto fair_feedback=fair.feedback(31);
    CHECK(fair_feedback.diagnostics.poll_replies_accepted[0]==2&&
          fair_feedback.diagnostics.poll_replies_accepted[1]==2&&
          fair_feedback.diagnostics.poll_replies_accepted[2]==0);
    CHECK(fair_feedback.speeds.sample_valid[0]&&fair_feedback.speeds.sample_valid[1]&&
          !fair_feedback.speeds.sample_valid[2]);
    CHECK(!motor.reset(0)&&motor.reset(1));bus.fail_at=bus.sent+2;motor.poll(50);motor.poll(60);
    CHECK(motor.fault()==MotorPollFault::Busy&&bus.sent==8&&bus.queries_only);
    CHECK(motor.reset(2));bus.rx_error=true;motor.poll(70);CHECK(motor.fault()==MotorPollFault::Bus);
    CHECK(motor.reset(3));bus.rx_error=false;motor.poll(100);motor.poll(99);CHECK(motor.fault()==MotorPollFault::Clock);
    CHECK(motor.reset(4));motor.poll(200);motor.poll(210);auto bad=reply(1);bad.size=1;bus.rx.push_back(bad);motor.poll(211);
    CHECK(motor.fault()==MotorPollFault::Reply);
    // Three physically distinct bus owners may reuse the same node ID.
    // Only a reply on the expected bus can supply that wheel's feedback.
    FakeBus buses[3];
    auto separate=cfg;separate.feedback.nodes={1,1,1};separate.feedback.buses={0,1,2};
    CHECK(MotorPoller(separate,buses[0].ops()).state()==MotorPollState::Unconfigured);
    const std::array<MotorBus,3> owners={buses[0].ops(),buses[1].ops(),buses[2].ops()};
    const std::array<MotorBus,3> aliased={buses[0].ops(),buses[0].ops(),buses[2].ops()};
    CHECK(MotorPoller(separate,aliased).state()==MotorPollState::Unconfigured);
    MotorPoller independent(separate,owners);
    independent.poll(0);independent.poll(10);
    CHECK(independent.state()==MotorPollState::Waiting);
    CHECK(buses[0].sent==1&&buses[1].sent==1&&buses[2].sent==1);
    CHECK(buses[0].sent_ids==std::vector<std::uint32_t>{0x8001});
    CHECK(buses[1].sent_ids==std::vector<std::uint32_t>{0x8001});
    CHECK(buses[2].sent_ids==std::vector<std::uint32_t>{0x8001});
    buses[0].rx.push_back(reply(1));buses[0].rx.push_back(reply(1));
    independent.poll(11);
    CHECK(independent.feedback(11).speeds.meta.validity==adcs::SampleValidity::Unavailable);
    buses[1].rx.push_back(reply(1));buses[2].rx.push_back(reply(1));
    independent.poll(12);
    const auto triad=independent.feedback(12);
    CHECK(triad.faults_known&&triad.speeds.meta.timestamp_us==11);
    CHECK(triad.speeds.relative_rad_s[0]==2&&triad.speeds.relative_rad_s[1]==-2&&triad.speeds.relative_rad_s[2]==4);
    // Supplied one-MCP topology: three unique wheel nodes share CAN bus 0.
    // These node IDs are test fixtures only; physical discovery is outstanding.
    FakeBus shared_bus;
    auto shared_config=cfg;
    shared_config.feedback.nodes={1,2,3};
    shared_config.feedback.buses={0,0,0};
    const std::array<MotorBus,3> shared_owner={shared_bus.ops(),MotorBus{},MotorBus{}};
    MotorPoller shared_poller(shared_config,shared_owner);
    CHECK(shared_poller.state()==MotorPollState::Draining);
    shared_poller.poll(0);shared_poller.poll(10);
    CHECK(shared_poller.state()==MotorPollState::Waiting&&shared_bus.sent==3);
    CHECK(shared_bus.sent_ids==std::vector<std::uint32_t>({0x8001,0x8002,0x8003}));
    shared_bus.rx.push_back(reply(3));shared_bus.rx.push_back(reply(1));shared_bus.rx.push_back(reply(2));
    shared_poller.poll(11);
    const auto shared_feedback=shared_poller.feedback(11);
    CHECK(shared_feedback.faults_known&&shared_feedback.speeds.meta.validity==adcs::SampleValidity::Valid);
    CHECK(shared_feedback.speeds.relative_rad_s[0]==2&&shared_feedback.speeds.relative_rad_s[1]==-2&&
          shared_feedback.speeds.relative_rad_s[2]==4);
    // Nontrivial mapping verifies that C8's MotorBus array index selects the
    // right owner for each wheel, in both directions.
    FakeBus routed[3];
    auto routed_config=cfg;routed_config.feedback.host=7;
    routed_config.feedback.nodes={4,5,6};routed_config.feedback.buses={2,0,1};
    const std::array<MotorBus,3> routed_owners={routed[0].ops(),routed[1].ops(),routed[2].ops()};
    MotorPoller routed_motor(routed_config,routed_owners);
    routed_motor.poll(0);routed_motor.poll(10);
    CHECK(routed[0].sent_ids==std::vector<std::uint32_t>{0x8705});
    CHECK(routed[1].sent_ids==std::vector<std::uint32_t>{0x8706});
    CHECK(routed[2].sent_ids==std::vector<std::uint32_t>{0x8704});
    routed[0].rx.push_back(reply(4,7));routed[1].rx.push_back(reply(5,7));
    routed[2].rx.push_back(reply(6,7));routed_motor.poll(11);
    CHECK(routed_motor.feedback(11).speeds.meta.validity==adcs::SampleValidity::Unavailable);
    routed[0].rx.push_back(reply(5,7));routed[1].rx.push_back(reply(6,7));
    routed[2].rx.push_back(reply(4,7));routed_motor.poll(12);
    CHECK(routed_motor.feedback(12).faults_known);
    independent.poll(30);buses[0].rx.push_back(reply(1));independent.poll(31);
    independent.poll(41);
    CHECK(independent.fault()==MotorPollFault::Timeout&&!independent.feedback(41).faults_known);
    CHECK(buses[0].queries_only&&buses[1].queries_only&&buses[2].queries_only);
    Observation empty({}, {}, 1000);CHECK(empty.poll(0));empty.finish(1);
    CHECK(empty.snapshot(1).attitude.meta.validity==adcs::SampleValidity::Unavailable);
    FakeSensorTimingClock sensor_clock{1000};
    Producers timed_producers;timed_producers.context=&sensor_clock;
    timed_producers.imu=timed_imu;timed_producers.mag=timed_mag;
    timed_producers.monotonic_now_us=sensor_timing_now;
    Observation timed_observation({},timed_producers,1000);
    CHECK(timed_observation.poll(1000));timed_observation.finish(1200);
    CHECK(timed_observation.poll(5000));timed_observation.finish(5100);
    const auto timing_snapshot=timed_observation.snapshot(5100);
    const auto& observation_timing=timing_snapshot.sensor_diagnostics.observation_timing;
    CHECK(observation_timing.period_us==1000&&observation_timing.starts==2&&
          observation_timing.skipped==3&&observation_timing.max_duration_us==200);
    CHECK(observation_timing.imu_read.calls==2&&observation_timing.imu_read.total_us==120&&
          observation_timing.imu_read.max_us==60);
    CHECK(observation_timing.magnetometer_read.calls==2&&
          observation_timing.magnetometer_read.total_us==80&&
          observation_timing.magnetometer_read.max_us==40);
    adcs::EstimationPipelineConfig pipeline;
    pipeline.imu.timing={adcs::DataSource::Simulated,adcs::ClockDomain::Simulation,3,10000,0};pipeline.mag.timing=pipeline.imu.timing;
    pipeline.imu_calibration=adcs::ImuCalibration::identity();pipeline.mag_calibration=adcs::MagCalibration::identity();
    pipeline.estimator=adcs::mpu6050_lis3mdl_starting_config(adcs::ClockDomain::Simulation,3);
    Observation observation(pipeline,{nullptr,imu,mag,nullptr},10000);CHECK(observation.estimator_configured());
    for(std::uint64_t t=0;t<=2100000;t+=10000){CHECK(observation.poll(t));observation.finish(t+1);}
    const auto state=observation.snapshot(2100001);
    CHECK(state.operating_mode==adcs::OperatingMode::Standby&&state.attitude.meta.source==adcs::DataSource::Simulated);
    CHECK(state.attitude.meta.validity==adcs::SampleValidity::Valid&&state.wheels.meta.validity==adcs::SampleValidity::Unavailable);
    CHECK(state.raw_imu.meta.validity==adcs::SampleValidity::Valid&&
          state.raw_imu.meta.source==adcs::DataSource::Simulated&&
          state.raw_imu.meta.timestamp_us==2100000);
    CHECK(state.raw_mag.meta.validity==adcs::SampleValidity::Valid&&
          state.raw_mag.meta.source==adcs::DataSource::Simulated);
    Connection estimated({1000,1000,1});estimated.connect(2100000);
    estimated.poll(state,{2100001,adcs::ClockDomain::Simulation,3,100},2100001);
    const std::string telemetry(estimated.output(),estimated.pending());
    CHECK(telemetry.find("ATTITUDE_DATA")!=std::string::npos && telemetry.find("ATTITUDE_3D_DATA")==std::string::npos);
    auto reconfigured=pipeline;
    reconfigured.imu.timing.epoch=4;reconfigured.mag.timing.epoch=4;
    reconfigured.estimator.epoch=4;
    CHECK(observation.reconfigure(reconfigured));
    auto reset_state=observation.snapshot(2100001);
    CHECK(reset_state.attitude.meta.validity==adcs::SampleValidity::Unavailable&&
          reset_state.raw_imu.meta.validity==adcs::SampleValidity::Unavailable&&
          reset_state.raw_mag.meta.validity==adcs::SampleValidity::Unavailable);
    CHECK(observation.poll(2110000));observation.finish(2110001);
    reset_state=observation.snapshot(2110001);
    CHECK(reset_state.raw_imu.meta.epoch==4&&reset_state.raw_mag.meta.epoch==4&&
          reset_state.attitude.meta.epoch==4);
    auto invalid_reconfiguration=reconfigured;
    invalid_reconfiguration.mag.timing.epoch=5;
    CHECK(!observation.reconfigure(invalid_reconfiguration));
    CHECK(observation.poll(2120000));observation.finish(2120001);
    CHECK(observation.snapshot(2120001).raw_imu.meta.epoch==4);
    CHECK(!observation.poll(1)&&observation.snapshot(1).attitude.meta.validity==adcs::SampleValidity::Invalid);
    FakeBattery battery_input{22.79*13.0/113.0*1000.0};
    adcs::BatteryConfig battery_config;
    battery_config.source=adcs::DataSource::Hardware;
    battery_config.clock_domain=adcs::ClockDomain::Monotonic;
    battery_config.filter_time_constant_s=0.01;
    Observation battery_observation({}, {&battery_input,nullptr,nullptr,nullptr,battery,battery_config},1000);
    for(std::uint64_t t=100'000;t<=1'200'000;t+=100'000){
        CHECK(battery_observation.poll(t));battery_observation.finish(t+1);
    }
    const auto warning_sample=battery_observation.snapshot(1'200'001).battery;
    CHECK(warning_sample.low_warning&&!warning_sample.critical_shutdown);
    CHECK(battery_observation.battery_motion_safe()); // 3.8 V warning is warning-only
    CHECK(battery_observation.take_low_battery_beep_request());
    CHECK(!battery_observation.take_critical_shutdown_request());
    battery_input.pin_mV=20.0*13.0/113.0*1000.0;
    for(std::uint64_t t=1'300'000;t<=1'600'000;t+=100'000){
        CHECK(battery_observation.poll(t));battery_observation.finish(t+1);
    }
    CHECK(!battery_observation.battery_motion_safe());
    CHECK(battery_observation.snapshot(1'600'001).battery.critical_shutdown);
    CHECK(battery_observation.take_critical_shutdown_request());
    CHECK(battery_observation.take_critical_shutdown_request()); // pending until all output paths accept STOP
    battery_observation.acknowledge_critical_shutdown();
    CHECK(!battery_observation.take_critical_shutdown_request());
    return failures?1:0;
}
