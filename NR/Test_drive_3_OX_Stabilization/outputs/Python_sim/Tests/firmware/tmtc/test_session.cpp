#include "adcs_tmtc/session.hpp"
#include "adcs/operating_mode.hpp"
#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>
#include <string>
#include <vector>

namespace {
int failures = 0;
#define REQUIRE(x) do { if (!(x)) { std::fprintf(stderr,"line %d: %s\n",__LINE__,#x); ++failures; } } while(false)
using namespace adcs_tmtc;
struct Capture {
    std::vector<std::string> lines;
    int fail_at = -1;
    static bool write(void* p, const char* s, std::size_t n) {
        auto& c = *static_cast<Capture*>(p);
        if (static_cast<int>(c.lines.size()) == c.fail_at) return false;
        c.lines.emplace_back(s,n); return true;
    }
    OutputSink sink() { return {write,this}; }
};
const std::string request = R"({"version":1,"seq":45,"msg_id":"GET_STATUS","t_ms":0,"data":{}})";
adcs::TelemetrySnapshot snapshot() {
    adcs::TelemetrySnapshot s;
    s.uptime_ms = 1234;
    s.attitude.meta = {1000,adcs::ClockDomain::Simulation,adcs::DataSource::Simulated,adcs::SampleValidity::Valid,2};
    s.attitude.body_to_world = {1,0,0,0}; s.attitude.body_rate_rad_s = {0.1,0.2,0.3};
    s.wheels.meta = s.attitude.meta; s.wheels.relative_rad_s = {4,5,6};
    return s;
}
const adcs::TimeContext ctx{1000,adcs::ClockDomain::Simulation,2,250000};
void framing() {
    Session session; Capture c; const auto s = snapshot();
    for (const char b : request) {
        REQUIRE(session.receive(&b,1,s,17,c.sink()).error == SessionError::None);
        REQUIRE(c.lines.empty());
    }
    REQUIRE(session.pending_bytes() == request.size());
    auto r = session.receive("\n",1,s,17,c.sink());
    REQUIRE(r.completed == 1 && r.error == SessionError::None && c.lines.size() == 2);
    REQUIRE(c.lines[0].find("\"accepted\":true") != std::string::npos);
    REQUIRE(c.lines[0].find("\"ref_seq\":45") != std::string::npos);
    REQUIRE(c.lines[1].find("\"uptime_ms\":1234") != std::string::npos);
    const auto multi = request + "\r\n" + request + "\n";
    REQUIRE(session.receive(multi.data(),multi.size(),s,18,c.sink()).completed == 2);
    REQUIRE(session.next_sequence() == 6);
    // A complete valid prefix is observable; no later frame is executed.
    const auto broken = request + "\n{}\n" + request + "\n";
    r = session.receive(broken.data(),broken.size(),s,18,c.sink());
    REQUIRE(r.completed == 1 && r.error == SessionError::InvalidMessage);
    REQUIRE(c.lines.size() == 8);
    REQUIRE(session.receive(multi.data(),multi.size(),s,18,c.sink()).completed == 0);
    session.reconnect();
    REQUIRE(session.next_sequence() == 8 && session.pending_bytes() == 0);
    REQUIRE(session.receive(multi.data(),multi.size(),s,18,c.sink()).completed == 2);
}
void boundaries() {
    const auto s = snapshot();
    for (int extra=0; extra<2; ++extra) {
        Session session; Capture c;
        auto line = request + std::string(kMaxMessageBytes-request.size()+extra,' ') + '\n';
        const auto r = session.receive(line.data(),line.size(),s,0,c.sink());
        REQUIRE(r.error == (extra ? SessionError::Oversized : SessionError::None));
        REQUIRE(c.lines.size() == (extra ? 0U : 2U));
    }
    Session exhausted(kMaxWireInteger); Capture c;
    const auto line=request+'\n';
    REQUIRE(exhausted.receive(line.data(),line.size(),s,0,c.sink()).error == SessionError::SequenceExhausted);
    REQUIRE(c.lines.empty()); // no half pair
    Session last(kMaxWireInteger-1);
    REQUIRE(last.receive(line.data(),line.size(),s,kMaxWireInteger,c.sink()).completed == 1);
    REQUIRE(last.next_sequence() == kMaxWireInteger+1);
    last.reconnect();
    REQUIRE(last.receive(line.data(),line.size(),s,0,c.sink()).error == SessionError::SequenceExhausted);
    Session bad; REQUIRE(bad.receive(nullptr,1,s,0,c.sink()).error == SessionError::InvalidInput);
    bad.reconnect(); REQUIRE(bad.receive(nullptr,0,s,0,c.sink()).error == SessionError::None);
    c.lines.clear(); c.fail_at=1;
    REQUIRE(bad.receive(line.data(),line.size(),s,0,c.sink()).error == SessionError::OutputFailed);
    REQUIRE(c.lines.size() == 1 && bad.next_sequence() == 1);
    bad.reconnect(); c.fail_at=-1;
    auto impossible=s; impossible.uptime_ms=kMaxWireInteger+1;
    REQUIRE(bad.receive(line.data(),line.size(),impossible,0,c.sink()).error == SessionError::InvalidSnapshot);
}
void mode_reporting() {
    const auto line = request + '\n';
    for (const auto mode : {adcs::OperatingMode::Standby,adcs::OperatingMode::WheelSpeed,
                           adcs::OperatingMode::BodyRate,adcs::OperatingMode::Attitude}) {
        Session session; Capture c; auto s = snapshot(); s.operating_mode = mode;
        REQUIRE(session.receive(line.data(),line.size(),s,0,c.sink()).completed == 1);
        REQUIRE(c.lines.size() == 2);
        if (c.lines.size() == 2)
            REQUIRE(c.lines[1].find(std::string("\"mode\":\"") + adcs::operating_mode_wire_name(mode) + '"') != std::string::npos);
    }
    Session session; Capture c; auto s = snapshot(); s.operating_mode = static_cast<adcs::OperatingMode>(255);
    REQUIRE(session.receive(line.data(),line.size(),s,0,c.sink()).error == SessionError::InvalidSnapshot);
    REQUIRE(c.lines.empty());
}
void publication() {
    Session session; Capture c; auto s=snapshot();
    auto& timing=s.sensor_diagnostics.observation_timing;
    timing.period_us=4000;timing.starts=8;timing.skipped=2;
    timing.max_lateness_us=30;timing.max_duration_us=700;timing.overruns=1;
    timing.imu_read.calls=8;timing.imu_read.total_us=240;timing.imu_read.max_us=50;
    s.sensor_diagnostics.can_init_attempted=true;
    s.sensor_diagnostics.can_bus_count=3;
    s.sensor_diagnostics.can_bus_count_valid=true;
    s.sensor_diagnostics.can_spi_host_ready=true;
    s.sensor_diagnostics.can_bus_ready_mask=0x07;
    s.sensor_diagnostics.can_bus_init_stage={adcs::CanBusInitStage::Ready,
        adcs::CanBusInitStage::Ready,adcs::CanBusInitStage::Ready};
    s.sensor_diagnostics.motor_poller_ready=true;
    REQUIRE(session.publish_attitude(s,ctx,0,c.sink()) && c.lines.size() == 4);
    REQUIRE(c.lines[0].find("SENSOR_STATUS") != std::string::npos);
    REQUIRE(c.lines[0].find("\"bus_count\":3") != std::string::npos);
    REQUIRE(c.lines[0].find("\"bus_ready_mask\":7") != std::string::npos);
    REQUIRE(c.lines[0].find("\"bus_init_stage\":[5,5,5]") != std::string::npos);
    REQUIRE(c.lines[0].find("\"motor_poller_ready\":true") != std::string::npos);
    for (const auto& line : c.lines) REQUIRE(line.size() <= kMaxMessageBytes);
    REQUIRE(c.lines[0].find("\"period_us\":4000") != std::string::npos);
    REQUIRE(c.lines[0].find("\"skipped\":2") != std::string::npos);
    REQUIRE(c.lines[0].find("\"imu_read\":{\"calls\":8,\"max_us\":50,\"total_us\":240}") != std::string::npos);
    REQUIRE(c.lines[1].find("MOTOR_SPEEDS") != std::string::npos);
    REQUIRE(c.lines[1].find("\"relative_rad_s\":[4.0,5.0,6.0]") != std::string::npos);
    REQUIRE(c.lines[2].find("ATTITUDE_DATA") != std::string::npos);
    REQUIRE(c.lines[3].find("ATTITUDE_3D_DATA") != std::string::npos);
    s.wheels.meta.validity=adcs::SampleValidity::Unavailable; c.lines.clear();
    REQUIRE(session.publish_attitude(s,ctx,0,c.sink()) && c.lines.size() == 1);
    s=snapshot(); s.wheels.meta.source=adcs::DataSource::Hardware; c.lines.clear();
    REQUIRE(session.publish_attitude(s,ctx,0,c.sink()) && c.lines.size() == 1);
    s=snapshot(); s.attitude.meta.epoch=3; c.lines.clear();
    REQUIRE(session.publish_attitude(s,ctx,0,c.sink()) && c.lines.empty());
    s=snapshot(); auto late=ctx; late.now_us+=late.max_age_us+1;
    REQUIRE(session.publish_attitude(s,late,0,c.sink()) && c.lines.empty());
    s.attitude.body_to_world={0,0,0,0};
    REQUIRE(session.publish_attitude(s,ctx,0,c.sink()) && c.lines.empty());
    s=snapshot(); const double root=std::sqrt(0.5);
    s.attitude.body_to_world={root,0,root,0};
    REQUIRE(session.publish_attitude(s,ctx,0,c.sink()) && c.lines.size() == 1);
    REQUIRE(c.lines[0].find("ATTITUDE_3D_DATA") != std::string::npos);
    c.lines.clear(); Session exhausted(kMaxWireInteger);
    REQUIRE(!exhausted.publish_attitude(snapshot(),ctx,0,c.sink()) && c.lines.empty());
    REQUIRE(exhausted.error() == SessionError::SequenceExhausted);
}
void motor_speeds_do_not_require_attitude() {
    Session session; Capture c; auto s = snapshot();
    s.attitude.meta.validity = adcs::SampleValidity::Unavailable;
    s.wheels.meta = {1000, adcs::ClockDomain::Monotonic,
                     adcs::DataSource::Hardware, adcs::SampleValidity::Valid, 4};
    s.wheels.relative_rad_s = {6.283185307179586, -6.283185307179586, 0.0};
    const adcs::TimeContext context{1100, adcs::ClockDomain::Monotonic, 4, 1'000'000};
    REQUIRE(session.publish_attitude(s, context, 0, c.sink()));
    REQUIRE(c.lines.size() == 2);
    REQUIRE(c.lines[1].find("MOTOR_SPEEDS") != std::string::npos);
    REQUIRE(c.lines[1].find("\"valid\":[true,true,true]") != std::string::npos);
    REQUIRE(c.lines[1].find("ATTITUDE_3D_DATA") == std::string::npos);
    for (const auto& line : c.lines) REQUIRE(line.size() <= kMaxMessageBytes);
    c.lines.clear();
    const adcs::TimeContext stale{600'000, adcs::ClockDomain::Monotonic, 4, 1'000'000};
    REQUIRE(session.publish_attitude(s, stale, 200, c.sink()));
    REQUIRE(c.lines.size() == 1);
    REQUIRE(c.lines[0].find("\"valid\":[false,false,false]") != std::string::npos);
    REQUIRE(c.lines[0].find("\"relative_rad_s\":[null,null,null]") != std::string::npos);

    Session partial_session;Capture partial_capture;auto partial=snapshot();
    partial.attitude.meta.validity=adcs::SampleValidity::Unavailable;
    partial.wheels.meta={1000,adcs::ClockDomain::Monotonic,adcs::DataSource::Hardware,
                         adcs::SampleValidity::Unavailable,4};
    partial.wheels.sample_valid={true,false,false};
    partial.wheels.sample_timestamp_us={990,0,0};
    partial.wheels.relative_rad_s={3.0,0,0};
    const adcs::TimeContext partial_context{1100,adcs::ClockDomain::Monotonic,4,1'000'000};
    REQUIRE(partial_session.publish_attitude(partial,partial_context,0,partial_capture.sink()));
    REQUIRE(partial_capture.lines.back().find("\"valid\":[true,false,false]")!=std::string::npos);
    REQUIRE(partial_capture.lines.back().find("\"relative_rad_s\":[3.0,null,null]")!=std::string::npos);
}
void wifi_link_publication() {
    Session session;Capture c;auto s=snapshot();
    s.attitude.meta.validity=adcs::SampleValidity::Unavailable;
    s.wheels.meta.validity=adcs::SampleValidity::Unavailable;
    s.wifi_link.status_valid=true;s.wifi_link.state=3;
    s.wifi_link.rssi_valid=true;s.wifi_link.rssi_dbm=-57;
    s.wifi_link.ipv4_valid=true;std::strcpy(s.wifi_link.ipv4,"192.168.1.12");
    s.wifi_link.disconnect_reason_valid=true;s.wifi_link.disconnect_reason=201;
    s.wifi_link.startup_error_valid=false;
    s.wifi_link.startup_attempted=true;
    REQUIRE(session.publish_attitude(s,ctx,100,c.sink()));
    REQUIRE(c.lines.size()==3);
    REQUIRE(c.lines[1].find("LINK_STATUS")!=std::string::npos);
    REQUIRE(c.lines[1].find("\"rssi_dbm\":-57")!=std::string::npos);
    REQUIRE(c.lines[1].find("\"ipv4\":\"192.168.1.12\"")!=std::string::npos);
    REQUIRE(c.lines[1].find("\"disconnect_reason\":201")!=std::string::npos);
    REQUIRE(c.lines[1].find("\"startup_error\":null")!=std::string::npos);
    REQUIRE(c.lines[1].find("\"startup_attempted\":true")!=std::string::npos);
    c.lines.clear();REQUIRE(session.publish_attitude(s,ctx,200,c.sink())&&c.lines.size()==1);
    REQUIRE(c.lines[0].find("MOTOR_SPEEDS")!=std::string::npos);
    s.wifi_link.state=1;s.wifi_link.rssi_valid=false;s.wifi_link.ipv4_valid=false;
    c.lines.clear();REQUIRE(session.publish_attitude(s,ctx,1100,c.sink()));
    REQUIRE(c.lines.size()==3&&c.lines[1].find("LINK_STATUS")!=std::string::npos);
    REQUIRE(c.lines[1].find("\"rssi_dbm\":null")!=std::string::npos);
    REQUIRE(c.lines[1].find("\"ipv4\":null")!=std::string::npos);
    REQUIRE(c.lines[1].find("\"disconnect_reason\":201")!=std::string::npos);
    s.wifi_link.status_valid=false;c.lines.clear();
    REQUIRE(session.publish_attitude(s,ctx,2100,c.sink())&&c.lines.size()==2);
    REQUIRE(c.lines[0].find("LINK_STATUS")==std::string::npos);
    s.wifi_link.status_valid=true;c.lines.clear();session.reconnect();
    REQUIRE(session.publish_attitude(s,ctx,2100,c.sink())&&c.lines.size()==3);
    REQUIRE(c.lines[1].find("LINK_STATUS")!=std::string::npos);
}
void raw_sensor_publication() {
    Session session; Capture c; auto s=snapshot();
    s.raw_imu.meta={4567,adcs::ClockDomain::Monotonic,adcs::DataSource::Hardware,
                    adcs::SampleValidity::Valid,0};
    s.raw_imu.gyro_rad_s_sensor={1.0,2.0,3.0};
    s.raw_imu.specific_force_m_s2_sensor={4.0,5.0,6.0};
    s.raw_mag.meta={4550,adcs::ClockDomain::Monotonic,adcs::DataSource::Hardware,
                    adcs::SampleValidity::Valid,0};
    s.raw_mag.field_T_sensor={7.0,8.0,9.0};
    REQUIRE(session.publish_attitude(s,ctx,0,c.sink()));
    REQUIRE(c.lines.size()==6);
    if(c.lines.size()==6){
        REQUIRE(c.lines[0].find("IMU_DATA")!=std::string::npos);
        REQUIRE(c.lines[0].find("specific_force_m_s2")!=std::string::npos);
        REQUIRE(c.lines[1].find("MAG_DATA")!=std::string::npos);
        REQUIRE(c.lines[2].find("SENSOR_STATUS")!=std::string::npos);
    }
    c.lines.clear();
    REQUIRE(session.publish_attitude(s,ctx,1,c.sink()));
    REQUIRE(c.lines.size()==2); // repeated calls do not relabel old sensor values as new
    s.attitude.meta.validity=adcs::SampleValidity::Invalid;
    s.raw_imu.meta.timestamp_us++;
    c.lines.clear();
    REQUIRE(session.publish_attitude(s,ctx,2,c.sink()));
    REQUIRE(c.lines.size()==1 && c.lines[0].find("IMU_DATA")!=std::string::npos);
    s.raw_imu.gyro_rad_s_sensor.x=std::numeric_limits<double>::quiet_NaN();
    c.lines.clear();
    REQUIRE(session.publish_attitude(s,ctx,3,c.sink()));
    REQUIRE(c.lines.empty());
}
void battery_warning_publication() {
    Session session; Capture c; auto s=snapshot();
    s.battery.meta={654321,adcs::ClockDomain::Monotonic,adcs::DataSource::Hardware,
                    adcs::SampleValidity::Valid,0};
    s.battery.available=true;s.battery.adc_pin_valid=true;s.battery.event=0;
    s.battery.voltage_V=20.4;s.battery.raw_voltage_V=20.3;s.battery.adc_pin_mV=1271.0;
    s.battery.low_warning=true;
    s.battery.critical_shutdown=true;
    s.battery.warning_assert_pending=true;s.battery.warning_assert_elapsed_ms=750;
    s.battery.warning_entry_count=2;
    s.battery.buzzer.initialized=true;s.battery.buzzer.request_count=2;
    s.battery.buzzer.completed_pulses=3;s.battery.buzzer.gpio_readback=0;
    REQUIRE(session.publish_attitude(s,ctx,0,c.sink()));
    bool found=false;
    for(const auto& line:c.lines){
        if(line.find("BATTERY_DATA")==std::string::npos)continue;
        found=true;
        REQUIRE(line.find("\"low_warning\":true")!=std::string::npos);
        REQUIRE(line.find("\"warning_threshold_V\":22.8")!=std::string::npos);
        REQUIRE(line.find("\"critical_shutdown\":true")!=std::string::npos);
        REQUIRE(line.find("\"critical_shutdown_threshold_V\":21.0")!=std::string::npos);
        REQUIRE(line.find("\"cell_count\":6")!=std::string::npos);
        REQUIRE(line.find("\"average_cell_voltage_V\":3.4")!=std::string::npos);
        REQUIRE(line.find("\"cell_voltage_is_average_estimate\":true")!=std::string::npos);
        REQUIRE(line.find("\"assert_pending\":true")!=std::string::npos);
        REQUIRE(line.find("\"assert_elapsed_ms\":750")!=std::string::npos);
        REQUIRE(line.find("\"entry_count\":2")!=std::string::npos);
        REQUIRE(line.find("\"initialized\":true")!=std::string::npos);
        REQUIRE(line.find("\"completed_pulses\":3")!=std::string::npos);
        REQUIRE(line.find("\"gpio_readback\":0")!=std::string::npos);
    }
    REQUIRE(found);
}
void motor_diagnostic_publication() {
    Session session;Capture c;auto s=snapshot();
    s.motor_diagnostics.meta={1900,adcs::ClockDomain::Monotonic,adcs::DataSource::Hardware,
                              adcs::SampleValidity::Valid,4};
    s.motor_diagnostics.sample_valid={true,true,true};
    s.motor_diagnostics.sample_timestamp_us={1900,1900,1900};
    s.motor_diagnostics.mode={0,0,0};s.motor_diagnostics.fault={0,0,0};
    s.motor_diagnostics.valid_fields={adcs::kMotorDiagKnownMask,
        static_cast<std::uint8_t>(adcs::kMotorDiagQCurrentValid|adcs::kMotorDiagVoltageValid),0};
    s.motor_diagnostics.output_torque_nm={0.1,0,0};
    s.motor_diagnostics.measured_q_current_a={1.2,0.8,0};
    s.motor_diagnostics.input_voltage_v={22.4,22.4,0};
    s.motor_diagnostics.board_temperature_c={24,23,0};
    s.motor_diagnostics.motor_temperature_c={35,0,0};
    s.motor_diagnostics.firmware_version={0x010200,0x010304,0};
    s.motor_diagnostics.firmware_version_valid={true,true,false};
    s.motor_diagnostics.poll_queries_sent={11,12,13};
    s.motor_diagnostics.poll_replies_accepted={10,11,12};
    s.motor_diagnostics.poll_reply_timeouts={1,0,1};
    s.motor_diagnostics.poll_reply_latency_count={10,11,12};
    s.motor_diagnostics.poll_reply_latency_sum_us={1000,2200,3600};
    s.motor_diagnostics.poll_reply_latency_min_us={50,100,150};
    s.motor_diagnostics.poll_reply_latency_max_us={300,400,500};
    s.motor_diagnostics.poll_reply_latency_last_us={100,200,300};
    s.motor_diagnostics.poll_bus_rx_overflows={0,0,2};
    s.attitude.meta.validity=adcs::SampleValidity::Unavailable;
    const adcs::TimeContext monotonic{2000,adcs::ClockDomain::Monotonic,4,200};
    REQUIRE(session.publish_attitude(s,monotonic,0,c.sink()));
    REQUIRE(c.lines.size()==4&&c.lines[1].find("MOTOR_DIAGNOSTICS")!=std::string::npos);
    REQUIRE(c.lines[2].find("MOTOR_POLL_TIMING")!=std::string::npos);
    REQUIRE(c.lines[1].find("\"controller_valid\":[true,true,true]")!=std::string::npos);
    REQUIRE(c.lines[1].find("\"measured_q_current_a\":[1.2,0.8,null]")!=std::string::npos);
    REQUIRE(c.lines[1].find("\"motor_temperature_c\":[35.0,null,null]")!=std::string::npos);
    REQUIRE(c.lines[1].find("\"firmware_version\":[66048,66308,null]")!=std::string::npos);
    REQUIRE(c.lines[1].find("\"wheel_queries_sent\":[11,12,13]")!=std::string::npos);
    REQUIRE(c.lines[1].find("wheel_reply_latency_count")==std::string::npos);
    REQUIRE(c.lines[2].find("\"latency_basis\":\"poller_observed_query_to_read\"")!=std::string::npos);
    REQUIRE(c.lines[2].find("\"wheel_reply_latency_count\":[10,11,12]")!=std::string::npos);
    REQUIRE(c.lines[2].find("\"wheel_reply_latency_sum_us\":[1000,2200,3600]")!=std::string::npos);
    REQUIRE(c.lines[2].find("\"wheel_reply_latency_min_us\":[50,100,150]")!=std::string::npos);
    REQUIRE(c.lines[2].find("\"wheel_reply_latency_max_us\":[300,400,500]")!=std::string::npos);
    REQUIRE(c.lines[2].find("\"wheel_reply_latency_last_us\":[100,200,300]")!=std::string::npos);
    REQUIRE(c.lines[2].size()<=adcs_tmtc::kMaxMessageBytes);
    REQUIRE(c.lines[1].find("\"bus_rx_overflows\":[0,0,2]")!=std::string::npos);
    c.lines.clear();REQUIRE(session.publish_attitude(s,monotonic,1,c.sink())&&c.lines.empty());

    Session partial_session;Capture partial_capture;auto partial=snapshot();
    partial.attitude.meta.validity=adcs::SampleValidity::Unavailable;
    partial.motor_diagnostics.meta={1950,adcs::ClockDomain::Monotonic,adcs::DataSource::Hardware,
                                    adcs::SampleValidity::Valid,4};
    partial.motor_diagnostics.sample_valid={true,false,false};
    partial.motor_diagnostics.sample_timestamp_us={1950,0,0};
    partial.motor_diagnostics.mode={10,0,0};partial.motor_diagnostics.fault={0,0,0};
    partial.motor_diagnostics.valid_fields={adcs::kMotorDiagQCurrentValid,0,0};
    partial.motor_diagnostics.measured_q_current_a={1.2,0,0};
    const adcs::TimeContext partial_context{2000,adcs::ClockDomain::Monotonic,4,200};
    REQUIRE(partial_session.publish_attitude(partial,partial_context,0,partial_capture.sink()));
    bool partial_diag_found=false;
    for(const auto& line:partial_capture.lines)if(line.find("MOTOR_DIAGNOSTICS")!=std::string::npos){
        partial_diag_found=true;
        REQUIRE(line.find("\"controller_valid\":[true,false,false]")!=std::string::npos);
        REQUIRE(line.find("\"mode\":[10,null,null]")!=std::string::npos);
        REQUIRE(line.find("\"measured_q_current_a\":[1.2,null,null]")!=std::string::npos);
    }
    REQUIRE(partial_diag_found);
}
void motor_poll_timing_without_controller_diagnostics() {
    Session session;Capture c;auto s=snapshot();
    s.motor_diagnostics.poller_calls=42;
    s.motor_diagnostics.poller_state=3;
    s.motor_diagnostics.poller_fault=4;
    s.motor_diagnostics.poll_queries_sent={7,8,9};
    s.motor_diagnostics.poll_query_attempts={8,9,10};
    s.motor_diagnostics.poll_query_send_busy={1,1,1};
    s.motor_diagnostics.poll_reply_timeouts={7,8,9};
    s.motor_diagnostics.poll_bus_tx_error_count={12,0,3};
    s.motor_diagnostics.poll_bus_rx_error_count={0,2,0};
    s.motor_diagnostics.poll_bus_error_status={4,8,0};
    s.motor_diagnostics.poll_bus_tx_fifo_status={32,0,16};
    s.motor_diagnostics.poll_bus_diagnostic_valid={true,false,true};
    s.motor_diagnostics.poll_bus_diagnostic_timestamp_us={4000,0,4200};
    const adcs::TimeContext monotonic{4321,adcs::ClockDomain::Monotonic,4,250000};
    REQUIRE(session.publish_attitude(s,monotonic,0,c.sink()));
    bool timing_found=false;
    for(const auto& line:c.lines){
        REQUIRE(line.find("MOTOR_DIAGNOSTICS")==std::string::npos);
        if(line.find("MOTOR_POLL_TIMING")==std::string::npos)continue;
        timing_found=true;
        REQUIRE(line.find("\"timestamp_us\":4321")!=std::string::npos);
        REQUIRE(line.find("\"wheel_queries_sent\":[7,8,9]")!=std::string::npos);
        REQUIRE(line.find("\"poller_calls\":42")!=std::string::npos);
        REQUIRE(line.find("\"poller_state\":3")!=std::string::npos);
        REQUIRE(line.find("\"poller_fault\":4")!=std::string::npos);
        REQUIRE(line.find("\"wheel_query_attempts\":[8,9,10]")!=std::string::npos);
        REQUIRE(line.find("\"wheel_query_send_busy\":[1,1,1]")!=std::string::npos);
        REQUIRE(line.find("\"wheel_reply_timeouts\":[7,8,9]")!=std::string::npos);
        REQUIRE(line.find("\"bus_tx_error_count\":[12,0,3]")!=std::string::npos);
        REQUIRE(line.find("\"bus_rx_error_count\":[0,2,0]")!=std::string::npos);
        REQUIRE(line.find("\"bus_error_status\":[4,8,0]")!=std::string::npos);
        REQUIRE(line.find("\"bus_tx_fifo_status\":[32,0,16]")!=std::string::npos);
        REQUIRE(line.find("\"bus_diagnostic_valid\":[true,false,true]")!=std::string::npos);
        REQUIRE(line.find("\"bus_diagnostic_timestamp_us\":[4000,0,4200]")!=std::string::npos);
    }
    REQUIRE(timing_found);
}
struct MotorHandlerState { int starts = 0; int aborts = 0; int status_reads = 0; };
bool motor_start(void* p, std::uint8_t power, MotorCheckStatus& out, CommandReject& reject) {
    auto& state = *static_cast<MotorHandlerState*>(p);
    ++state.starts;
    out = {MotorCheckWireState::Running, 1, power, "fake start"};
    reject = CommandReject::None;
    return true;
}
bool motor_abort(void* p, MotorCheckStatus& out, CommandReject& reject) {
    auto& state = *static_cast<MotorHandlerState*>(p);
    ++state.aborts;
    out = {MotorCheckWireState::Aborted, 0, 0, "fake abort"};
    reject = CommandReject::None;
    return true;
}
bool motor_status(void* p, MotorCheckStatus& out) {
    ++static_cast<MotorHandlerState*>(p)->status_reads;
    if (out.state == MotorCheckWireState::Idle) out = {MotorCheckWireState::Running, 1, 10, "fake state"};
    return true;
}
std::string command(const char* id, const char* data, std::uint64_t seq = 0) {
    return std::string("{\"version\":1,\"seq\":") + std::to_string(seq) +
        ",\"msg_id\":\"" + id + "\",\"t_ms\":0,\"data\":" + data + "}\n";
}
void sensor_downlinks_are_reserved_responses() {
    const auto s=snapshot();
    for(const char* id:{"IMU_DATA","MAG_DATA","CAMERA_FRAME_CHUNK","PID_PRESETS",
                        "PID_PRESET_STATUS","ESTIMATOR_SOURCES_STATUS"}){
        Session session;Capture c;const auto line=command(id,"{}");
        const auto result=session.receive(line.data(),line.size(),s,0,c.sink());
        REQUIRE(result.error==SessionError::WrongDirection);
        REQUIRE(c.lines.empty());
    }
}
void capabilities_advertise_only_present_raw_sensors() {
    auto s=snapshot();
    s.raw_imu.meta={10,adcs::ClockDomain::Monotonic,adcs::DataSource::Hardware,
                    adcs::SampleValidity::Valid,0};
    s.raw_mag.meta=s.raw_imu.meta;
    Session session;Capture c;const auto line=command("GET_CAPABILITIES","{}");
    REQUIRE(session.receive(line.data(),line.size(),s,0,c.sink()).completed==1);
    REQUIRE(c.lines.size()==2);
    if(c.lines.size()==2)
        REQUIRE(c.lines[1].find("\"sensors\":[\"IMU\",\"MAGNETOMETER\"]")!=std::string::npos);
    auto no_sensors=snapshot();Session empty;Capture out;
    REQUIRE(empty.receive(line.data(),line.size(),no_sensors,0,out.sink()).completed==1);
    REQUIRE(out.lines.size()==2);
    if(out.lines.size()==2)REQUIRE(out.lines[1].find("\"sensors\":[]")!=std::string::npos);
}
void camera_chunks_are_bounded_and_advertised() {
    auto s=snapshot();s.camera_available=true;
    Session caps_session;Capture caps;const auto request=command("GET_CAPABILITIES","{}");
    REQUIRE(caps_session.receive(request.data(),request.size(),s,0,caps.sink()).completed==1);
    REQUIRE(caps.lines.size()==2&&caps.lines[1].find("\"camera\":\"JPEG_CHUNKS\"")!=std::string::npos);

    std::vector<std::uint8_t> jpeg(700,0x55);
    jpeg[0]=0xff;jpeg[1]=0xd8;jpeg[jpeg.size()-2]=0xff;jpeg[jpeg.size()-1]=0xd9;
    adcs_tmtc::CameraFrameView frame;
    frame.frame_id=7;frame.timestamp_us=4567;frame.width=160;frame.height=120;
    frame.jpeg=jpeg.data();frame.jpeg_bytes=jpeg.size();frame.crc32=0x12345678;
    Session session;Capture chunks;
    REQUIRE(session.publish_camera_frame_chunk(frame,1,chunks.sink()));
    REQUIRE(chunks.lines.size()==1);
    REQUIRE(chunks.lines[0].size()<=kMaxMessageBytes);
    REQUIRE(chunks.lines[0].find("CAMERA_FRAME_CHUNK")!=std::string::npos);
    REQUIRE(chunks.lines[0].find("\"chunk_index\":0")!=std::string::npos);
    REQUIRE(chunks.lines[0].find("\"chunk_count\":2")!=std::string::npos);
    REQUIRE(session.publish_camera_frame_chunk(frame,2,chunks.sink()));
    REQUIRE(chunks.lines.size()==2);
    REQUIRE(chunks.lines[1].size()<=kMaxMessageBytes);
    REQUIRE(chunks.lines[1].find("\"chunk_index\":1")!=std::string::npos);
    REQUIRE(session.publish_camera_frame_chunk(frame,3,chunks.sink()));
    REQUIRE(chunks.lines.size()==2); // each chunk is emitted once per session

    // Prove the largest supported chunk and wire integer fields still fit the
    // 1 KiB line limit, even at their widest decimal representations.
    std::vector<std::uint8_t> largest_chunk(kCameraChunkBytes,0x55);
    largest_chunk[0]=0xff;largest_chunk[1]=0xd8;
    largest_chunk[largest_chunk.size()-2]=0xff;largest_chunk.back()=0xd9;
    adcs_tmtc::CameraFrameView maximum;
    maximum.frame_id=std::numeric_limits<std::uint32_t>::max();
    maximum.timestamp_us=kMaxWireInteger;
    maximum.width=640;maximum.height=640;maximum.jpeg=largest_chunk.data();
    maximum.jpeg_bytes=largest_chunk.size();maximum.crc32=std::numeric_limits<std::uint32_t>::max();
    Session largest(kMaxWireInteger);Capture largest_output;
    REQUIRE(largest.publish_camera_frame_chunk(maximum,kMaxWireInteger,largest_output.sink()));
    REQUIRE(largest_output.lines.size()==1);
    if(largest_output.lines.size()==1){
        REQUIRE(largest_output.lines[0].size()<=kMaxMessageBytes);
        REQUIRE(largest_output.lines[0].find("\"seq\":"+std::to_string(kMaxWireInteger))!=std::string::npos);
        REQUIRE(largest_output.lines[0].find("\"chunk_count\":1")!=std::string::npos);
    }

    jpeg.back()=0;
    Session invalid;Capture rejected;
    REQUIRE(!invalid.publish_camera_frame_chunk(frame,0,rejected.sink()));
    REQUIRE(invalid.error()==SessionError::InvalidSnapshot&&rejected.lines.empty());
}
struct PidPresetState {
    adcs::PidPresetList presets{};
    int lists=0, saves=0, activations=0, deletes=0;
};
adcs::PidPresetStatus pid_list(void* p,adcs::PidPresetList& out) {
    auto& state=*static_cast<PidPresetState*>(p);++state.lists;out=state.presets;
    return adcs::PidPresetStatus::Ok;
}
adcs::PidPresetStatus pid_save(void* p,const adcs::PidConfiguration& requested,
                               adcs::PidConfiguration* out) {
    auto& state=*static_cast<PidPresetState*>(p);++state.saves;
    auto saved=requested;saved.generation=1;
    for(std::size_t i=0;i<state.presets.count;++i){
        if(std::strcmp(state.presets.presets[i].name,saved.name)==0){
            saved.generation=state.presets.presets[i].generation+1;
            state.presets.presets[i]=saved;if(out)*out=saved;return adcs::PidPresetStatus::Ok;
        }
    }
    if(state.presets.count>=state.presets.presets.size())return adcs::PidPresetStatus::Full;
    state.presets.presets[state.presets.count++]=saved;if(out)*out=saved;
    return adcs::PidPresetStatus::Ok;
}
adcs::PidPresetStatus pid_activate(void* p,const char* name,adcs::PidConfiguration* out) {
    auto& state=*static_cast<PidPresetState*>(p);++state.activations;
    for(std::size_t i=0;i<state.presets.count;++i)
        if(std::strcmp(state.presets.presets[i].name,name)==0){if(out)*out=state.presets.presets[i];return adcs::PidPresetStatus::Ok;}
    return adcs::PidPresetStatus::NotFound;
}
adcs::PidPresetStatus pid_delete(void* p,const char*) {
    ++static_cast<PidPresetState*>(p)->deletes;return adcs::PidPresetStatus::Ok;
}
void pid_preset_commands_are_bounded_and_typed() {
    PidPresetState state;
    PidPresetHandler handler{&state,pid_list,pid_save,pid_activate,pid_delete};
    const auto s=snapshot();
    const auto save=command("SAVE_PID_PRESET",
        "{\"name\":\"Low power\",\"kp_rpm_per_rad\":0.1,\"ki_rpm_per_rad_s\":0.02,"
        "\"kd_rpm_s_per_rad\":0.3}");
    {
        Session session(0,{},handler);Capture caps;
        const auto request=command("GET_CAPABILITIES","{}");
        REQUIRE(session.receive(request.data(),request.size(),s,0,caps.sink()).completed==1);
        REQUIRE(caps.lines.size()==2);
        if(caps.lines.size()==2){
            REQUIRE(caps.lines[1].find("GET_PID_PRESETS")!=std::string::npos);
            REQUIRE(caps.lines[1].find("SAVE_PID_PRESET")!=std::string::npos);
            REQUIRE(caps.lines[1].find("ACTIVATE_PID_PRESET")!=std::string::npos);
            REQUIRE(caps.lines[1].find("DELETE_PID_PRESET")!=std::string::npos);
        }
    }
    {
        Session session(0,{},handler);Capture output;
        const auto get=command("GET_PID_PRESETS","{}");
        REQUIRE(session.receive(get.data(),get.size(),s,2,output.sink()).completed==1);
        REQUIRE(output.lines.size()==2&&output.lines[0].find("\"accepted\":true")!=std::string::npos);
        REQUIRE(output.lines.size()==2&&output.lines[1].find("PID_PRESETS")!=std::string::npos);
        REQUIRE(output.lines.size()==2&&output.lines[1].find("\"status\":\"OK\"")!=std::string::npos);
        output.lines.clear();
        REQUIRE(session.receive(save.data(),save.size(),s,3,output.sink()).completed==1);
        REQUIRE(state.saves==1&&output.lines.size()==2);
        REQUIRE(output.lines.size()==2&&output.lines[0].find("\"accepted\":true")!=std::string::npos);
        REQUIRE(output.lines.size()==2&&output.lines[1].find("PID_PRESET_STATUS")!=std::string::npos);
        REQUIRE(output.lines.size()==2&&output.lines[1].find("\"generation\":1")!=std::string::npos);
        REQUIRE(output.lines.size()==2&&output.lines[1].find("\"kp_rpm_per_rad\":0.1")!=std::string::npos);
        output.lines.clear();
        const auto activate=command("ACTIVATE_PID_PRESET","{\"name\":\"Low power\"}");
        REQUIRE(session.receive(activate.data(),activate.size(),s,4,output.sink()).completed==1);
        REQUIRE(state.activations==1&&output.lines.size()==2);
        REQUIRE(output.lines.size()==2&&output.lines[1].find("\"operation\":\"ACTIVATE\"")!=std::string::npos);
        output.lines.clear();
        const auto erase=command("DELETE_PID_PRESET","{\"name\":\"Low power\"}");
        REQUIRE(session.receive(erase.data(),erase.size(),s,5,output.sink()).completed==1);
        REQUIRE(state.deletes==1&&output.lines.size()==2);
        REQUIRE(output.lines.size()==2&&output.lines[1].find("\"operation\":\"DELETE\"")!=std::string::npos);
    }
    {
        Session session(0,{},handler);Capture output;
        const auto bad=command("SAVE_PID_PRESET",
            "{\"name\":\"Bad\",\"kp_rpm_per_rad\":0.1,\"ki_rpm_per_rad_s\":0,"
            "\"kd_rpm_s_per_rad\":0.1,\"extra\":1}");
        REQUIRE(session.receive(bad.data(),bad.size(),s,6,output.sink()).completed==1);
        REQUIRE(state.saves==1&&output.lines.size()==2);
        REQUIRE(output.lines[0].find("\"accepted\":false")!=std::string::npos);
        REQUIRE(output.lines[1].find("\"status\":\"BAD_PAYLOAD\"")!=std::string::npos);
        output.lines.clear();
        const auto bad_name=command("ACTIVATE_PID_PRESET","{\"name\":\"x\\n\"}");
        REQUIRE(session.receive(bad_name.data(),bad_name.size(),s,7,output.sink()).completed==1);
        REQUIRE(state.activations==1&&output.lines.size()==2);
        REQUIRE(output.lines[1].find("BAD_PAYLOAD")!=std::string::npos);
    }
    {
        PidPresetState full;
        full.presets.count=adcs::kPidPresetCapacity;
        for(std::size_t i=0;i<full.presets.count;++i){
            auto& c=full.presets.presets[i];
            std::memset(c.name,'A'+static_cast<int>(i),24);c.name[24]='\0';
            c.generation=UINT32_MAX;c.kp_rpm_per_rad=6000.0;
            c.ki_rpm_per_rad_s=6000.0;c.kd_rpm_s_per_rad=6000.0;
        }
        PidPresetHandler full_handler{&full,pid_list,pid_save,pid_activate,pid_delete};
        Session session(0,{},full_handler);Capture output;
        const auto get=command("GET_PID_PRESETS","{}");
        REQUIRE(session.receive(get.data(),get.size(),s,8,output.sink()).completed==1);
        REQUIRE(output.lines.size()==2);
        if(output.lines.size()==2)REQUIRE(output.lines[1].size()<=kMaxMessageBytes);
    }
    {
        PidPresetState exhausted_state;
        PidPresetHandler exhausted_handler{&exhausted_state,pid_list,pid_save,pid_activate,pid_delete};
        Session exhausted(kMaxWireInteger,{},exhausted_handler);Capture output;
        REQUIRE(exhausted.receive(save.data(),save.size(),s,9,output.sink()).completed==0);
        REQUIRE(exhausted.error()==SessionError::SequenceExhausted&&exhausted_state.saves==0);
        REQUIRE(output.lines.empty());
    }
    {
        Session unavailable;Capture output;
        const auto get=command("GET_PID_PRESETS","{}");
        REQUIRE(unavailable.receive(get.data(),get.size(),s,10,output.sink()).completed==1);
        REQUIRE(output.lines.size()==2&&output.lines[0].find("false")!=std::string::npos);
        REQUIRE(output.lines.size()==2&&output.lines[1].find("UNSUPPORTED")!=std::string::npos);
    }
}
void capabilities_and_motor_commands() {
    const auto s = snapshot();
    {
        Session session; Capture c;
        const auto caps = command("GET_CAPABILITIES", "{}");
        REQUIRE(session.receive(caps.data(), caps.size(), s, 0, c.sink()).completed == 1);
        REQUIRE(c.lines.size() == 2 && c.lines[1].find("\"CAPABILITIES\"") != std::string::npos);
        REQUIRE(c.lines[1].find("MOTOR_CHECK_START") == std::string::npos);
        REQUIRE(c.lines[1].find("GET_PID_PRESETS") == std::string::npos);
        REQUIRE(c.lines[1].find("STABILIZATION_COMMAND") == std::string::npos);
        REQUIRE(c.lines[1].find("GET_STABILIZATION_STATUS") == std::string::npos);
        c.lines.clear();
        const auto start = command("MOTOR_CHECK_START", "{\"power_percent\":10}", 1);
        REQUIRE(session.receive(start.data(), start.size(), s, 1, c.sink()).completed == 1);
        REQUIRE(c.lines.size() == 2 && c.lines[0].find("\"accepted\":false") != std::string::npos);
        REQUIRE(c.lines[1].find("\"reason\":\"UNSUPPORTED\"") != std::string::npos);
    }
    {
        MotorHandlerState state;
        MotorCheckHandler handler{&state, 10, motor_start, motor_abort, motor_status};
        Session session(0, handler); Capture c;
        const auto caps = command("GET_CAPABILITIES", "{}");
        REQUIRE(session.receive(caps.data(), caps.size(), s, 0, c.sink()).completed == 1);
        REQUIRE(c.lines.size() == 2 && c.lines[1].find("\"MOTOR_CHECK_START\"") != std::string::npos);
        REQUIRE(c.lines[1].find("\"motor_check_power_percent\":[1,10]") != std::string::npos);
        c.lines.clear();
        const auto start = command("MOTOR_CHECK_START", "{\"power_percent\":10}", 1);
        REQUIRE(session.receive(start.data(), start.size(), s, 1, c.sink()).completed == 1);
        REQUIRE(state.starts == 1 && state.status_reads == 0 && c.lines.size() == 2);
        REQUIRE(c.lines[0].find("\"accepted\":true") != std::string::npos);
        REQUIRE(c.lines[1].find("\"state\":\"RUNNING\"") != std::string::npos);
        c.lines.clear();
        REQUIRE(session.publish_current_motor_check_status(2, c.sink()));
        REQUIRE(state.status_reads == 1 && c.lines.size() == 1);
        REQUIRE(c.lines[0].find("MOTOR_CHECK_STATUS") != std::string::npos);
        c.lines.clear();
        const auto over = command("MOTOR_CHECK_START", "{\"power_percent\":11}", 2);
        REQUIRE(session.receive(over.data(), over.size(), s, 2, c.sink()).completed == 1);
        REQUIRE(state.starts == 1 && c.lines.size() == 2);
        REQUIRE(c.lines[1].find("\"reason\":\"OUT_OF_RANGE\"") != std::string::npos);
        c.lines.clear();
        const auto abort = command("MOTOR_CHECK_ABORT", "{}", 3);
        REQUIRE(session.receive(abort.data(), abort.size(), s, 3, c.sink()).completed == 1);
        REQUIRE(state.aborts == 1 && state.status_reads == 1 && c.lines.size() == 2);
        REQUIRE(c.lines[1].find("\"state\":\"ABORTED\"") != std::string::npos);
        c.lines.clear();
        const auto malformed = command("MOTOR_CHECK_START", "{\"power_percent\":10,\"extra\":1}", 4);
        REQUIRE(session.receive(malformed.data(), malformed.size(), s, 4, c.sink()).completed == 1);
        REQUIRE(state.starts == 1 && c.lines.size() == 2);
        REQUIRE(c.lines[1].find("\"reason\":\"BAD_PAYLOAD\"") != std::string::npos);
    }
    {
        MotorHandlerState state;
        MotorCheckHandler handler{&state, 51, motor_start, motor_abort, motor_status};
        Session session(0, handler); Capture c;
        const auto caps = command("GET_CAPABILITIES", "{}");
        REQUIRE(session.receive(caps.data(), caps.size(), s, 0, c.sink()).completed == 1);
        REQUIRE(c.lines.size() == 2 && c.lines[1].find("MOTOR_CHECK_START") == std::string::npos);
        c.lines.clear();
        const auto start = command("MOTOR_CHECK_START", "{\"power_percent\":51}", 1);
        REQUIRE(session.receive(start.data(), start.size(), s, 1, c.sink()).completed == 1);
        REQUIRE(state.starts == 0 && c.lines.size() == 2);
        REQUIRE(c.lines[1].find("\"reason\":\"OUT_OF_RANGE\"") != std::string::npos);
    }
}
struct MotorPulseState { int starts=0, aborts=0, reads=0; };
bool motor_pulse_start(void* p, MotorCheckStatus& status, CommandReject& reject) {
    ++static_cast<MotorPulseState*>(p)->starts;
    status={MotorCheckWireState::Running,2,0,"configured slot pulse running"};
    reject=CommandReject::None; return true;
}
bool motor_pulse_abort(void* p, MotorCheckStatus& status, CommandReject& reject) {
    ++static_cast<MotorPulseState*>(p)->aborts;
    status={MotorCheckWireState::Aborted,0,0,"stop feedback confirmed"};
    reject=CommandReject::None; return true;
}
bool motor_pulse_status(void* p, MotorCheckStatus& status) {
    ++static_cast<MotorPulseState*>(p)->reads;
    status={MotorCheckWireState::Running,2,0,"configured slot pulse running"}; return true;
}
void motor_pulse_protocol() {
    const auto s=snapshot(); MotorPulseState state;
    MotorPulseHandler handler{&state,motor_pulse_start,motor_pulse_abort,motor_pulse_status};
    Session session(0,{}, {}, {}, {}, {}, handler); Capture c;
    const auto caps=command("GET_CAPABILITIES","{}");
    REQUIRE(session.receive(caps.data(),caps.size(),s,0,c.sink()).completed==1);
    REQUIRE(c.lines.size()==2 && c.lines[1].find("MOTOR_PULSE_START")!=std::string::npos);
    REQUIRE(c.lines[1].find("motor_check_power_percent")==std::string::npos);
    c.lines.clear();
    const auto start=command("MOTOR_PULSE_START","{}");
    REQUIRE(session.receive(start.data(),start.size(),s,1,c.sink()).completed==1);
    REQUIRE(state.starts==1 && c.lines.size()==2);
    REQUIRE(c.lines[1].find("MOTOR_PULSE_STATUS")!=std::string::npos);
    REQUIRE(c.lines[1].find("\"motor_number\":2")!=std::string::npos);
    c.lines.clear();
    const auto extra=command("MOTOR_PULSE_START","{\"slot\":1}",2);
    REQUIRE(session.receive(extra.data(),extra.size(),s,2,c.sink()).completed==1);
    REQUIRE(state.starts==1 && c.lines[1].find("BAD_PAYLOAD")!=std::string::npos);
    c.lines.clear();
    const auto wrong_direction=command("MOTOR_PULSE_STATUS","{}");
    REQUIRE(session.receive(wrong_direction.data(),wrong_direction.size(),s,3,c.sink()).completed==0);
    REQUIRE(session.error()==SessionError::WrongDirection);
}
struct StabilizationHandlerState {
    adcs::StabilizationReadiness ready{};
    adcs::StabilizationStatus current{};
    int submits=0, reads=0;
};
bool stabilization_submit(void* p,const adcs::StabilizationRequest& request,
                          adcs::StabilizationStatus& out,CommandReject& reject) {
    auto& state=*static_cast<StabilizationHandlerState*>(p);++state.submits;
    const auto error=adcs::stabilization_preflight(request,state.ready);
    if(error!=adcs::StabilizationRequestError::None){
        reject=(error==adcs::StabilizationRequestError::InvalidFace||
                error==adcs::StabilizationRequestError::InvalidOriginAxis||
                error==adcs::StabilizationRequestError::InvalidPreset||
                error==adcs::StabilizationRequestError::InvalidIntent)?
            CommandReject::BadPayload:CommandReject::NotAllowedNow;
        return false;
    }
    state.current={};state.current.state=request.intent==adcs::StabilizationIntent::Start?
        adcs::StabilizationExecutionState::Queued:adcs::StabilizationExecutionState::Stopped;
    state.current.accepted=true;state.current.stabilized=false;state.current.intent=request.intent;
    state.current.face=request.face;state.current.origin_axis=request.origin_axis;
    std::memcpy(state.current.pid_preset,request.pid_preset,sizeof(state.current.pid_preset));
    state.current.detail=request.intent==adcs::StabilizationIntent::Start?
        "Queued; target has not been reached":"Stop accepted";
    out=state.current;reject=CommandReject::None;return true;
}
bool stabilization_status(void* p,adcs::StabilizationStatus& out) {
    auto& state=*static_cast<StabilizationHandlerState*>(p);++state.reads;out=state.current;return true;
}
void stabilization_command_contract_is_fail_closed_and_truthful() {
    const auto s=snapshot();
    {
        Session unavailable;Capture rejected;
        const auto request=command("STABILIZATION_COMMAND",
            "{\"intent\":\"START\",\"face\":\"+X\",\"origin_axis\":\"+OX\",\"pid_preset\":\"SAFE\"}");
        REQUIRE(unavailable.receive(request.data(),request.size(),s,0,rejected.sink()).completed==1);
        REQUIRE(rejected.lines.size()==2&&rejected.lines[0].find("\"accepted\":false")!=std::string::npos);
        REQUIRE(rejected.lines[1].find("\"reason\":\"UNSUPPORTED\"")!=std::string::npos);
    }
    StabilizationHandlerState state;
    adcs_tmtc::StabilizationHandler handler{&state,stabilization_submit,stabilization_status};
    Session session(0,{}, {}, {},handler);Capture output;
    const auto caps=command("GET_CAPABILITIES","{}");
    REQUIRE(session.receive(caps.data(),caps.size(),s,0,output.sink()).completed==1);
    REQUIRE(output.lines.size()==2&&output.lines[1].find("STABILIZATION_COMMAND")!=std::string::npos);
    output.lines.clear();
    const auto initial=command("GET_STABILIZATION_STATUS","{}",1);
    REQUIRE(session.receive(initial.data(),initial.size(),s,1,output.sink()).completed==1);
    REQUIRE(output.lines.size()==2&&output.lines[1].find("\"state\":\"IDLE\"")!=std::string::npos);
    REQUIRE(output.lines[1].find("\"accepted\":false")!=std::string::npos);
    REQUIRE(output.lines[1].find("\"intent\":\"\"")!=std::string::npos);
    output.lines.clear();
    const auto start=command("STABILIZATION_COMMAND",
        "{\"intent\":\"START\",\"face\":\"+X\",\"origin_axis\":\"+OX\",\"pid_preset\":\"Low power\"}",2);
    REQUIRE(session.receive(start.data(),start.size(),s,2,output.sink()).completed==1);
    REQUIRE(state.submits==1&&output.lines.size()==2);
    REQUIRE(output.lines[0].find("\"accepted\":false")!=std::string::npos);
    REQUIRE(output.lines[1].find("CALIBRATION_REQUIRED")!=std::string::npos ||
            output.lines[1].find("NOT_ALLOWED_NOW")!=std::string::npos);
    REQUIRE(output.lines[1].find("STABILIZED") == std::string::npos);

    state.ready.calibration_applied=true;state.ready.attitude_valid=true;
    state.ready.attitude_age_us=1000;state.ready.max_attitude_age_us=10000;
    state.ready.wheel_feedback_valid=true;state.ready.actuator_profile_verified=true;
    state.ready.requested_preset_active=true;output.lines.clear();
    REQUIRE(session.receive(start.data(),start.size(),s,3,output.sink()).completed==1);
    REQUIRE(state.submits==2&&output.lines.size()==2);
    REQUIRE(output.lines[0].find("\"accepted\":true")!=std::string::npos);
    REQUIRE(output.lines[1].find("\"state\":\"QUEUED\"")!=std::string::npos);
    REQUIRE(output.lines[1].find("\"accepted\":true")!=std::string::npos);
    REQUIRE(output.lines[1].find("\"stabilized\":false")!=std::string::npos);
    REQUIRE(output.lines[1].find("Queued; target has not been reached")!=std::string::npos);

    state.current.state=adcs::StabilizationExecutionState::Stabilized;
    state.current.stabilized=true;state.current.detail="Measured target held";
    output.lines.clear();
    const auto get=command("GET_STABILIZATION_STATUS","{}",4);
    REQUIRE(session.receive(get.data(),get.size(),s,4,output.sink()).completed==1);
    REQUIRE(state.reads==2&&output.lines.size()==2);
    REQUIRE(output.lines[1].find("\"state\":\"STABILIZED\"")!=std::string::npos);
    REQUIRE(output.lines[1].find("\"stabilized\":true")!=std::string::npos);

    output.lines.clear();
    const auto stop=command("STABILIZATION_COMMAND","{\"intent\":\"STOP\"}",5);
    REQUIRE(session.receive(stop.data(),stop.size(),s,5,output.sink()).completed==1);
    REQUIRE(output.lines.size()==2&&output.lines[1].find("\"state\":\"STOPPED\"")!=std::string::npos);

    for(const char* bad:{
        "{\"intent\":\"START\",\"face\":\"+Q\",\"origin_axis\":\"+OX\",\"pid_preset\":\"Low power\"}",
        "{\"intent\":\"START\",\"face\":\"+X\",\"origin_axis\":\"+OX\",\"pid_preset\":\"bad/name\"}",
        "{\"intent\":\"STOP\",\"face\":\"+X\"}"
    }) {
        output.lines.clear();const auto malformed=command("STABILIZATION_COMMAND",bad,6);
        REQUIRE(session.receive(malformed.data(),malformed.size(),s,6,output.sink()).completed==1);
        REQUIRE(output.lines.size()==2&&output.lines[1].find("BAD_PAYLOAD")!=std::string::npos);
    }
}
void stabilization_preflight_requires_control_inputs_and_allows_stop() {
    adcs::StabilizationRequest request{};
    request.intent=adcs::StabilizationIntent::Start;
    request.face=adcs::StabilizationFace::PosZ;
    request.origin_axis=adcs::StabilizationOriginAxis::NegOx;
    std::memcpy(request.pid_preset,"SAFE",5);
    REQUIRE(adcs::stabilization_request_ok(request));
    adcs::StabilizationReadiness ready{};
    REQUIRE(adcs::stabilization_preflight(request,ready)==
            adcs::StabilizationRequestError::CalibrationRequired);
    ready.calibration_applied=true;
    REQUIRE(adcs::stabilization_preflight(request,ready)==
            adcs::StabilizationRequestError::AttitudeUnavailable);
    ready.attitude_valid=true;ready.attitude_age_us=101;ready.max_attitude_age_us=100;
    REQUIRE(adcs::stabilization_preflight(request,ready)==
            adcs::StabilizationRequestError::AttitudeStale);
    ready.attitude_age_us=100;ready.wheel_feedback_valid=false;
    ready.actuator_profile_verified=false;
    REQUIRE(adcs::stabilization_preflight(request,ready)==
            adcs::StabilizationRequestError::ActuatorProfileUnverified);
    ready.actuator_profile_verified=true;ready.requested_preset_active=false;
    REQUIRE(adcs::stabilization_preflight(request,ready)==
            adcs::StabilizationRequestError::PresetNotActive);
    ready.requested_preset_active=true;
    REQUIRE(adcs::stabilization_preflight(request,ready)==adcs::StabilizationRequestError::None);

    adcs::StabilizationRequest stop{};stop.intent=adcs::StabilizationIntent::Stop;
    REQUIRE(adcs::stabilization_request_ok(stop));
    REQUIRE(adcs::stabilization_preflight(stop,{})==adcs::StabilizationRequestError::None);
    adcs::StabilizationStatus idle{};
    REQUIRE(adcs::stabilization_status_ok(idle));
    idle.state=adcs::StabilizationExecutionState::Queued;idle.accepted=true;
    idle.intent=request.intent;idle.face=request.face;idle.origin_axis=request.origin_axis;
    std::memcpy(idle.pid_preset,"SAFE",5);
    REQUIRE(adcs::stabilization_status_ok(idle));
    idle.stabilized=true;
    REQUIRE(!adcs::stabilization_status_ok(idle));
    idle.state=adcs::StabilizationExecutionState::Stabilized;
    REQUIRE(adcs::stabilization_status_ok(idle));
}
struct EstimatorSourcesState {
    EstimatorSourcesSelection selected{};
    int gets = 0;
    int sets = 0;
    bool accept = true;
};
bool get_estimator_sources(void* context, EstimatorSourcesStatus& status) {
    auto& state = *static_cast<EstimatorSourcesState*>(context);
    ++state.gets;
    status = {state.selected.gyro_enabled, false,
              state.selected.magnetometer_enabled, true,
              state.selected.camera_enabled, false, true, "Current applied estimator sources"};
    return true;
}
bool set_estimator_sources(void* context, const EstimatorSourcesSelection& selection,
                           EstimatorSourcesStatus& status, CommandReject& rejection) {
    auto& state = *static_cast<EstimatorSourcesState*>(context);
    ++state.sets;
    if (!state.accept) {
        rejection = CommandReject::NotAllowedNow;
        return false;
    }
    state.selected = selection;
    status = {state.selected.gyro_enabled, false,
              state.selected.magnetometer_enabled, true,
              state.selected.camera_enabled, false, true, "Estimator sources applied"};
    rejection = CommandReject::None;
    return true;
}
void estimator_sources_tmtc_contract_is_strict_and_capability_gated() {
    const auto s = snapshot();
    const auto caps_request = command("GET_CAPABILITIES", "{}");
    {
        Session no_handler; Capture output;
        REQUIRE(no_handler.receive(caps_request.data(), caps_request.size(), s, 0,
                                   output.sink()).completed == 1);
        REQUIRE(output.lines.size() == 2);
        if (output.lines.size() == 2) {
            REQUIRE(output.lines[1].find("GET_ESTIMATOR_SOURCES") == std::string::npos);
            REQUIRE(output.lines[1].find("SET_ESTIMATOR_SOURCES") == std::string::npos);
        }
        output.lines.clear();
        const auto get = command("GET_ESTIMATOR_SOURCES", "{}");
        REQUIRE(no_handler.receive(get.data(), get.size(), s, 1, output.sink()).completed == 1);
        REQUIRE(output.lines.size() == 2);
        REQUIRE(output.lines[0].find("\"accepted\":false") != std::string::npos);
        REQUIRE(output.lines[1].find("\"reason\":\"UNSUPPORTED\"") != std::string::npos);
    }
    EstimatorSourcesState state;
    const EstimatorSourcesHandler handler{&state, get_estimator_sources, set_estimator_sources};
    {
        const EstimatorSourcesHandler partial{&state, get_estimator_sources, nullptr};
        Session partial_session(0, {}, {}, {}, {}, partial); Capture output;
        REQUIRE(!partial_session.estimator_sources_enabled());
        REQUIRE(partial_session.receive(caps_request.data(), caps_request.size(), s, 0,
                                        output.sink()).completed == 1);
        REQUIRE(output.lines.size() == 2);
        if (output.lines.size() == 2)
            REQUIRE(output.lines[1].find("GET_ESTIMATOR_SOURCES") == std::string::npos);
    }
    Session session(0, {}, {}, {}, {}, handler); Capture output;
    REQUIRE(session.estimator_sources_enabled());
    REQUIRE(session.receive(caps_request.data(), caps_request.size(), s, 0,
                            output.sink()).completed == 1);
    REQUIRE(output.lines.size() == 2);
    if (output.lines.size() == 2) {
        REQUIRE(output.lines[1].find("GET_ESTIMATOR_SOURCES") != std::string::npos);
        REQUIRE(output.lines[1].find("SET_ESTIMATOR_SOURCES") != std::string::npos);
    }
    output.lines.clear();
    const auto get = command("GET_ESTIMATOR_SOURCES", "{}", 2);
    REQUIRE(session.receive(get.data(), get.size(), s, 1, output.sink()).completed == 1);
    REQUIRE(state.gets == 1 && state.sets == 0 && output.lines.size() == 2);
    REQUIRE(output.lines[0].find("\"accepted\":true") != std::string::npos);
    REQUIRE(output.lines[1].find("ESTIMATOR_SOURCES_STATUS") != std::string::npos);
    REQUIRE(output.lines[1].find("\"gyro_enabled\":true") != std::string::npos);
    REQUIRE(output.lines[1].find("\"gyro_configurable\":false") != std::string::npos);
    REQUIRE(output.lines[1].find("\"magnetometer_configurable\":true") != std::string::npos);
    REQUIRE(output.lines[1].find("\"camera_configurable\":false") != std::string::npos);
    REQUIRE(output.lines[1].find("\"applied\":true") != std::string::npos);

    output.lines.clear();
    const auto set = command("SET_ESTIMATOR_SOURCES",
        "{\"gyro_enabled\":true,\"magnetometer_enabled\":false,\"camera_enabled\":false}", 3);
    REQUIRE(session.receive(set.data(), set.size(), s, 2, output.sink()).completed == 1);
    REQUIRE(state.sets == 1 && state.selected.gyro_enabled &&
            !state.selected.magnetometer_enabled && !state.selected.camera_enabled);
    REQUIRE(output.lines.size() == 2 && output.lines[0].find("\"accepted\":true") != std::string::npos);
    REQUIRE(output.lines[1].find("ESTIMATOR_SOURCES_STATUS") != std::string::npos);
    REQUIRE(output.lines[1].find("\"magnetometer_enabled\":false") != std::string::npos);

    const std::vector<std::string> invalid = {
        R"({"gyro_enabled":true,"magnetometer_enabled":false})",
        R"({"gyro_enabled":true,"magnetometer_enabled":false,"camera_enabled":false,"extra":1})",
        R"({"gyro_enabled":true,"gyro_enabled":false,"magnetometer_enabled":false,"camera_enabled":false})",
        R"({"gyro_enabled":1,"magnetometer_enabled":false,"camera_enabled":false})",
        R"({"gyro_enabled":true,"magnetometer_enabled":"false","camera_enabled":false})",
        R"({"gyro_enabled":true,"magnetometer_enabled":false,"camera_enabled":null})",
        R"({"gyro_enabled":true,"magnetometer_enabled":false,"camera_enabled":0.0})",
    };
    for (const auto& data : invalid) {
        output.lines.clear();
        const auto malformed = command("SET_ESTIMATOR_SOURCES", data.c_str(), 4);
        REQUIRE(session.receive(malformed.data(), malformed.size(), s, 3, output.sink()).completed == 1);
        REQUIRE(output.lines.size() == 2);
        REQUIRE(output.lines[0].find("\"accepted\":false") != std::string::npos);
        REQUIRE(output.lines[1].find("\"reason\":\"BAD_PAYLOAD\"") != std::string::npos);
    }
    REQUIRE(state.sets == 1);
    for (const auto& data : {std::string(R"({"unexpected":true})"),
                             std::string(R"({"magnetometer_enabled":false})")}) {
        output.lines.clear();
        const auto malformed = command("GET_ESTIMATOR_SOURCES", data.c_str(), 5);
        REQUIRE(session.receive(malformed.data(), malformed.size(), s, 4, output.sink()).completed == 1);
        REQUIRE(output.lines.size() == 2);
        REQUIRE(output.lines[0].find("\"accepted\":false") != std::string::npos);
        REQUIRE(output.lines[1].find("BAD_PAYLOAD") != std::string::npos);
    }
    state.accept = false; output.lines.clear();
    REQUIRE(session.receive(set.data(), set.size(), s, 5, output.sink()).completed == 1);
    REQUIRE(state.sets == 2 && output.lines.size() == 2);
    REQUIRE(output.lines[0].find("\"accepted\":false") != std::string::npos);
    REQUIRE(output.lines[1].find("NOT_ALLOWED_NOW") != std::string::npos);
}
struct CalibrationHandlerState {
    int calls = 0;
    bool accept = true;
    adcs::GroundStationCalibrationTransferV1 received{};
};
bool apply_calibration(void* p, const adcs::GroundStationCalibrationTransferV1& transfer,
                       CommandReject& rejection) {
    auto& state = *static_cast<CalibrationHandlerState*>(p);
    ++state.calls;
    state.received = transfer;
    rejection = state.accept ? CommandReject::None : CommandReject::NotAllowedNow;
    return state.accept;
}
std::string calibration_data() {
    return R"({"schema_version":1,"frame":"CUBE_BODY_SENSOR_TO_BODY_MAGNETIC_NEU","units":"SI","accel_static_correction":"UNCALIBRATED","mag_hard_soft_iron":"UNCALIBRATED","m00":1,"m01":0,"m02":0,"m10":0,"m11":1,"m12":0,"m20":0,"m21":0,"m22":1,"gbx":0.01,"gby":-0.02,"gbz":0.03,"mrx":0.000045,"mry":0,"mrz":-0.000035})";
}
void calibration_command_is_strict_and_gated() {
    const auto s = snapshot();
    const auto data = calibration_data();
    const auto upload = command("APPLY_SENSOR_CALIBRATION", data.c_str());
    {
        Session session; Capture output;
        const auto caps = command("GET_CAPABILITIES", "{}");
        REQUIRE(session.receive(caps.data(), caps.size(), s, 0, output.sink()).completed == 1);
        REQUIRE(output.lines.size() == 2);
        if (output.lines.size() == 2)
            REQUIRE(output.lines[1].find("APPLY_SENSOR_CALIBRATION") == std::string::npos);
        output.lines.clear();
        REQUIRE(session.receive(upload.data(), upload.size(), s, 1, output.sink()).completed == 1);
        REQUIRE(output.lines.size() == 2);
        REQUIRE(output.lines[0].find("\"accepted\":false") != std::string::npos);
        REQUIRE(output.lines[1].find("\"reason\":\"UNSUPPORTED\"") != std::string::npos);
    }
    {
        CalibrationHandlerState state;
        Session session(0, {}, {}, {&state, apply_calibration}); Capture output;
        const auto caps = command("GET_CAPABILITIES", "{}");
        REQUIRE(session.receive(caps.data(), caps.size(), s, 0, output.sink()).completed == 1);
        REQUIRE(output.lines.size() == 2);
        if (output.lines.size() == 2)
            REQUIRE(output.lines[1].find("APPLY_SENSOR_CALIBRATION") != std::string::npos);
        output.lines.clear();
        REQUIRE(session.receive(upload.data(), upload.size(), s, 1, output.sink()).completed == 1);
        REQUIRE(state.calls == 1 && output.lines.size() == 2);
        REQUIRE(output.lines[0].find("\"accepted\":true") != std::string::npos);
        REQUIRE(output.lines[1].find("QUEUED_FOR_OWNER_TASK") != std::string::npos);
        REQUIRE(output.lines[1].find("\"control_authorized\":false") != std::string::npos);
        REQUIRE(std::fabs(state.received.sensor_to_body.m[0][0] - 1.0) < 1e-12);
        REQUIRE(std::fabs(state.received.gyro_bias_sensor_rad_s.y + 0.02) < 1e-12);
        REQUIRE(std::fabs(state.received.magnetic_reference_world_T.x - 45e-6) < 1e-12);
    }
    {
        CalibrationHandlerState state; state.accept = false;
        Session session(0, {}, {}, {&state, apply_calibration}); Capture output;
        REQUIRE(session.receive(upload.data(), upload.size(), s, 1, output.sink()).completed == 1);
        REQUIRE(state.calls == 1 && output.lines.size() == 2);
        REQUIRE(output.lines[0].find("\"accepted\":false") != std::string::npos);
        REQUIRE(output.lines[1].find("NOT_ALLOWED_NOW") != std::string::npos);
    }
    for (const auto& invalid_data : {
             std::string(R"({"schema_version":1})"),
             data.substr(0, data.size() - 1) + R"(,"unexpected":1})",
             data.substr(0, data.find("\"m01\":0")) + R"("m00":1,"m01":0)" + data.substr(data.find("\"m01\":0") + 7),
             data.substr(0, data.find("\"m01\":0")) + R"("m01":0.25)" + data.substr(data.find("\"m01\":0") + 7)}) {
        CalibrationHandlerState state;
        Session session(0, {}, {}, {&state, apply_calibration}); Capture output;
        const auto malformed = command("APPLY_SENSOR_CALIBRATION", invalid_data.c_str());
        REQUIRE(session.receive(malformed.data(), malformed.size(), s, 1, output.sink()).completed == 1);
        REQUIRE(state.calls == 0 && output.lines.size() == 2);
        REQUIRE(output.lines[0].find("\"accepted\":false") != std::string::npos);
        REQUIRE(output.lines[1].find("BAD_PAYLOAD") != std::string::npos);
    }
}
struct WheelRpmState {
    int sets = 0;
    int stops = 0;
    std::uint8_t wheel = 0;
    double rpm = 0.0;
    std::uint16_t feedback_timeout_ms = 500;
};
bool set_wheel_rpm(void* context, std::uint8_t wheel, double rpm, CommandReject& reject) {
    auto& state = *static_cast<WheelRpmState*>(context);
    ++state.sets; state.wheel = wheel; state.rpm = rpm;
    reject = CommandReject::None; return true;
}
bool stop_wheels(void* context, CommandReject& reject) {
    ++static_cast<WheelRpmState*>(context)->stops;
    reject = CommandReject::None; return true;
}
void wheel_rpm_link_lost(void*) {}
const char* wheel_rpm_rejection_detail(void*) { return "CAN_SEND_BUSY"; }
bool reject_wheel_rpm(void*, std::uint8_t, double, CommandReject& reject) {
    reject = CommandReject::NotAllowedNow;
    return false;
}
bool get_feedback_timeout(void* context, std::uint16_t& timeout_ms, CommandReject& reject) {
    timeout_ms = static_cast<WheelRpmState*>(context)->feedback_timeout_ms;
    reject = CommandReject::None;
    return true;
}
bool set_feedback_timeout(void* context, std::uint16_t requested_ms,
                          std::uint16_t& applied_ms, CommandReject& reject) {
    auto& state = *static_cast<WheelRpmState*>(context);
    if (requested_ms < 100 || requested_ms > 1500) {
        reject = CommandReject::OutOfRange;
        return false;
    }
    state.feedback_timeout_ms = applied_ms = requested_ms;
    reject = CommandReject::None;
    return true;
}
struct MoteusConfigState { int reads = 0; std::uint8_t wheel = 0; adcs::MoteusConfigParameter parameter{}; };
bool moteus_config_read(void* context, std::uint8_t wheel,
                        adcs::MoteusConfigParameter parameter,
                        MoteusConfigResult& result, CommandReject& reject) {
    auto& state = *static_cast<MoteusConfigState*>(context);
    ++state.reads; state.wheel = wheel; state.parameter = parameter;
    result.wheel_index = wheel; result.node_id = static_cast<std::uint8_t>(wheel + 10);
    result.bus_index = static_cast<std::uint8_t>(wheel - 1);
    std::strcpy(result.value, "100.0\n");
    reject = CommandReject::None; return true;
}
void moteus_config_query_is_strict_and_read_only() {
    MoteusConfigState state;
    Session session(0, {}, {}, {}, {}, {}, {}, {}, {&state, moteus_config_read});
    Capture output; const auto s = snapshot();
    const auto capabilities = command("GET_CAPABILITIES", "{}");
    REQUIRE(session.receive(capabilities.data(), capabilities.size(), s, 0, output.sink()).completed == 1);
    REQUIRE(output.lines.size() == 2 &&
            output.lines[1].find("GET_MOTEUS_CONFIG") != std::string::npos);
    output.lines.clear();
    const auto request = command("GET_MOTEUS_CONFIG",
        R"({"wheel_index":3,"parameter":"servo.max_velocity"})");
    REQUIRE(session.receive(request.data(), request.size(), s, 0, output.sink()).completed == 1);
    REQUIRE(state.reads == 1 && state.wheel == 3 &&
            state.parameter == adcs::MoteusConfigParameter::MaxVelocity);
    REQUIRE(output.lines.size() == 2);
    if (output.lines.size() == 2) {
        REQUIRE(output.lines[0].find("\"accepted\":true") != std::string::npos);
        REQUIRE(output.lines[1].find("MOTEUS_CONFIG_DATA") != std::string::npos);
        REQUIRE(output.lines[1].find("\"read_only\":true") != std::string::npos);
        REQUIRE(output.lines[1].find("100.0\\n") != std::string::npos);
    }
    output.lines.clear();
    const auto thermal_request = command("GET_MOTEUS_CONFIG",
        R"({"wheel_index":2,"parameter":"servo.enable_motor_temperature"})");
    REQUIRE(session.receive(thermal_request.data(), thermal_request.size(), s, 0, output.sink()).completed == 1);
    REQUIRE(state.reads == 2 && state.wheel == 2 &&
            state.parameter == adcs::MoteusConfigParameter::EnableMotorTemperature);
    REQUIRE(output.lines.size() == 2 && output.lines[0].find("\"accepted\":true") != std::string::npos);
    for (const auto* payload : {
             R"({"wheel_index":0,"parameter":"servo.max_velocity"})",
             R"({"wheel_index":1,"parameter":"servo.max_velocity" ,"other":1})",
             R"({"wheel_index":1,"parameter":"conf set servo.max_velocity 10"})",
             R"({"wheel_index":1})"}) {
        output.lines.clear();
        const auto malformed = command("GET_MOTEUS_CONFIG", payload);
        REQUIRE(session.receive(malformed.data(), malformed.size(), s, 1, output.sink()).completed == 1);
        REQUIRE(state.reads == 2 && output.lines.size() == 2);
        REQUIRE(output.lines[0].find("\"accepted\":false") != std::string::npos);
        REQUIRE(output.lines[1].find("BAD_PAYLOAD") != std::string::npos);
    }
    Session unsupported; Capture denied;
    REQUIRE(unsupported.receive(request.data(), request.size(), s, 0, denied.sink()).completed == 1);
    REQUIRE(denied.lines.size() == 2 && denied.lines[1].find("UNSUPPORTED") != std::string::npos);
}
void wheel_rpm_commands_are_strict_and_capability_gated() {
    const auto s = snapshot();
    WheelRpmState state;
    WheelRpmHandler handler{&state, 3000.0, set_wheel_rpm, stop_wheels, nullptr};
    handler.commandable_wheel_mask = 0x02;
    Session session(0, {}, {}, {}, {}, {}, {}, handler);
    Capture output;
    const auto caps = command("GET_CAPABILITIES", "{}");
    REQUIRE(session.receive(caps.data(), caps.size(), s, 0, output.sink()).completed == 1);
    REQUIRE(output.lines.size() == 2);
    if (output.lines.size() == 2) {
        REQUIRE(output.lines[1].find("SET_WHEEL_RPM") != std::string::npos);
        REQUIRE(output.lines[1].find("STOP_WHEELS") != std::string::npos);
        REQUIRE(output.lines[1].find("\"wheel_rpm\":[-3000.0,3000.0]") != std::string::npos);
        REQUIRE(output.lines[1].find("\"wheel_indices\":[2]") != std::string::npos);
        REQUIRE(output.lines[1].find("\"icd\":\"0.6\"") != std::string::npos);
    }
    output.lines.clear();
    const auto set = command("SET_WHEEL_RPM", R"({"wheel_index":2,"target_rpm":-125.5})");
    REQUIRE(session.receive(set.data(), set.size(), s, 1, output.sink()).completed == 1);
    REQUIRE(state.sets == 1 && state.wheel == 2 && std::fabs(state.rpm + 125.5) < 1e-12);
    REQUIRE(output.lines.size() == 1 && output.lines[0].find("\"accepted\":true") != std::string::npos);
    output.lines.clear();
    for (const auto* bad : {
             R"({"wheel_index":1.0,"target_rpm":50})",
             R"({"wheel_index":4,"target_rpm":50})",
             R"({"wheel_index":1,"target_rpm":50,"unexpected":1})"}) {
        const auto malformed = command("SET_WHEEL_RPM", bad);
        REQUIRE(session.receive(malformed.data(), malformed.size(), s, 2, output.sink()).completed == 1);
        REQUIRE(state.sets == 1);
        REQUIRE(output.lines.size() == 2);
        REQUIRE(output.lines[0].find("\"accepted\":false") != std::string::npos);
        REQUIRE(output.lines[1].find("\"reason\":\"BAD_PAYLOAD\"") != std::string::npos);
        output.lines.clear();
    }
    const auto above_profile = command("SET_WHEEL_RPM", R"({"wheel_index":2,"target_rpm":3000.1})");
    REQUIRE(session.receive(above_profile.data(), above_profile.size(), s, 2, output.sink()).completed == 1);
    REQUIRE(state.sets == 1 && output.lines.size() == 2);
    REQUIRE(output.lines[1].find("\"reason\":\"OUT_OF_RANGE\"") != std::string::npos);
    output.lines.clear();
    const auto stop = command("STOP_WHEELS", "{}");
    REQUIRE(session.receive(stop.data(), stop.size(), s, 3, output.sink()).completed == 1);
    REQUIRE(state.stops == 1 && output.lines.size() == 1);
    Session unsupported; Capture denied;
    REQUIRE(unsupported.receive(set.data(), set.size(), s, 0, denied.sink()).completed == 1);
    REQUIRE(denied.lines.size() == 2);
    REQUIRE(denied.lines[1].find("\"reason\":\"UNSUPPORTED\"") != std::string::npos);
}
void capabilities_report_rpm_stop_on_session_loss() {
    WheelRpmState state;
    WheelRpmHandler handler{&state, 3000.0, set_wheel_rpm, stop_wheels,
                            wheel_rpm_link_lost};
    Session session(0, {}, {}, {}, {}, {}, {}, handler);
    Capture output;
    const auto request = command("GET_CAPABILITIES", "{}");
    REQUIRE(session.receive(request.data(), request.size(), snapshot(), 0,
                            output.sink()).completed == 1);
    REQUIRE(output.lines.size() == 2);
    if (output.lines.size() == 2)
        REQUIRE(output.lines[1].find("\"link_loss_action\":\"STOP\"") !=
                std::string::npos);
}
void wheel_rpm_rejection_includes_bounded_runtime_diagnostic() {
    const auto s = snapshot();
    WheelRpmState state;
    WheelRpmHandler handler{&state, 3000.0, reject_wheel_rpm, stop_wheels,
                            nullptr, 0, 0, nullptr, nullptr,
                            wheel_rpm_rejection_detail};
    Session session(0, {}, {}, {}, {}, {}, {}, handler);
    Capture output;
    const auto request = command("SET_WHEEL_RPM",
                                 R"({"wheel_index":1,"target_rpm":600})");
    REQUIRE(session.receive(request.data(), request.size(), s, 1, output.sink()).completed == 1);
    REQUIRE(output.lines.size() == 2);
    if (output.lines.size() == 2) {
        REQUIRE(output.lines[1].find("\"reason\":\"NOT_ALLOWED_NOW\"") != std::string::npos);
        REQUIRE(output.lines[1].find("\"detail\":\"CAN_SEND_BUSY\"") != std::string::npos);
    }
}
void motor_feedback_timeout_is_reported_and_set_only_through_handler() {
    const auto s = snapshot();
    WheelRpmState state;
    WheelRpmHandler handler{&state, 3000.0, set_wheel_rpm, stop_wheels, nullptr,
                            100, 1500, get_feedback_timeout, set_feedback_timeout};
    Session session(0, {}, {}, {}, {}, {}, {}, handler);
    Capture output;
    const auto caps = command("GET_CAPABILITIES", "{}");
    REQUIRE(session.receive(caps.data(), caps.size(), s, 0, output.sink()).completed == 1);
    REQUIRE(output.lines.size() == 2);
    if (output.lines.size() == 2) {
        REQUIRE(output.lines[1].find("GET_MOTOR_FEEDBACK_TIMEOUT") != std::string::npos);
        REQUIRE(output.lines[1].find("SET_MOTOR_FEEDBACK_TIMEOUT") != std::string::npos);
        REQUIRE(output.lines[1].find("\"motor_feedback_timeout_ms\":[100,1500]") != std::string::npos);
        REQUIRE(output.lines[1].find("\"icd\":\"0.7\"") != std::string::npos);
    }
    output.lines.clear();
    const auto get = command("GET_MOTOR_FEEDBACK_TIMEOUT", "{}");
    REQUIRE(session.receive(get.data(), get.size(), s, 1, output.sink()).completed == 1);
    REQUIRE(output.lines.size() == 2);
    if (output.lines.size() == 2) {
        REQUIRE(output.lines[0].find("\"accepted\":true") != std::string::npos);
        REQUIRE(output.lines[1].find("MOTOR_FEEDBACK_TIMEOUT_STATUS") != std::string::npos);
        REQUIRE(output.lines[1].find("\"timeout_ms\":500") != std::string::npos);
        REQUIRE(output.lines[1].find("\"applied\":false") != std::string::npos);
    }
    output.lines.clear();
    const auto set = command("SET_MOTOR_FEEDBACK_TIMEOUT", R"({"timeout_ms":1250})");
    REQUIRE(session.receive(set.data(), set.size(), s, 2, output.sink()).completed == 1);
    REQUIRE(state.feedback_timeout_ms == 1250 && output.lines.size() == 2);
    if (output.lines.size() == 2) {
        REQUIRE(output.lines[0].find("\"accepted\":true") != std::string::npos);
        REQUIRE(output.lines[1].find("\"timeout_ms\":1250") != std::string::npos);
        REQUIRE(output.lines[1].find("\"applied\":true") != std::string::npos);
    }
    for (const auto* payload : {R"({"timeout_ms":99})", R"({"timeout_ms":1501})",
                                R"({"timeout_ms":500.0})", R"({"timeout_ms":500,"extra":1})"}) {
        output.lines.clear();
        const auto bad = command("SET_MOTOR_FEEDBACK_TIMEOUT", payload);
        REQUIRE(session.receive(bad.data(), bad.size(), s, 3, output.sink()).completed == 1);
        REQUIRE(output.lines.size() == 2 &&
                output.lines[0].find("\"accepted\":false") != std::string::npos);
    }
}
}
int main() {
    framing(); boundaries(); mode_reporting(); publication(); motor_speeds_do_not_require_attitude();
    wifi_link_publication(); raw_sensor_publication();
    motor_diagnostic_publication();motor_poll_timing_without_controller_diagnostics();
    battery_warning_publication();
    sensor_downlinks_are_reserved_responses(); capabilities_advertise_only_present_raw_sensors();
    camera_chunks_are_bounded_and_advertised();
    pid_preset_commands_are_bounded_and_typed();
    capabilities_and_motor_commands();
    motor_pulse_protocol();
    stabilization_command_contract_is_fail_closed_and_truthful();
    stabilization_preflight_requires_control_inputs_and_allows_stop();
    estimator_sources_tmtc_contract_is_strict_and_capability_gated();
    moteus_config_query_is_strict_and_read_only();
    calibration_command_is_strict_and_gated();
    wheel_rpm_commands_are_strict_and_capability_gated();
    capabilities_report_rpm_stop_on_session_loss();
    wheel_rpm_rejection_includes_bounded_runtime_diagnostic();
    motor_feedback_timeout_is_reported_and_set_only_through_handler();
    return failures ? 1 : 0;
}
