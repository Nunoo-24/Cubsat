#include "motor_transport/mcp_bus.hpp"
#include "motor_transport/mcp_ram_probe.hpp"
#include "motor_transport/moteus_diagnostic.hpp"
#include "motor_transport/spi_device_map.hpp"
#include <cstdio>
#include <cstring>
#include <limits>
#include <cmath>
namespace {
int failed=0;
#define CHECK(x) do{if(!(x)){std::fprintf(stderr,"line %d: %s\n",__LINE__,#x);++failed;}}while(false)
motor_transport::Frame reply(unsigned node) {
    motor_transport::Frame f;f.id=node<<8;f.size=12;
    // Golden reply: mode=10, velocity=2 Hz (float 0x40000000), fault=0.
    const unsigned char bytes[]={0x21,0,10,0x2d,2,0,0,0,0x40,0x21,0x0f,0};
    std::memcpy(f.data.data(),bytes,sizeof(bytes));return f;
}
motor_transport::Frame diagnostics_reply(unsigned node) {
    motor_transport::Frame f;f.id=node<<8;
    auto byte=[&](std::uint8_t value){f.data[f.size++]=value;};
    auto floating=[&](float value){std::uint32_t bits=0;std::memcpy(&bits,&value,4);
        for(unsigned i=0;i<4;++i)byte(static_cast<std::uint8_t>(bits>>(8*i)));};
    byte(0x21);byte(0);byte(10);                 // mode
    byte(0x2d);byte(2);floating(2.0F);           // output velocity
    byte(0x21);byte(0x0f);byte(0);                // fault
    byte(0x2e);byte(3);floating(-0.8F);floating(1.25F); // torque, measured Q current
    byte(0x2e);byte(0x0d);floating(22.6F);floating(32.0F); // voltage, board temp
    byte(0x2d);byte(0x0a);floating(40.0F);       // optional motor temperature
    byte(0x29);byte(0x81);byte(2);               // int32 register 0x101, count encoded in opcode
    byte(0x00);byte(0x02);byte(0x01);byte(0x00); // version 1.2.0
    while(f.size<48)byte(0x50);
    return f;
}
eERRORRESULT fail_init(void*,std::uint8_t,std::uint32_t){return ERR__SPI_COMM_ERROR;}
eERRORRESULT fail_spi(void*,std::uint8_t,std::uint8_t*,std::uint8_t*,std::size_t){return ERR__SPI_COMM_ERROR;}
std::uint32_t clock_ms(){static std::uint32_t ms=0;return ++ms;}
std::array<std::uint8_t,6> last_spi{};
eERRORRESULT golden_spi(void*,std::uint8_t,std::uint8_t* tx,std::uint8_t* rx,std::size_t n){
    if(n!=6)return ERR__SPI_PARAMETER_ERROR;
    std::memcpy(last_spi.data(),tx,6);
    if(rx){rx[2]=0x78;rx[3]=0x56;rx[4]=0x34;rx[5]=0x12;}
    return ERR_NONE;
}
struct RamProbeFixture {
    std::uint32_t value=0x1234abcd;
    std::uint32_t pattern=0xa55a3cc3;
    int reads=0,writes=0;
    int fail_read_at=0,fail_write_at=0;
    bool corrupt_test_pattern=false;
};
bool ram_read(void* context,std::uint16_t,std::uint32_t& value){
    auto& fixture=*static_cast<RamProbeFixture*>(context);
    if(++fixture.reads==fixture.fail_read_at)return false;
    value=fixture.value;return true;
}
bool ram_write(void* context,std::uint16_t,std::uint32_t value){
    auto& fixture=*static_cast<RamProbeFixture*>(context);
    if(++fixture.writes==fixture.fail_write_at)return false;
    fixture.value=fixture.corrupt_test_pattern&&value==fixture.pattern?(value^1U):value;
    return true;
}
}
int main(){
    using namespace motor_transport;
    SpiDeviceMap spi_devices;
    CHECK(spi_devices.register_chip_select(10)==0);
    CHECK(spi_devices.register_chip_select(11)==1);
    CHECK(spi_devices.register_chip_select(12)==2);
    CHECK(spi_devices.size()==3&&!spi_devices.can_register(6));
    CHECK(!spi_devices.can_register(11));
    int selected_cs=-1;
    CHECK(spi_devices.chip_select(0,selected_cs)&&selected_cs==10);
    CHECK(spi_devices.chip_select(1,selected_cs)&&selected_cs==11);
    CHECK(spi_devices.chip_select(2,selected_cs)&&selected_cs==12);
    CHECK(!spi_devices.chip_select(3,selected_cs));
    {
        RamProbeFixture fixture;
        fixture.pattern=0xa55a3cc3;
        auto result=probe_mcp_ram_word(&fixture,ram_read,ram_write,0x7fc,fixture.pattern);
        CHECK(result.status==McpRamProbeStatus::Pass);
        CHECK(result.test_readback==fixture.pattern&&result.restore_readback==0x1234abcd);
        CHECK(fixture.value==0x1234abcd);
    }
    {
        RamProbeFixture fixture;
        fixture.pattern=0xa55a3cc3;fixture.corrupt_test_pattern=true;
        auto result=probe_mcp_ram_word(&fixture,ram_read,ram_write,0x7fc,fixture.pattern);
        CHECK(result.status==McpRamProbeStatus::TestReadbackMismatch);
        CHECK(result.restore_readback==0x1234abcd&&fixture.value==0x1234abcd);
    }
    {
        RamProbeFixture fixture;fixture.fail_read_at=1;
        auto result=probe_mcp_ram_word(&fixture,ram_read,ram_write,0x7fc,0xa55a3cc3);
        CHECK(result.status==McpRamProbeStatus::InitialReadFailed&&fixture.writes==0);
    }
    {
        RamProbeFixture fixture;fixture.fail_write_at=1;
        auto result=probe_mcp_ram_word(&fixture,ram_read,ram_write,0x7fc,0xa55a3cc3);
        CHECK(result.status==McpRamProbeStatus::TestWriteFailed);
        CHECK(result.restore_readback==0x1234abcd&&fixture.value==0x1234abcd);
    }
    {
        RamProbeFixture fixture;fixture.fail_read_at=2;
        auto result=probe_mcp_ram_word(&fixture,ram_read,ram_write,0x7fc,0xa55a3cc3);
        CHECK(result.status==McpRamProbeStatus::TestReadFailed);
        CHECK(result.restore_readback==0x1234abcd&&fixture.value==0x1234abcd);
    }
    {
        RamProbeFixture fixture;fixture.fail_write_at=2;
        auto result=probe_mcp_ram_word(&fixture,ram_read,ram_write,0x7fc,0xa55a3cc3);
        CHECK(result.status==McpRamProbeStatus::RestoreWriteFailed);
        CHECK(fixture.value==0xa55a3cc3);
    }
    {
        RamProbeFixture fixture;fixture.fail_read_at=3;
        auto result=probe_mcp_ram_word(&fixture,ram_read,ram_write,0x7fc,0xa55a3cc3);
        CHECK(result.status==McpRamProbeStatus::RestoreReadFailed);
    }
    {
        RamProbeFixture fixture;fixture.pattern=0xa55a3cc3;fixture.corrupt_test_pattern=true;
        // Force restoration to the wrong value after the pattern test.
        auto write_original=+[](void* context,std::uint16_t address,std::uint32_t value){
            (void)address;
            auto& target=*static_cast<RamProbeFixture*>(context);
            if(++target.writes==2){target.value=value^1U;return true;}
            target.value=value;return true;
        };
        const auto result=probe_mcp_ram_word(&fixture,ram_read,write_original,0x7fc,fixture.pattern);
        CHECK(result.status==McpRamProbeStatus::RestoreReadbackMismatch);
    }
    SpiDeviceMap invalid_spi_devices;
    CHECK(!invalid_spi_devices.can_register(-1)&&!invalid_spi_devices.can_register(49));
    Frame f;CHECK(query(1,0,f));CHECK(f.id==0x8001 && f.size==6);
    CHECK(f.data[0]==0x11 && f.data[2]==0x1d && f.data[5]==0x0f);
    const auto old=f;CHECK(!query(0,0,f));CHECK(f.id==old.id && f.data==old.data);
    CHECK(query_diagnostics(1,0,f));CHECK(f.id==0x8001&&f.size==16);
    const std::uint8_t diagnostic_request[]={0x11,0,0x1d,2,0x11,0x0f,0x1e,3,0x1e,0x0d,0x1d,0x0a};
    CHECK(std::memcmp(f.data.data(),diagnostic_request,sizeof(diagnostic_request))==0);
    const std::uint8_t firmware_version_request[]={0x19,0x81,2};
    CHECK(std::memcmp(f.data.data()+sizeof(diagnostic_request),firmware_version_request,
                      sizeof(firmware_version_request))==0);
    const auto diagnostic_request_saved=f;
    CHECK(!query_diagnostics(1,1,f));CHECK(f.id==diagnostic_request_saved.id&&f.data==diagnostic_request_saved.data);
    CHECK(stop(1,0,f));CHECK(f.size==3 && f.data[0]==1 && f.data[2]==0);
    CHECK(current(1,0,1.2,0.0,0.1,f));
    CHECK(f.id==1 && f.size==24 && f.data[0]==1 && f.data[1]==0 && f.data[2]==9);
    const std::uint8_t historical_q_current[]={0x0d,0x1c,0x9a,0x99,0x99,0x3f};
    CHECK(std::memcmp(f.data.data()+3,historical_q_current,sizeof(historical_q_current))==0);
    const std::uint8_t historical_d_current[]={0x0d,0x1d,0,0,0,0};
    CHECK(std::memcmp(f.data.data()+9,historical_d_current,sizeof(historical_d_current))==0);
    const std::uint8_t historical_watchdog[]={0x0d,0x27,0xcd,0xcc,0xcc,0x3d};
    CHECK(std::memcmp(f.data.data()+15,historical_watchdog,sizeof(historical_watchdog))==0);
    for(unsigned i=21;i<f.size;++i)CHECK(f.data[i]==0x50);
    CHECK(torque(1,0,0.125,0.25,0.1,f));CHECK(f.size==64 && f.data[2]==10);
    // Feedforward register at offset 15: 0.125f = 00 00 00 3e.
    CHECK(f.data[15]==0x0d && f.data[16]==0x22 && f.data[20]==0x3e);
    CHECK(f.data[57]==0x50 && f.data[63]==0x50);
    for(unsigned i=0;i<9;++i){
        CHECK(f.data[3+6*i]==0x0d && f.data[4+6*i]==(i==8?0x2b:0x20+i));
        float value=0;std::memcpy(&value,&f.data[5+6*i],4);
        if(i==0 || i==6)CHECK(std::isnan(value));
        else CHECK(value==(i==2?0.125F:i==5?0.25F:i==7?0.1F:0.0F));
    }
    CHECK(!torque(1,0,1,0.25,0.1,f));CHECK(!torque(1,0,0,0.25,0,f));
    CHECK(velocity(1,0,25.0,50.0,100.0,0.2,0.05,f));
    CHECK(f.id==1&&f.data[0]==1&&f.data[1]==0&&f.data[2]==10&&f.size==48);
    const unsigned velocity_regs[]={0x20,0x21,0x25,0x27,0x28,0x29};
    for(unsigned i=0;i<6;++i){
        CHECK(f.data[3+6*i]==0x0d&&f.data[4+6*i]==velocity_regs[i]);
        float value=0;std::memcpy(&value,&f.data[5+6*i],4);
        if(i==0)CHECK(std::isnan(value));
        else CHECK(value==(i==1?25.0F:i==2?0.2F:i==3?0.05F:i==4?50.0F:100.0F));
    }
    CHECK(velocity(1,0,-50.0,50.0,100.0,0.2,0.1,f));
    // NaN in moteus register 0x025 means use the controller's configured
    // global maximum torque. This is deliberate for the supervised velocity
    // profile; it is not a zero-torque command.
    CHECK(velocity(1,0,20.0,50.0,100.0,
                   std::numeric_limits<double>::quiet_NaN(),0.1,f));
    float global_torque_sentinel=0.0F;
    std::memcpy(&global_torque_sentinel,&f.data[17],sizeof(global_torque_sentinel));
    CHECK(std::isnan(global_torque_sentinel));
    CHECK(!velocity(1,0,50.01,50.0,100,0.2,0.05,f));
    CHECK(!velocity(1,0,0,0,100,0.2,0.05,f));
    CHECK(!velocity(1,0,0,50,0,0.2,0.05,f));
    CHECK(!velocity(1,0,0,50,100,0,0.05,f));
    CHECK(!velocity(1,0,0,50,100,0.2,0.1001,f));
    CHECK(!velocity(1,0,0,50.01,100,0.2,0.05,f));
    CHECK(!velocity(128,0,0,50,100,0.2,0.05,f));
    double output_turns_s=0.0;
    CHECK(wheel_rpm_to_output_turns_s(3000.0,2.0*std::acos(-1.0),output_turns_s));
    CHECK(std::fabs(output_turns_s-50.0)<1e-12);
    CHECK(wheel_rpm_to_output_turns_s(-1500.0,2.0*std::acos(-1.0),output_turns_s));
    CHECK(std::fabs(output_turns_s+25.0)<1e-12);
    CHECK(!wheel_rpm_to_output_turns_s(3000.1,2.0*std::acos(-1.0),output_turns_s));
    CHECK(!wheel_rpm_to_output_turns_s(100.0,0.0,output_turns_s));
    {
        constexpr std::uint8_t stop_stream[]={'t','e','l',' ','s','t','o','p','\n'};
        Frame frame;
        CHECK(diagnostic_write(1,0,kDefaultDiagnosticChannel,stop_stream,
                               sizeof(stop_stream),frame));
        CHECK(frame.id==1&&frame.fd&&frame.extended);
        CHECK(frame.size==12&&frame.data[0]==kDiagnosticClientToServer&&
              frame.data[1]==kDefaultDiagnosticChannel&&frame.data[2]==sizeof(stop_stream));
        CHECK(std::memcmp(&frame.data[3],stop_stream,sizeof(stop_stream))==0);
        CHECK(!diagnostic_write(0,0,1,stop_stream,sizeof(stop_stream),frame));
        CHECK(!diagnostic_write(1,0,1,nullptr,1,frame));
        std::uint8_t oversized[62]{};
        CHECK(!diagnostic_write(1,0,1,oversized,sizeof(oversized),frame));

        CHECK(diagnostic_config_get(1,0,kDefaultDiagnosticChannel,
                                    "servo.max_velocity",frame));
        constexpr char config_get[]="conf get servo.max_velocity\n";
        CHECK(frame.data[0]==kDiagnosticClientToServer&&frame.data[2]==sizeof(config_get)-1);
        CHECK(std::memcmp(&frame.data[3],config_get,sizeof(config_get)-1)==0);
        CHECK(!diagnostic_config_get(1,0,1,"conf set servo.max_velocity 10",frame));
        CHECK(!diagnostic_config_get(1,0,1,"servo.unknown",frame));

        CHECK(diagnostic_poll(1,0,1,48,frame));
        CHECK(frame.id==0x8001&&frame.data[0]==kDiagnosticClientPollServer&&
              frame.data[1]==1&&frame.data[2]==48&&frame.size==8);
        CHECK(!diagnostic_poll(1,0,1,0,frame));

        Frame response;
        response.id=0x0100;
        response.size=12;
        response.data[0]=kDiagnosticServerToClient;
        response.data[1]=1;
        response.data[2]=3;
        response.data[3]='1';response.data[4]='2';response.data[5]='\n';
        for(std::size_t i=6;i<response.size;++i)response.data[i]=0x50;
        std::uint8_t text[8]{};
        std::size_t text_size=0;
        CHECK(diagnostic_decode(response,1,0,1,text,sizeof(text),text_size));
        CHECK(text_size==3&&text[0]=='1'&&text[1]=='2'&&text[2]=='\n');
        CHECK(!diagnostic_decode(response,1,0,2,text,sizeof(text),text_size));
        CHECK(!diagnostic_decode(response,2,0,1,text,sizeof(text),text_size));
        CHECK(!diagnostic_decode(response,1,0,1,text,2,text_size));
        response.fd=false;
        CHECK(!diagnostic_decode(response,1,0,1,text,sizeof(text),text_size));
    }
    Reply r;auto received=reply(1);CHECK(decode(received,1,0,r));CHECK(r.mode==10 && r.output_turns_s==2 && r.fault==0);
    for(unsigned length=0;length<12;++length){received=reply(1);received.size=static_cast<std::uint8_t>(length);CHECK(!decode(received,1,0,r));}
    received=reply(1);received.data[7]=0x80;received.data[8]=0x7f;CHECK(!decode(received,1,0,r)); // infinity
    received=reply(2);CHECK(!decode(received,1,0,r));
    received=reply(1);received.fd=false;CHECK(!decode(received,1,0,r));
    received=reply(1);received.data[10]=0;CHECK(!decode(received,1,0,r)); // duplicate mode
    DiagnosticsReply diagnostics;
    auto diagnostic=diagnostics_reply(1);
    CHECK(decode_diagnostics(diagnostic,1,0,diagnostics));
    CHECK(diagnostics.control.mode==10&&diagnostics.control.fault==0&&diagnostics.control.output_turns_s==2.0);
    CHECK(std::fabs(diagnostics.output_torque_nm+0.8)<1e-6&&diagnostics.measured_q_current_a==1.25);
    CHECK(diagnostics.input_voltage_v==22.6F&&diagnostics.board_temperature_c==32.0&&
          (diagnostics.valid_fields&kDiagMotorTemperatureValid)&&diagnostics.motor_temperature_c==40.0);
    CHECK(diagnostics.firmware_version_valid&&diagnostics.firmware_version==0x010200);
    for(unsigned length=0;length<12;++length){diagnostic=diagnostics_reply(1);diagnostic.size=static_cast<std::uint8_t>(length);CHECK(!decode_diagnostics(diagnostic,1,0,diagnostics));}
    diagnostic=diagnostics_reply(1);diagnostic.size=12;
    CHECK(decode_diagnostics(diagnostic,1,0,diagnostics)&&diagnostics.valid_fields==0);
    for(unsigned length=13;length<22;++length){diagnostic=diagnostics_reply(1);diagnostic.size=static_cast<std::uint8_t>(length);CHECK(!decode_diagnostics(diagnostic,1,0,diagnostics));}
    diagnostic=diagnostics_reply(1);diagnostic.size=22;
    CHECK(decode_diagnostics(diagnostic,1,0,diagnostics)&&
          diagnostics.valid_fields==(kDiagTorqueValid|kDiagQCurrentValid));
    for(unsigned length=23;length<32;++length){diagnostic=diagnostics_reply(1);diagnostic.size=static_cast<std::uint8_t>(length);CHECK(!decode_diagnostics(diagnostic,1,0,diagnostics));}
    diagnostic=diagnostics_reply(1);diagnostic.size=32;
    CHECK(decode_diagnostics(diagnostic,1,0,diagnostics)&&
          diagnostics.valid_fields==(kDiagTorqueValid|kDiagQCurrentValid|kDiagVoltageValid|kDiagBoardTemperatureValid));
    for(unsigned length=33;length<38;++length){diagnostic=diagnostics_reply(1);diagnostic.size=static_cast<std::uint8_t>(length);CHECK(!decode_diagnostics(diagnostic,1,0,diagnostics));}
    diagnostic=diagnostics_reply(1);diagnostic.id=2U<<8;CHECK(!decode_diagnostics(diagnostic,1,0,diagnostics));
    diagnostic=diagnostics_reply(1);diagnostic.fd=false;CHECK(!decode_diagnostics(diagnostic,1,0,diagnostics));
    diagnostic=diagnostics_reply(1);float nan_value=std::numeric_limits<float>::quiet_NaN();
    std::memcpy(&diagnostic.data[18],&nan_value,4);
    CHECK(decode_diagnostics(diagnostic,1,0,diagnostics)&&
          !(diagnostics.valid_fields&kDiagQCurrentValid)); // bad diagnostic does not poison speed/fault
    diagnostic=diagnostics_reply(1);std::memcpy(&diagnostic.data[34],&nan_value,4);
    CHECK(decode_diagnostics(diagnostic,1,0,diagnostics)&&
          !(diagnostics.valid_fields&kDiagMotorTemperatureValid));
    diagnostic=diagnostics_reply(1);diagnostic.data[32]=0x31;diagnostic.data[33]=0x0a;
    diagnostic.data[34]=0;diagnostic.size=35;for(unsigned i=35;i<48;++i)diagnostic.data[i]=0x50;
    CHECK(decode_diagnostics(diagnostic,1,0,diagnostics)&&
          !(diagnostics.valid_fields&kDiagMotorTemperatureValid));
    diagnostic=diagnostics_reply(1);diagnostic.data[12]=0x31;diagnostic.data[13]=3;diagnostic.data[14]=0;
    for(unsigned i=15;i<48;++i)diagnostic.data[i]=0x50;
    diagnostic.size=48;CHECK(decode_diagnostics(diagnostic,1,0,diagnostics)&&
          !(diagnostics.valid_fields&kDiagTorqueValid)); // diagnostic error preserves core feedback
    diagnostic=diagnostics_reply(1);float infinity=std::numeric_limits<float>::infinity();
    std::memcpy(&diagnostic.data[28],&infinity,4);
    CHECK(decode_diagnostics(diagnostic,1,0,diagnostics)&&
          !(diagnostics.valid_fields&kDiagBoardTemperatureValid));
    diagnostic=diagnostics_reply(1);
    diagnostic.data[38]=0x31;diagnostic.data[39]=0x81;diagnostic.data[40]=0x02;
    diagnostic.data[41]=0;for(unsigned i=42;i<48;++i)diagnostic.data[i]=0x50;
    CHECK(decode_diagnostics(diagnostic,1,0,diagnostics)&&!diagnostics.firmware_version_valid&&
          diagnostics.control.mode==10&&(diagnostics.valid_fields&kDiagQCurrentValid));
    diagnostic=diagnostics_reply(1);diagnostic.data[23]=3;CHECK(!decode_diagnostics(diagnostic,1,0,diagnostics)); // duplicate torque/current block
    diagnostic=diagnostics_reply(1);diagnostic.data[0]=0x55;CHECK(!decode_diagnostics(diagnostic,1,0,diagnostics)); // unsupported opcode
    FeedbackBank empty(FeedbackConfig{});CHECK(!empty.expect(0,0));
    FeedbackConfig cfg;cfg.nodes={1,2,3};cfg.radians_per_turn={adcs::kPi*2,-adcs::kPi*2,adcs::kPi*2};cfg.reply_timeout_us=100;cfg.freshness_timeout_us=100;
    FeedbackBank bank(cfg);
    auto duplicate=cfg;duplicate.nodes[2]=1;CHECK(!FeedbackBank(duplicate).expect(0,0));
    CHECK(bank.feedback(0).speeds.meta.validity==adcs::SampleValidity::Unavailable);
    for(unsigned i=0;i<3;++i){CHECK(bank.expect(i,0));CHECK(!bank.expect(i,0));CHECK(bank.accept(reply(i+1),i+1));}
    auto feedback=bank.feedback(4);CHECK(feedback.faults_known && feedback.speeds.meta.source==adcs::DataSource::Hardware);
    CHECK(feedback.speeds.meta.timestamp_us==1 && feedback.speeds.relative_rad_s[1]==-4*adcs::kPi);
    CHECK(feedback.diagnostics.meta.validity==adcs::SampleValidity::Valid&&feedback.diagnostics.valid_fields[0]==0);
    CHECK(!bank.accept(reply(1),5));CHECK(!bank.feedback(102).faults_known);
    FeedbackConfig slow_publication_cfg=cfg;slow_publication_cfg.reply_timeout_us=50;
    slow_publication_cfg.freshness_timeout_us=500'000;
    FeedbackBank slow_publication_bank(slow_publication_cfg);
    for(unsigned i=0;i<3;++i){CHECK(slow_publication_bank.expect(i,0));
        CHECK(slow_publication_bank.accept(reply(i+1),i+1));}
    // A successful sample stays fresh across 100 ms telemetry publication
    // intervals even though the next CAN request deadline is only 50 ms.
    CHECK(slow_publication_bank.feedback(100'000).faults_known);
    CHECK(!slow_publication_bank.feedback(500'002).faults_known);
    FeedbackConfig per_wheel_freshness_cfg=cfg;
    per_wheel_freshness_cfg.freshness_timeout_us=100;
    for(unsigned stale_wheel=0;stale_wheel<3;++stale_wheel){
        FeedbackBank per_wheel_freshness_bank(per_wheel_freshness_cfg);
        for(unsigned i=0;i<3;++i){
            CHECK(per_wheel_freshness_bank.expect(i,0));
            CHECK(per_wheel_freshness_bank.accept(reply(i+1),i+1));
        }
        // Refresh both other controllers; the selected wheel alone must make
        // the combined three-wheel feedback unusable after its age limit.
        for(unsigned wheel=0;wheel<3;++wheel){
            if(wheel==stale_wheel)continue;
            CHECK(per_wheel_freshness_bank.expect(wheel,90));
            CHECK(per_wheel_freshness_bank.accept(reply(wheel+1),91+wheel));
        }
        const auto one_wheel_stale=per_wheel_freshness_bank.feedback(105);
        CHECK(one_wheel_stale.speeds.sample_valid[0]&&one_wheel_stale.speeds.sample_valid[1]&&
              one_wheel_stale.speeds.sample_valid[2]);
        CHECK(one_wheel_stale.speeds.sample_timestamp_us[stale_wheel]==stale_wheel+1);
        CHECK(one_wheel_stale.speeds.meta.validity==adcs::SampleValidity::Invalid&&
              !one_wheel_stale.faults_known);
        CHECK(per_wheel_freshness_bank.expect(stale_wheel,104));
        CHECK(per_wheel_freshness_bank.accept(reply(stale_wheel+1),105));
        const auto all_wheels_fresh=per_wheel_freshness_bank.feedback(105);
        CHECK(all_wheels_fresh.speeds.meta.validity==adcs::SampleValidity::Valid&&
              all_wheels_fresh.faults_known);
    }
    CHECK(bank.expect(0,4));received=reply(1);received.data[11]=33;CHECK(bank.accept(received,5));
    CHECK(bank.feedback(6).fault_mask==1);bank.reset(7);CHECK(bank.feedback(0).speeds.meta.epoch==7);
    CHECK(bank.expect(0,10));CHECK(!bank.accept(reply(1),9));CHECK(!bank.accept(reply(1),111));
    CHECK(!bank.expect(0,112)); // expired transaction requires explicit reset
    FeedbackBank diagnostic_bank(cfg);
    for(unsigned i=0;i<3;++i){CHECK(diagnostic_bank.expect(i,0));
        CHECK(diagnostic_bank.accept(diagnostics_reply(i+1),i+1));}
    const auto diagnostic_feedback=diagnostic_bank.feedback(4);
    CHECK(diagnostic_feedback.diagnostics.meta.validity==adcs::SampleValidity::Valid);
    CHECK(diagnostic_feedback.diagnostics.valid_fields[1]==adcs::kMotorDiagKnownMask);
    CHECK(diagnostic_feedback.diagnostics.measured_q_current_a[2]==1.25);
    CHECK(diagnostic_feedback.diagnostics.firmware_version_valid[2]&&
          diagnostic_feedback.diagnostics.firmware_version[2]==0x010200);
    CHECK(diagnostic_feedback.diagnostics.mode[0]==10&&diagnostic_feedback.diagnostics.fault[0]==0);
    const auto stale_diagnostics=diagnostic_bank.diagnostics(500004);
    CHECK(stale_diagnostics.meta.validity==adcs::SampleValidity::Invalid&&
          stale_diagnostics.sample_valid[0]&&stale_diagnostics.sample_timestamp_us[0]==1);
    McpBus bus;CHECK(bus.send(f)==BusResult::NotReady && bus.receive(f)==BusResult::NotReady);
    MCP251XFD device{};MCP251XFD_Config config{};CHECK(!bus.begin(device,config));
    device.fnSPI_Init=fail_init;device.fnSPI_Transfer=fail_spi;device.fnGetCurrentms=clock_ms;
    device.SPIClockSpeed=1000000;config.XtalFreq=40000000;config.SysclkConfig=MCP251XFD_SYSCLK_IS_CLKIN;
    config.NominalBitrate=1000000;config.DataBitrate=5000000;CHECK(!bus.begin(device,config));
    CHECK(bus.send(f)==BusResult::NotReady);
    device.fnSPI_Transfer=golden_spi;device.DriverConfig=MCP251XFD_DRIVER_NORMAL_USE;
    CHECK(MCP251XFD_WriteSFR32(&device,0xe08,0x12345678)==ERR_NONE);
    CHECK(last_spi[0]==0x2e && last_spi[1]==0x08 && last_spi[2]==0x78 && last_spi[5]==0x12);
    std::uint32_t value=0;CHECK(MCP251XFD_ReadSFR32(&device,0xe08,&value)==ERR_NONE && value==0x12345678);
    CHECK(last_spi[0]==0x3e && last_spi[1]==0x08);
    for(const std::uint32_t hz:{20000000U,40000000U}){
        MCP251XFD_BitTimeConfig timing{};
        CHECK(MCP251XFD_CalculateBitTimeConfiguration(hz,1000000,5000000,&timing)==ERR_NONE);
        CHECK(hz/((timing.NBRP+1U)*(timing.NTSEG1+timing.NTSEG2+3U))==1000000);
        CHECK(hz/((timing.DBRP+1U)*(timing.DTSEG1+timing.DTSEG2+3U))==5000000);
    }
    return failed?1:0;
}
