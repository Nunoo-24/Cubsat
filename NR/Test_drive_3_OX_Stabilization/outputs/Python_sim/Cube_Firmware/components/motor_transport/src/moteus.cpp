#include "motor_transport/moteus.hpp"
#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
namespace motor_transport {
namespace {
bool ids(std::uint8_t n,std::uint8_t h) {return n>0 && n<128 && h<128 && n!=h;}
Frame base(std::uint8_t n,std::uint8_t h,bool reply) {
    Frame f;f.id=n|(std::uint32_t(h)<<8)|(reply?0x8000U:0U);f.data.fill(0x50);return f;
}
void floating(Frame& f,std::uint8_t reg,float value) {
    f.data[f.size++]=0x0d;f.data[f.size++]=reg;
    std::uint32_t bits=0;std::memcpy(&bits,&value,4);
    for(unsigned i=0;i<4;++i)f.data[f.size++]=static_cast<std::uint8_t>(bits>>(i*8));
}
void pad(Frame& f) {
    for(const auto n:{8,12,16,20,24,32,48,64})if(f.size<=n){f.size=static_cast<std::uint8_t>(n);return;}
}
}
static_assert(sizeof(float)==4 && std::numeric_limits<float>::is_iec559);
bool query(std::uint8_t n,std::uint8_t h,Frame& out) noexcept {
    if(!ids(n,h))return false;
    auto f=base(n,h,true);f.data[0]=0x11;f.data[1]=0;f.data[2]=0x1d;f.data[3]=2;f.data[4]=0x11;f.data[5]=0x0f;
    f.size=6;out=f;return true;
}
bool query_diagnostics(std::uint8_t n,std::uint8_t h,Frame& out) noexcept {
    if(!ids(n,h))return false;
    auto f=base(n,h,true);
    // Keep read-only wheel polling at the nominal 1 Mbit/s rate while
    // isolating CAN-FD data-phase/BRS errors. Actuator frames retain their
    // existing bitrate-switch behavior; this is only the feedback query.
    f.brs=false;
    // Preserve the control feedback reads, then request read-only registers:
    // 0x003..0x004 torque + measured Q current, 0x00d..0x00e input voltage
    // + controller temperature, and optional 0x00a motor temperature.
    constexpr std::uint8_t bytes[]={0x11,0x00,0x1d,0x02,0x11,0x0f,
                                    0x1e,0x03,0x1e,0x0d,0x1d,0x0a,
                                    0x19,0x81,0x02}; // int32 register 0x101 firmware version
    std::copy(bytes,bytes+sizeof(bytes),f.data.begin());
    f.size=static_cast<std::uint8_t>(sizeof(bytes));pad(f);out=f;return true;
}
bool stop(std::uint8_t n,std::uint8_t h,Frame& out) noexcept {
    if(!ids(n,h))return false;
    auto f=base(n,h,false);f.data[0]=0x01;f.data[1]=0;f.data[2]=0;f.size=3;out=f;return true;
}
bool current(std::uint8_t n,std::uint8_t h,double q,double d,double watchdog,Frame& out) noexcept {
    if(!ids(n,h)||!std::isfinite(q)||!std::isfinite(d)||
       std::abs(q)>std::numeric_limits<float>::max()||
       std::abs(d)>std::numeric_limits<float>::max()||
       !std::isfinite(watchdog)||watchdog<=0||watchdog>0.1)return false;
    const float qf=static_cast<float>(q),df=static_cast<float>(d),timeout=static_cast<float>(watchdog);
    if(!std::isfinite(qf)||!std::isfinite(df)||!std::isfinite(timeout)||timeout<=0)return false;
    auto f=base(n,h,false);f.data[0]=0x01;f.data[1]=0;f.data[2]=9;f.size=3;
    floating(f,0x1c,qf);floating(f,0x1d,df);floating(f,0x27,timeout);pad(f);out=f;return true;
}
bool torque(std::uint8_t n,std::uint8_t h,double u,double limit,double watchdog,Frame& out) noexcept {
    if(!ids(n,h)||!std::isfinite(u)||!std::isfinite(limit)||limit<=0||std::abs(u)>limit||
       limit>std::numeric_limits<float>::max()||!std::isfinite(watchdog)||watchdog<=0||watchdog>1)return false;
    const float timeout=static_cast<float>(watchdog);
    float cap=static_cast<float>(limit);
    if(static_cast<double>(cap)>limit)cap=std::nextafter(cap,0.0F);
    if(!(timeout>0)||!(cap>0))return false;
    auto f=base(n,h,false);f.data[0]=1;f.data[1]=0;f.data[2]=10;f.size=3;
    floating(f,0x20,std::numeric_limits<float>::quiet_NaN()); // protocol sentinel, NOT measurement
    const float applied=std::clamp(static_cast<float>(u),-cap,cap);
    floating(f,0x21,0);floating(f,0x22,applied);
    floating(f,0x23,0);floating(f,0x24,0);floating(f,0x25,cap);
    floating(f,0x26,std::numeric_limits<float>::quiet_NaN());floating(f,0x27,timeout);floating(f,0x2b,0);
    pad(f);out=f;return true;
}
bool velocity(std::uint8_t n,std::uint8_t h,double target,double maximum,
              double acceleration_limit,double torque_limit,double watchdog,
              Frame& out) noexcept {
    if(!ids(n,h)||!std::isfinite(target)||!std::isfinite(maximum)||maximum<=0.0||
       std::abs(target)>maximum||maximum>kMaximumWheelTargetRpm/60.0||
       !std::isfinite(acceleration_limit)||acceleration_limit<=0.0||
       acceleration_limit>std::numeric_limits<float>::max()||
       (!std::isnan(torque_limit) &&
        (!std::isfinite(torque_limit)||torque_limit<=0.0||
         torque_limit>std::numeric_limits<float>::max()))||
       !std::isfinite(watchdog)||watchdog<=0.0||watchdog>0.1)return false;
    const float target_f=static_cast<float>(target);
    float maximum_f=static_cast<float>(maximum);
    const float acceleration_f=static_cast<float>(acceleration_limit);
    const float torque_f=static_cast<float>(torque_limit);
    const float timeout_f=static_cast<float>(watchdog);
    if(!std::isfinite(target_f)||!std::isfinite(maximum_f)||
       !std::isfinite(acceleration_f)||
       !std::isfinite(timeout_f)||maximum_f<=0.0F||acceleration_f<=0.0F||
       timeout_f<=0.0F||(!std::isnan(torque_f)&&torque_f<=0.0F))return false;
    // Keep the command and its equal per-command limit on the same float
    // lattice. Reducing a rounded-up maximum here can turn an exactly-equal
    // target into a false over-limit rejection (for example 900 RPM converted
    // through a 2*pi radians/turn scale). The double inputs were already
    // checked against the hard RPM ceiling above.
    if(std::abs(target_f)>maximum_f)return false;
    auto f=base(n,h,false);f.data[0]=1;f.data[1]=0;f.data[2]=10;f.size=3;
    floating(f,0x20,std::numeric_limits<float>::quiet_NaN());
    floating(f,0x21,target_f);floating(f,0x25,torque_f);
    floating(f,0x27,timeout_f);floating(f,0x28,maximum_f);
    floating(f,0x29,acceleration_f);
    pad(f);out=f;return true;
}
bool wheel_rpm_to_output_turns_s(double rpm,double radians_per_turn,
                                 double& output_turns_s) noexcept {
    if(!std::isfinite(rpm)||std::abs(rpm)>kMaximumWheelTargetRpm||
       !std::isfinite(radians_per_turn)||radians_per_turn==0.0)return false;
    const double result=(rpm*(2.0*std::acos(-1.0)/60.0))/radians_per_turn;
    if(!std::isfinite(result))return false;
    output_turns_s=result;return true;
}
bool decode(const Frame& f,std::uint8_t n,std::uint8_t h,Reply& out) noexcept {
    if(!ids(n,h)||!f.fd||f.id!=(std::uint32_t(n)<<8|h)||f.size>64)return false;
    Reply r;unsigned fields=0;
    for(std::size_t i=0;i<f.size;){
        const auto op=f.data[i++];if(op==0x50)continue;
        if(i>=f.size)return false;
        const auto reg=f.data[i++];
        if(op==0x21 && (reg==0 || reg==0x0f)) {
            if(i>=f.size||f.data[i]>127)return false;
            const unsigned bit=reg==0?1:4;if(fields&bit)return false;fields|=bit;
            if(reg==0)r.mode=f.data[i++];else r.fault=f.data[i++];
        } else if(op==0x2d && reg==2) {
            if((fields&2)||f.size-i<4)return false;
            fields|=2;std::uint32_t bits=0;
            for(unsigned j=0;j<4;++j)bits|=std::uint32_t(f.data[i++])<<(8*j);
            float v=0;std::memcpy(&v,&bits,4);if(!std::isfinite(v))return false;r.output_turns_s=v;
        } else return false; // includes read/write errors and unsupported profile
    }
    if(fields!=7)return false;
    out=r;return true;
}
bool decode_diagnostics(const Frame& f,std::uint8_t n,std::uint8_t h,
                        DiagnosticsReply& out) noexcept {
    if(!ids(n,h)||!f.fd||f.id!=(std::uint32_t(n)<<8|h)||f.size>64)return false;
    DiagnosticsReply result;
    unsigned fields=0;
    auto set_float=[&](std::uint8_t reg,float value)->bool {
        unsigned seen_bit=0;
        std::uint8_t valid_bit=0;
        double* destination=nullptr;
        switch(reg) {
            case 2: seen_bit=1U<<1;destination=&result.control.output_turns_s;break;
            case 3: seen_bit=1U<<3;valid_bit=kDiagTorqueValid;destination=&result.output_torque_nm;break;
            case 4: seen_bit=1U<<4;valid_bit=kDiagQCurrentValid;destination=&result.measured_q_current_a;break;
            case 10: seen_bit=1U<<7;valid_bit=kDiagMotorTemperatureValid;destination=&result.motor_temperature_c;break;
            case 13: seen_bit=1U<<5;valid_bit=kDiagVoltageValid;destination=&result.input_voltage_v;break;
            case 14: seen_bit=1U<<6;valid_bit=kDiagBoardTemperatureValid;destination=&result.board_temperature_c;break;
            default:return false;
        }
        if(fields&seen_bit)return false;
        fields|=seen_bit;
        if(std::isfinite(value)) {
            *destination=static_cast<double>(value);
            result.valid_fields|=valid_bit;
        }
        return true;
    };
    auto varuint=[&](std::size_t& offset,std::uint32_t& value)->bool {
        value=0;unsigned shift=0;
        for(unsigned count=0;count<5&&offset<f.size;++count) {
            const auto byte=f.data[offset++];
            if(shift==28&&(byte&0x7fU)>0x0fU)return false;
            value|=std::uint32_t(byte&0x7fU)<<shift;
            if(!(byte&0x80U))return true;
            shift+=7;
        }
        return false;
    };
    for(std::size_t i=0;i<f.size;) {
        const auto op=f.data[i++];if(op==0x50)continue;
        // Optional int32 reply for the read-only firmware-version register.
        if((op&0xfcU)==0x28U) {
            std::uint32_t count=op&0x03U,start_register=0;
            if((count==0&&!varuint(i,count))||!varuint(i,start_register)||count!=1||
               start_register!=0x101||f.size-i<4||result.firmware_version_valid)
                return false;
            std::uint32_t version=0;
            for(unsigned byte=0;byte<4;++byte)
                version|=std::uint32_t(f.data[i++])<<(8*byte);
            result.firmware_version=version;
            result.firmware_version_valid=true;
            continue;
        }
        // A missing optional firmware register must not invalidate live
        // speed/current/mode feedback on an older controller.
        if(op==0x31) {
            std::uint32_t register_number=0,error_code=0;
            if(!varuint(i,register_number)||!varuint(i,error_code))return false;
            (void)error_code;
            if(register_number==0x101)continue;
            unsigned seen_bit=0;
            switch(register_number) {
                case 3:seen_bit=1U<<3;break;
                case 4:seen_bit=1U<<4;break;
                case 10:seen_bit=1U<<7;break;
                case 13:seen_bit=1U<<5;break;
                case 14:seen_bit=1U<<6;break;
                default:return false;
            }
            if(fields&seen_bit)return false;
            fields|=seen_bit;
            continue;
        }
        if(i>=f.size)return false;
        const auto reg=f.data[i++];
        if(op==0x21&&(reg==0||reg==0x0f)) {
            if(i>=f.size||f.data[i]>127)return false;
            const unsigned bit=reg==0?(1U<<0):(1U<<2);if(fields&bit)return false;fields|=bit;
            if(reg==0)result.control.mode=f.data[i++];else result.control.fault=f.data[i++];
        } else if(op==0x2d&&(reg==2||reg==10)) {
            if(f.size-i<4)return false;
            std::uint32_t bits=0;for(unsigned j=0;j<4;++j)bits|=std::uint32_t(f.data[i++])<<(8*j);
            float value=0;std::memcpy(&value,&bits,4);
            if(!set_float(reg,value))return false;
        } else if(op==0x2e&&(reg==3||reg==13)) {
            if(f.size-i<8)return false;
            for(unsigned offset=0;offset<2;++offset) {
                std::uint32_t bits=0;for(unsigned j=0;j<4;++j)bits|=std::uint32_t(f.data[i++])<<(8*j);
                float value=0;std::memcpy(&value,&bits,4);
                if(!set_float(static_cast<std::uint8_t>(reg+offset),value))return false;
            }
        } else return false;
    }
    constexpr unsigned required_core=(1U<<0)|(1U<<1)|(1U<<2);
    if((fields&required_core)!=required_core||!std::isfinite(result.control.output_turns_s))return false;
    out=result;return true;
}
FeedbackBank::FeedbackBank(const FeedbackConfig& c) noexcept:cfg_(c) {
    configured_=c.reply_timeout_us>0&&c.freshness_timeout_us>0;
    for(std::size_t i=0;i<3;++i){configured_=configured_&&c.buses[i]<3&&ids(c.nodes[i],c.host)&&
        std::isfinite(c.radians_per_turn[i])&&c.radians_per_turn[i]!=0;
        for(std::size_t j=0;j<i;++j)configured_=configured_&&
            (c.nodes[i]!=c.nodes[j]||c.buses[i]!=c.buses[j]);}
}
void FeedbackBank::reset(std::uint32_t epoch) noexcept {
    cfg_.epoch=epoch;pending_={};seen_={};replies_={};diagnostic_replies_={};sent_={};received_={};
}
bool FeedbackBank::expect(std::size_t wheel,std::uint64_t now) noexcept {
    if(!configured_||wheel>=3||pending_[wheel]||(seen_[wheel]&&now<received_[wheel]))return false;
    pending_[wheel]=true;sent_[wheel]=now;return true;
}
bool FeedbackBank::accept(const Frame& f,std::uint64_t now) noexcept {
    return accept_on_bus(0,f,now);
}
bool FeedbackBank::accept_on_bus(std::uint8_t bus,const Frame& f,std::uint64_t now) noexcept {
    if(!configured_)return false;
    for(std::size_t i=0;i<3;++i)if(cfg_.buses[i]==bus&&pending_[i]&&now>=sent_[i]&&now-sent_[i]<=cfg_.reply_timeout_us){
        DiagnosticsReply diagnostic;
        if(!decode_diagnostics(f,cfg_.nodes[i],cfg_.host,diagnostic))continue;
        const Reply& r=diagnostic.control;
        if(!std::isfinite(r.output_turns_s*cfg_.radians_per_turn[i]))return false;
        replies_[i]=r;diagnostic_replies_[i]=diagnostic;received_[i]=now;seen_[i]=true;pending_[i]=false;return true;
    }
    return false;
}
bool FeedbackBank::cancel_pending(std::size_t wheel) noexcept {
    if(wheel>=pending_.size()||!pending_[wheel])return false;
    pending_[wheel]=false;
    return true;
}
bool FeedbackBank::set_freshness_timeout_us(std::uint64_t timeout_us) noexcept {
    if (!configured_ || timeout_us == 0) return false;
    cfg_.freshness_timeout_us = timeout_us;
    return true;
}
adcs::MotorFeedback FeedbackBank::feedback(std::uint64_t now) const noexcept {
    adcs::MotorFeedback out;out.speeds.meta={0,adcs::ClockDomain::Monotonic,adcs::DataSource::Hardware,adcs::SampleValidity::Unavailable,cfg_.epoch};
    out.diagnostics=diagnostics(now);
    if(!configured_)return out;
    bool all_seen=true,all_fresh=true;
    std::uint64_t earliest=std::numeric_limits<std::uint64_t>::max();
    for(std::size_t i=0;i<3;++i){
        out.speeds.sample_valid[i]=seen_[i];
        out.speeds.sample_timestamp_us[i]=seen_[i]?received_[i]:0;
        all_seen=all_seen&&seen_[i];
        if(!seen_[i]){all_fresh=false;continue;}
        earliest=std::min(earliest,received_[i]);
        const bool fresh=now>=received_[i]&&now-received_[i]<=cfg_.freshness_timeout_us;
        all_fresh=all_fresh&&fresh;
        out.speeds.relative_rad_s[i]=replies_[i].output_turns_s*cfg_.radians_per_turn[i];
        if(replies_[i].fault || (replies_[i].mode!=0 && replies_[i].mode!=10))out.fault_mask|=1U<<i;
    }
    if(!all_seen)return out;
    out.speeds.meta.timestamp_us=earliest;
    out.speeds.meta.validity=all_fresh?adcs::SampleValidity::Valid:adcs::SampleValidity::Invalid;
    out.faults_known=all_fresh;
    return out;
}
adcs::MotorDiagnosticSample FeedbackBank::diagnostics(std::uint64_t now) const noexcept {
    adcs::MotorDiagnosticSample out;
    out.meta={0,adcs::ClockDomain::Monotonic,adcs::DataSource::Hardware,
              adcs::SampleValidity::Unavailable,cfg_.epoch};
    if(!configured_)return out;
    bool any_seen=false,any_fresh=false;
    std::uint64_t newest=0;
    for(std::size_t i=0;i<3;++i) {
        out.sample_valid[i]=seen_[i];
        out.sample_timestamp_us[i]=seen_[i]?received_[i]:0;
        if(!seen_[i])continue;
        any_seen=true;
        any_fresh=any_fresh||(now>=received_[i]&&now-received_[i]<=cfg_.freshness_timeout_us);
        newest=std::max(newest,received_[i]);
        out.output_torque_nm[i]=diagnostic_replies_[i].output_torque_nm;
        out.measured_q_current_a[i]=diagnostic_replies_[i].measured_q_current_a;
        out.input_voltage_v[i]=diagnostic_replies_[i].input_voltage_v;
        out.board_temperature_c[i]=diagnostic_replies_[i].board_temperature_c;
        out.motor_temperature_c[i]=diagnostic_replies_[i].motor_temperature_c;
        out.firmware_version[i]=diagnostic_replies_[i].firmware_version;
        out.firmware_version_valid[i]=diagnostic_replies_[i].firmware_version_valid;
        out.valid_fields[i]=diagnostic_replies_[i].valid_fields;
        out.mode[i]=replies_[i].mode;
        out.fault[i]=replies_[i].fault;
    }
    if(any_seen){
        out.meta.timestamp_us=newest;
        out.meta.validity=any_fresh?adcs::SampleValidity::Valid:adcs::SampleValidity::Invalid;
    }
    return out;
}
} // namespace motor_transport
