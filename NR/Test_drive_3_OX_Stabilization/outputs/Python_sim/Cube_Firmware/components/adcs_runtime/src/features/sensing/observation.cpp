#include "adcs_runtime/observation.hpp"
#include <limits>

// Polls local producers, updates the battery warning and publishes a task-safe snapshot.
namespace adcs_runtime {
namespace {
void increment(std::uint32_t& value) noexcept {
    if(value<std::numeric_limits<std::uint32_t>::max())++value;
}
void record_read_timing(adcs::SensorReadTimingDiagnostics& timing,
                        std::uint64_t start_us,std::uint64_t end_us) noexcept {
    if(end_us<start_us)return;
    const auto duration=end_us-start_us;
    if(timing.calls<std::numeric_limits<std::uint64_t>::max())++timing.calls;
    if(timing.total_us<=std::numeric_limits<std::uint64_t>::max()-duration)
        timing.total_us+=duration;
    else timing.total_us=std::numeric_limits<std::uint64_t>::max();
    timing.max_us=std::max(timing.max_us,duration);
}
adcs::SensorReadCode read_code(adcs::RawReadStatus status) noexcept {
    switch(status){
        case adcs::RawReadStatus::Ok:return adcs::SensorReadCode::Ok;
        case adcs::RawReadStatus::NotReady:return adcs::SensorReadCode::NotReady;
        case adcs::RawReadStatus::BusError:return adcs::SensorReadCode::BusError;
    }
    return adcs::SensorReadCode::NoSample;
}
void record_read(adcs::SensorChannelDiagnostics& channel,adcs::RawReadStatus status) noexcept {
    channel.last_read=read_code(status);
    if(status==adcs::RawReadStatus::Ok)increment(channel.samples);
    else if(status==adcs::RawReadStatus::NotReady)increment(channel.not_ready);
    else increment(channel.bus_errors);
}
}
bool Observation::reconfigure(const adcs::EstimationPipelineConfig& config) noexcept {
    if(!pipeline_.reconfigure(config))return false;
    raw_source_=config.imu.timing.source;
    raw_clock_=config.imu.timing.clock_domain;
    raw_epoch_=config.imu.timing.epoch;
    attitude_={};raw_imu_={};raw_mag_={};
    return true;
}
bool Observation::poll(std::uint64_t now) noexcept {
    if(!periodic_.begin(now))return false;
    if(producers_.battery&&now>=next_battery_read_us_){
        next_battery_read_us_=now+100000;
        const auto raw=producers_.battery(producers_.context,now);
        const auto status=battery_monitor_.process(raw);
        if(low_battery_critical_.update(status)) critical_shutdown_request_=true;
        if(low_battery_warning_.update(status)){
            low_battery_beep_request_=true;
            increment(battery_.warning_entry_count);
        }
        battery_.meta=status.meta;
        battery_.voltage_V=status.voltage_V;
        battery_.raw_voltage_V=status.raw_voltage_V;
        battery_.event=static_cast<std::uint8_t>(status.event);
        battery_.available=status.meta.validity==adcs::SampleValidity::Valid;
        battery_.low_warning=low_battery_warning_.warning();
        battery_.critical_shutdown=low_battery_critical_.critical();
        battery_.critical_shutdown_request_pending=critical_shutdown_request_;
        battery_.motion_safe=battery_.available&&
            battery_.voltage_V>adcs::kLowBatteryCriticalPack_V&&
            !battery_.critical_shutdown&&!critical_shutdown_request_;
        battery_.warning_assert_pending=low_battery_warning_.assert_pending();
        battery_.warning_assert_elapsed_ms=low_battery_warning_.assert_elapsed_ms(status.meta.timestamp_us);
        battery_.adc_pin_valid=raw.ok&&std::isfinite(raw.pin_mV);
        battery_.adc_pin_mV=battery_.adc_pin_valid?raw.pin_mV:0.0;
        auto& channel=producers_.sensor_diagnostics.battery;
        if(status.event==adcs::BatteryEvent::Accepted){
            channel.last_read=adcs::SensorReadCode::Ok;increment(channel.samples);
        }else if(status.event==adcs::BatteryEvent::ReadError){
            channel.last_read=adcs::SensorReadCode::BusError;increment(channel.bus_errors);
        }else if(status.event==adcs::BatteryEvent::NotConfigured){
            channel.last_read=adcs::SensorReadCode::NoSample;
        }else{
            channel.last_read=adcs::SensorReadCode::Invalid;increment(channel.invalid);
        }
    }
    if(producers_.mag){
        const auto read_start=producers_.monotonic_now_us?
            producers_.monotonic_now_us(producers_.context):0;
        const auto raw=producers_.mag(producers_.context,now);
        if(producers_.monotonic_now_us)
            record_read_timing(producers_.sensor_diagnostics.observation_timing.magnetometer_read,
                               read_start,producers_.monotonic_now_us(producers_.context));
        record_read(producers_.sensor_diagnostics.magnetometer,raw.status);
        if(raw.status!=adcs::RawReadStatus::NotReady)pipeline_.process_mag(raw,now);
        if(raw.status==adcs::RawReadStatus::Ok){
            raw_mag_.meta={raw.timestamp_us,raw_clock_,raw_source_,adcs::SampleValidity::Valid,raw_epoch_};
            raw_mag_.field_T_sensor=raw.field_T;
        }}
    if(producers_.imu){
        const auto read_start=producers_.monotonic_now_us?
            producers_.monotonic_now_us(producers_.context):0;
        const auto raw=producers_.imu(producers_.context,now);
        if(producers_.monotonic_now_us)
            record_read_timing(producers_.sensor_diagnostics.observation_timing.imu_read,
                               read_start,producers_.monotonic_now_us(producers_.context));
        record_read(producers_.sensor_diagnostics.imu,raw.status);
        if(raw.status!=adcs::RawReadStatus::NotReady)pipeline_.process_imu(raw,now);
        if(raw.status==adcs::RawReadStatus::Ok){
            raw_imu_.meta={raw.timestamp_us,raw_clock_,raw_source_,adcs::SampleValidity::Valid,raw_epoch_};
            raw_imu_.gyro_rad_s_sensor=raw.gyro_rad_s;
            raw_imu_.specific_force_m_s2_sensor=raw.specific_force_m_s2;
        }}
    attitude_=pipeline_.estimate();
    if(producers_.motor)motor_=producers_.motor(producers_.context,now);
    return true;
}
adcs::TelemetrySnapshot Observation::snapshot(std::uint64_t now) const noexcept {
    auto result=adcs::make_telemetry_snapshot(now/1000,adcs::OperatingMode::Standby,
                                              attitude_,motor_.speeds,motor_.diagnostics);
    result.raw_imu=raw_imu_;result.raw_mag=raw_mag_;
    result.battery=battery_;
    result.sensor_diagnostics=producers_.sensor_diagnostics;
    auto& timing=result.sensor_diagnostics.observation_timing;
    timing.period_us=static_cast<std::uint32_t>(std::min<std::uint64_t>(
        period_us_,std::numeric_limits<std::uint32_t>::max()));
    const auto& stats=periodic_.stats();
    timing.starts=stats.starts;timing.skipped=stats.skipped;
    timing.max_lateness_us=stats.max_lateness_us;
    timing.max_duration_us=stats.max_duration_us;
    timing.overruns=stats.overruns;timing.clock_fault=stats.clock_fault;
    if(periodic_.stats().clock_fault){result.attitude.meta.validity=adcs::SampleValidity::Invalid;
        result.wheels.meta.validity=adcs::SampleValidity::Invalid;}
    return result;
}
} // namespace adcs_runtime
