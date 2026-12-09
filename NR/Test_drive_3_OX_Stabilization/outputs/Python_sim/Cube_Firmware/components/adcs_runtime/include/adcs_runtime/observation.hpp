#pragma once
#include "adcs_runtime/periodic.hpp"
#include "adcs/estimation_pipeline.hpp"
#include "adcs/telemetry_snapshot.hpp"
#include "adcs/actuator.hpp"
#include "adcs/battery_monitor.hpp"
namespace adcs_runtime {
struct Producers {
    void* context=nullptr;
    adcs::RawImuReading (*imu)(void*,std::uint64_t)=nullptr;
    adcs::RawMagReading (*mag)(void*,std::uint64_t)=nullptr;
    adcs::MotorFeedback (*motor)(void*,std::uint64_t)=nullptr;
    adcs::BatteryReading (*battery)(void*,std::uint64_t)=nullptr;
    adcs::BatteryConfig battery_config{};
    adcs::SensorDiagnostics sensor_diagnostics{};
    std::uint64_t (*monotonic_now_us)(void*)=nullptr;
};
// Observational Standby runtime. Reuses the actual S2/S3 pipeline; no truth input,
// mode actions, fictitious calibrated configuration or physical torque path.
class Observation {
public:
    Observation(const adcs::EstimationPipelineConfig& config,Producers producers,std::uint64_t period_us) noexcept
        :pipeline_(config),producers_(producers),periodic_(period_us),
         battery_monitor_(producers.battery_config),
         period_us_(period_us),
         raw_source_(config.imu.timing.source),raw_clock_(config.imu.timing.clock_domain),
         raw_epoch_(config.imu.timing.epoch){}
    bool poll(std::uint64_t now) noexcept;
    bool take_low_battery_beep_request() noexcept {
        const bool requested = low_battery_beep_request_;
        low_battery_beep_request_ = false;
        return requested;
    }
    bool take_critical_shutdown_request() noexcept {
        return critical_shutdown_request_;
    }
    void acknowledge_critical_shutdown() noexcept {
        critical_shutdown_request_ = false;
        battery_.critical_shutdown_request_pending = false;
        battery_.motion_safe = battery_.available &&
            battery_.voltage_V > adcs::kLowBatteryCriticalPack_V &&
            !battery_.critical_shutdown;
    }
    [[nodiscard]] bool battery_motion_safe() const noexcept {
        return battery_.available && battery_.voltage_V > adcs::kLowBatteryCriticalPack_V &&
               !battery_.critical_shutdown && !critical_shutdown_request_;
    }
    void update_buzzer_diagnostics(const adcs::BatteryBuzzerDiagnostics& diagnostics) noexcept {
        battery_.buzzer = diagnostics;
    }
    // Call only from the observation owner task. Clears the prior estimate and
    // raw sample cache after a validated config replaces the estimator.
    bool reconfigure(const adcs::EstimationPipelineConfig& config) noexcept;
    void finish(std::uint64_t now) noexcept {periodic_.finish(now);}
    adcs::TelemetrySnapshot snapshot(std::uint64_t now) const noexcept;
    adcs::MotorFeedback motor_feedback() const noexcept {return motor_;}
    const TimingStats& timing() const noexcept {return periodic_.stats();}
    bool estimator_configured() const noexcept {return pipeline_.configured();}
private:
    adcs::EstimationPipeline pipeline_;
    Producers producers_;
    Periodic periodic_;
    adcs::BatteryMonitor battery_monitor_;
    adcs::LowBatteryWarning low_battery_warning_;
    adcs::LowBatteryCritical low_battery_critical_;
    adcs::Attitude3DEstimate attitude_;
    adcs::MotorFeedback motor_;
    adcs::RawImuTelemetry raw_imu_;
    adcs::RawMagTelemetry raw_mag_;
    adcs::BatteryTelemetry battery_;
    bool low_battery_beep_request_ = false;
    bool critical_shutdown_request_ = false;
    std::uint64_t next_battery_read_us_=0;
    std::uint64_t period_us_=0;
    adcs::DataSource raw_source_=adcs::DataSource::Fixture;
    adcs::ClockDomain raw_clock_=adcs::ClockDomain::Monotonic;
    std::uint32_t raw_epoch_=0;
};
} // namespace adcs_runtime
