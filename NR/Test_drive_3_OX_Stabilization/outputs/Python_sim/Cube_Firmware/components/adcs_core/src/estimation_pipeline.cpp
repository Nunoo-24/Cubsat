#include "adcs/estimation_pipeline.hpp"
namespace adcs {
EstimationPipeline::EstimationPipeline(const EstimationPipelineConfig& c) noexcept
    :imu_(c.imu),mag_(c.mag),imu_calibration_(c.imu_calibration),mag_calibration_(c.mag_calibration),
     estimator_(c.estimator),use_mag_(c.estimator.use_magnetometer) {
    configured_=imu_.configured() && estimator_.config_valid() && is_usable(imu_calibration_) &&
        c.imu.timing.clock_domain==c.estimator.clock_domain && c.imu.timing.epoch==c.estimator.epoch;
    if(use_mag_) configured_=configured_ && mag_.configured() && is_usable(mag_calibration_) &&
        c.mag.timing.source==c.imu.timing.source && c.mag.timing.clock_domain==c.estimator.clock_domain &&
        c.mag.timing.epoch==c.estimator.epoch;
}
bool EstimationPipeline::reconfigure(const EstimationPipelineConfig& config) noexcept {
    EstimationPipeline candidate(config);
    if(!candidate.configured_)return false;
    *this=candidate;
    return true;
}
void EstimationPipeline::reset(std::uint32_t epoch) noexcept {imu_.reset(epoch);mag_.reset(epoch);estimator_.reset(epoch);}
void EstimationPipeline::process_imu(const RawImuReading& input,std::uint64_t now) noexcept {
    if(!configured_)return;
    auto raw=input;if(raw.timestamp_us>now)raw.status=RawReadStatus::BusError;
    estimator_.process_imu(apply_imu_calibration(imu_calibration_,imu_.process(raw).sample));
}
void EstimationPipeline::process_mag(const RawMagReading& input,std::uint64_t now) noexcept {
    if(!configured_ || !use_mag_)return;
    auto raw=input;if(raw.timestamp_us>now)raw.status=RawReadStatus::BusError;
    estimator_.process_mag(apply_mag_calibration(mag_calibration_,mag_.process(raw).sample));
}
Attitude3DEstimate EstimationPipeline::estimate() const noexcept {return configured_?estimator_.estimate():Attitude3DEstimate{};}
} // namespace adcs
