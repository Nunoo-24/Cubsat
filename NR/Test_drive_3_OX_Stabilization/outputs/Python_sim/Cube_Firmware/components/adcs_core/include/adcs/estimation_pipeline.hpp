#pragma once
// Control-owned composition of the delivered S2/S3 stages, shared by host and
// target. Mounting is applied once by acquisition, static calibration once here.
#include "adcs/attitude_estimator.hpp"
#include "adcs/sensor_acquisition.hpp"
namespace adcs {
struct EstimationPipelineConfig {
    ImuAcquisitionConfig imu;
    MagAcquisitionConfig mag;
    ImuCalibration imu_calibration;
    MagCalibration mag_calibration;
    AttitudeEstimatorConfig estimator;
};
class EstimationPipeline {
public:
    explicit EstimationPipeline(const EstimationPipelineConfig&) noexcept;
    // Replace the full sensor/estimator configuration atomically at the owner
    // task boundary. Invalid candidates leave the running pipeline untouched.
    // The replacement starts with fresh acquisition and estimator history.
    [[nodiscard]] bool reconfigure(const EstimationPipelineConfig&) noexcept;
    void reset(std::uint32_t epoch) noexcept;
    void process_imu(const RawImuReading&,std::uint64_t now_us) noexcept;
    void process_mag(const RawMagReading&,std::uint64_t now_us) noexcept;
    [[nodiscard]] bool configured() const noexcept {return configured_;}
    [[nodiscard]] Attitude3DEstimate estimate() const noexcept;
    [[nodiscard]] EstimatorState state() const noexcept {return estimator_.state();}
private:
    ImuAcquisition imu_;
    MagAcquisition mag_;
    ImuCalibration imu_calibration_;
    MagCalibration mag_calibration_;
    AttitudeEstimator estimator_;
    bool configured_=false,use_mag_=false;
};
} // namespace adcs
