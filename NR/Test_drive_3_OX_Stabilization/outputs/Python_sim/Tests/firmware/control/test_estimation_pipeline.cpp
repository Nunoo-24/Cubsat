#include "adcs/estimation_pipeline.hpp"
#include <cstdio>
namespace {int failures=0;
#define CHECK(x) do {if(!(x)){std::fprintf(stderr,"line %d: %s\n",__LINE__,#x);++failures;}}while(false)
}
int main() {
    using namespace adcs;
    EstimationPipeline invalid(EstimationPipelineConfig{});
    CHECK(!invalid.configured() && invalid.estimate().meta.validity==SampleValidity::Unavailable);
    EstimationPipelineConfig cfg;
    cfg.imu.timing={DataSource::Simulated,ClockDomain::Simulation,3,10000,0};cfg.mag.timing=cfg.imu.timing;
    cfg.imu_calibration=ImuCalibration::identity();cfg.mag_calibration=MagCalibration::identity();
    cfg.imu_calibration.gyro_bias_rad_s={0.01,-0.02,0.03};cfg.imu_calibration.accel_bias_m_s2={1,2,3};
    cfg.mag_calibration.hard_iron_T={3e-6,-4e-6,2e-6};
    cfg.estimator=mpu6050_lis3mdl_starting_config(ClockDomain::Simulation,3);
    cfg.estimator.heading_reference=HeadingReference::FixedMagneticReference;
    cfg.estimator.magnetic_reference_world={25e-6,0,-40e-6};
    EstimationPipeline pipe(cfg);CHECK(pipe.configured());
    for(std::uint64_t t=0;t<=2100000;t+=10000) {
        pipe.process_imu({t,RawReadStatus::Ok,cfg.imu_calibration.gyro_bias_rad_s,{1,2,12.80665}},t);
        pipe.process_mag({t,RawReadStatus::Ok,{28e-6,-4e-6,-38e-6}},t);
    }
    auto estimate=pipe.estimate();
    CHECK(estimate.meta.validity==SampleValidity::Valid && estimate.meta.source==DataSource::Simulated);
    CHECK(estimate.meta.epoch==3 && estimate.meta.timestamp_us==2100000);
    CHECK(rotation_angle_between(estimate.body_to_world,Quaternion::identity())<1e-6);
    CHECK(norm(estimate.body_rate_rad_s)<1e-10); // bias/correction applied once, not twice
    pipe.process_imu({3000000,RawReadStatus::Ok,{},{}},2110000);
    CHECK(pipe.estimate().meta.timestamp_us==2100000); // future data cannot advance the estimate
    pipe.reset(4);CHECK(pipe.estimate().meta.validity==SampleValidity::Unavailable && pipe.estimate().meta.epoch==4);
    auto wrong=cfg;wrong.mag.timing.epoch=9;CHECK(!EstimationPipeline(wrong).configured());
    wrong=cfg;wrong.imu_calibration.valid=false;CHECK(!EstimationPipeline(wrong).configured());
    return failures?1:0;
}
