#include "adcs/ground_station_calibration_transfer.hpp"
#include <cmath>
#include <cstdio>
#include <limits>

namespace {
using namespace adcs;
int failures = 0;
void check(bool condition, const char* description) {
    if (!condition) { std::fprintf(stderr, "failed: %s\n", description); ++failures; }
}

EstimationPipelineConfig hardware_profile() {
    EstimationPipelineConfig profile;
    constexpr std::uint32_t epoch = 9;
    profile.imu.timing = {DataSource::Hardware, ClockDomain::Monotonic, epoch, 5000, 10000};
    profile.mag.timing = {DataSource::Hardware, ClockDomain::Monotonic, epoch, 12500, 25000};
    profile.estimator = mpu6050_lis3mdl_starting_config(ClockDomain::Monotonic, epoch);
    profile.estimator.gyro_noise_std_rad_s = 0.012;
    profile.estimator.max_gyro_interval_us = 75000;
    profile.estimator.init_duration_us = 2500000;
    profile.estimator.mag_max_time_offset_us = 18000;
    return profile;
}

GroundStationCalibrationTransferV1 transfer() {
    GroundStationCalibrationTransferV1 value;
    // Sensor +X maps to body +Y, sensor +Y maps to body -X, and +Z is fixed.
    value.sensor_to_body.m = {{{0.0, -1.0, 0.0},
                               {1.0,  0.0, 0.0},
                               {0.0,  0.0, 1.0}}};
    value.gyro_bias_sensor_rad_s = {0.01, -0.02, 0.03};
    value.magnetic_reference_world_T = {45.0e-6, 0.0, -35.0e-6};
    return value;
}
}  // namespace

int main() {
    using namespace adcs;
    const auto base = hardware_profile();
    const auto source = transfer();
    AppliedGroundStationCalibration applied;
    CalibrationTransferError error = CalibrationTransferError::BaseConfiguration;
    check(apply_ground_station_calibration(source, base, applied, &error), "valid transfer applies");
    check(error == CalibrationTransferError::None, "success clears error");

    const auto& q = applied.pipeline.imu.sensor_to_body;
    const double root_half = std::sqrt(0.5);
    check(std::abs(q.w - root_half) < 1e-12 && std::abs(q.x) < 1e-12 &&
          std::abs(q.y) < 1e-12 && std::abs(q.z - root_half) < 1e-12,
          "sensor-to-body matrix becomes scalar-first Hamilton quaternion");
    check(std::abs(applied.pipeline.mag.sensor_to_body.w - q.w) < 1e-12 &&
          std::abs(applied.pipeline.mag.sensor_to_body.z - q.z) < 1e-12,
          "same mounting is applied to IMU and magnetometer");
    check(std::abs(applied.pipeline.imu_calibration.gyro_bias_rad_s.x - 0.02) < 1e-12 &&
          std::abs(applied.pipeline.imu_calibration.gyro_bias_rad_s.y - 0.01) < 1e-12 &&
          std::abs(applied.pipeline.imu_calibration.gyro_bias_rad_s.z - 0.03) < 1e-12,
          "sensor-frame gyro bias rotates into body frame exactly once");
    check(applied.pipeline.estimator.heading_reference == HeadingReference::FixedMagneticReference &&
          applied.pipeline.estimator.use_magnetometer &&
          std::abs(applied.pipeline.estimator.magnetic_reference_world.x - 45.0e-6) < 1e-12 &&
          std::abs(applied.pipeline.estimator.magnetic_reference_world.z + 35.0e-6) < 1e-12,
          "magnetic reference uses the documented world frame");
    check(applied.pipeline.estimator.gyro_noise_std_rad_s == base.estimator.gyro_noise_std_rad_s &&
          applied.pipeline.estimator.max_gyro_interval_us == base.estimator.max_gyro_interval_us &&
          applied.pipeline.estimator.init_duration_us == base.estimator.init_duration_us &&
          applied.pipeline.estimator.mag_max_time_offset_us == base.estimator.mag_max_time_offset_us,
          "noise and estimator timing configuration are preserved");
    check(applied.pipeline.imu_calibration.accel_bias_m_s2.x == 0.0 &&
          applied.pipeline.imu_calibration.accel_correction.m[0][0] == 1.0 &&
          applied.pipeline.mag_calibration.hard_iron_T.x == 0.0 &&
          applied.pipeline.mag_calibration.soft_iron_correction.m[0][0] == 1.0,
          "uncalibrated accelerometer and mag corrections use explicit identity placeholders");
    check(applied.accelerometer_static_correction_uncalibrated &&
          applied.magnetometer_hard_soft_iron_uncalibrated && !applied.control_authorized,
          "partial GS transfer is explicitly not control-authorized");
    EstimationPipeline configured(applied.pipeline);
    check(configured.configured(), "converted estimator pipeline passes existing config validation");

    auto unchanged = applied;
    auto invalid = source;
    invalid.schema_version++;
    check(!apply_ground_station_calibration(invalid, base, applied, &error) &&
          error == CalibrationTransferError::Schema &&
          applied.pipeline.estimator.gyro_noise_std_rad_s == unchanged.pipeline.estimator.gyro_noise_std_rad_s,
          "unsupported schema is rejected without modifying output");

    invalid = source;
    invalid.frame = CalibrationTransferFrame::Unknown;
    check(!apply_ground_station_calibration(invalid, base, applied, &error) &&
          error == CalibrationTransferError::Frame, "unknown coordinate convention is rejected");
    invalid = source;
    invalid.units = CalibrationTransferUnit::Unknown;
    check(!apply_ground_station_calibration(invalid, base, applied, &error) &&
          error == CalibrationTransferError::Units, "unknown units are rejected");
    invalid = source;
    invalid.accelerometer_static_correction = CalibrationCoverage::Unknown;
    check(!apply_ground_station_calibration(invalid, base, applied, &error) &&
          error == CalibrationTransferError::Coverage, "unspecified correction coverage is rejected");
    invalid = source;
    invalid.magnetometer_hard_soft_iron = static_cast<CalibrationCoverage>(2);
    check(!apply_ground_station_calibration(invalid, base, applied, &error) &&
          error == CalibrationTransferError::Coverage, "unsupported calibrated-coverage claim is rejected");

    invalid = source;
    invalid.sensor_to_body.m[0][0] = 1.1;
    check(!apply_ground_station_calibration(invalid, base, applied, &error) &&
          error == CalibrationTransferError::Rotation, "non-orthonormal matrix is rejected");
    invalid = source;
    invalid.sensor_to_body.m[0][0] = -1.0; // determinant -1 reflection
    check(!apply_ground_station_calibration(invalid, base, applied, &error) &&
          error == CalibrationTransferError::Rotation, "reflection is rejected as not SO(3)");
    invalid = source;
    invalid.sensor_to_body.m[2][2] = std::numeric_limits<double>::quiet_NaN();
    check(!apply_ground_station_calibration(invalid, base, applied, &error) &&
          error == CalibrationTransferError::Rotation, "non-finite matrix is rejected");

    invalid = source;
    invalid.gyro_bias_sensor_rad_s.x = 0.11;
    check(!apply_ground_station_calibration(invalid, base, applied, &error) &&
          error == CalibrationTransferError::GyroBias, "implausible gyro bias is rejected");
    invalid = source;
    invalid.gyro_bias_sensor_rad_s.y = std::numeric_limits<double>::infinity();
    check(!apply_ground_station_calibration(invalid, base, applied, &error) &&
          error == CalibrationTransferError::GyroBias, "non-finite gyro bias is rejected");
    invalid = source;
    invalid.magnetic_reference_world_T = {0.0, 0.0, 50.0e-6};
    check(!apply_ground_station_calibration(invalid, base, applied, &error) &&
          error == CalibrationTransferError::MagneticReference,
          "vertical-only magnetic reference is rejected");
    invalid = source;
    invalid.magnetic_reference_world_T = {1000.0e-6, 0.0, 0.0};
    check(!apply_ground_station_calibration(invalid, base, applied, &error) &&
          error == CalibrationTransferError::MagneticReference,
          "out-of-range magnetic field is rejected");
    invalid = source;
    invalid.magnetic_reference_world_T.x = std::numeric_limits<double>::quiet_NaN();
    check(!apply_ground_station_calibration(invalid, base, applied, &error) &&
          error == CalibrationTransferError::MagneticReference,
          "non-finite magnetic reference is rejected");

    auto wrong_base = base;
    wrong_base.mag.timing.epoch++;
    check(!apply_ground_station_calibration(source, wrong_base, applied, &error) &&
          error == CalibrationTransferError::BaseConfiguration,
          "inconsistent sensor epochs are rejected");
    return failures ? 1 : 0;
}
