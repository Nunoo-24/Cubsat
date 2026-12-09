#pragma once

// Pure conversion seam for the Ground Station's three-face estimator
// calibration. This is not a wire parser or a device command. The record is
// deliberately versioned and fixes every unit/frame convention so a future
// TMTC adapter cannot silently reinterpret its vectors.

#include "adcs/estimation_pipeline.hpp"
#include <cmath>
#include <cstdint>

namespace adcs {

inline constexpr std::uint32_t kGroundStationCalibrationSchema = 1;

// The Ground Station calibration wizard defines body axes as the cube's +X,
// +Y, +Z faces. Its heading reference defines world +X as magnetic north,
// +Y as east and +Z as up. This is a local magnetic NEU frame; it is NOT a
// surveyed/geodetic or mission/orbit frame.
enum class CalibrationTransferFrame : std::uint8_t {
    Unknown = 0,
    CubeBodySensorToBody_MagneticNorthEastUpWorld = 1
};
enum class CalibrationTransferUnit : std::uint8_t { Unknown = 0, SI = 1 };
enum class CalibrationCoverage : std::uint8_t { Unknown = 0, Uncalibrated = 1 };

struct GroundStationCalibrationTransferV1 {
    std::uint32_t schema_version = kGroundStationCalibrationSchema;
    CalibrationTransferFrame frame =
        CalibrationTransferFrame::CubeBodySensorToBody_MagneticNorthEastUpWorld;
    CalibrationTransferUnit units = CalibrationTransferUnit::SI;
    CalibrationCoverage accelerometer_static_correction = CalibrationCoverage::Uncalibrated;
    CalibrationCoverage magnetometer_hard_soft_iron = CalibrationCoverage::Uncalibrated;
    Matrix3 sensor_to_body;               // row-major proper rotation, sensor -> cube body
    Vector3 gyro_bias_sensor_rad_s;        // sensor frame, rad/s
    Vector3 magnetic_reference_world_T;    // magnetic north/east/up world, tesla
};

enum class CalibrationTransferError : std::uint8_t {
    None, Schema, Frame, Units, Coverage, Rotation, GyroBias, MagneticReference,
    BaseConfiguration
};

struct AppliedGroundStationCalibration {
    EstimationPipelineConfig pipeline;
    // Identity static accel and mag corrections are explicit placeholders:
    // this wizard did not measure those corrections. This partial transfer
    // must never by itself authorize a closed-loop controller.
    bool accelerometer_static_correction_uncalibrated = true;
    bool magnetometer_hard_soft_iron_uncalibrated = true;
    bool control_authorized = false;
};

namespace calibration_transfer_detail {
inline bool proper_rotation(const Matrix3& matrix) noexcept {
    if (!is_finite(matrix)) return false;
    constexpr double tolerance = 1.0e-5;
    const auto gram = mul(transpose(matrix), matrix);
    for (std::size_t row = 0; row < 3; ++row)
        for (std::size_t column = 0; column < 3; ++column)
            if (std::fabs(gram.m[row][column] - (row == column ? 1.0 : 0.0)) > tolerance)
                return false;
    const double det = adcs::determinant(matrix);
    return std::isfinite(det) && std::fabs(det - 1.0) <= tolerance;
}

inline bool gyro_bias_ok(const Vector3& bias) noexcept {
    // The Ground Station accepts only stationary windows with |gyro| <= 0.08
    // rad/s. Keep a little conversion margin, but reject values inconsistent
    // with that procedure or with a plausible stationary bias.
    return is_finite(bias) && norm(bias) <= 0.1;
}

inline bool magnetic_reference_ok(const Vector3& field) noexcept {
    if (!is_finite(field)) return false;
    const double magnitude = norm(field);
    if (!std::isfinite(magnitude) || magnitude < 5.0e-6 || magnitude > 200.0e-6)
        return false;
    // Same 0.15 horizontal-to-total threshold used by the Ground Station's
    // magnetic-reference constructor; reject a nearly vertical field.
    const double horizontal = std::hypot(field.x, field.y);
    return horizontal / magnitude >= 0.15;
}
}  // namespace calibration_transfer_detail

// On success, output contains the supplied live profile's noise/timing values,
// with only the sensor mounting and measured calibration inputs replaced. The
// Cube estimator will still perform its own stationary initialization; this
// record does not seed the Ground Station's last-sample quaternion.
[[nodiscard]] inline bool apply_ground_station_calibration(
    const GroundStationCalibrationTransferV1& transfer,
    const EstimationPipelineConfig& live_profile,
    AppliedGroundStationCalibration& output,
    CalibrationTransferError* error = nullptr) noexcept {
    using namespace calibration_transfer_detail;
    auto fail = [error](CalibrationTransferError reason) noexcept {
        if (error) *error = reason;
        return false;
    };
    if (transfer.schema_version != kGroundStationCalibrationSchema)
        return fail(CalibrationTransferError::Schema);
    if (transfer.frame != CalibrationTransferFrame::CubeBodySensorToBody_MagneticNorthEastUpWorld)
        return fail(CalibrationTransferError::Frame);
    if (transfer.units != CalibrationTransferUnit::SI)
        return fail(CalibrationTransferError::Units);
    if (transfer.accelerometer_static_correction != CalibrationCoverage::Uncalibrated ||
        transfer.magnetometer_hard_soft_iron != CalibrationCoverage::Uncalibrated)
        return fail(CalibrationTransferError::Coverage);
    if (!proper_rotation(transfer.sensor_to_body))
        return fail(CalibrationTransferError::Rotation);
    if (!gyro_bias_ok(transfer.gyro_bias_sensor_rad_s))
        return fail(CalibrationTransferError::GyroBias);
    if (!magnetic_reference_ok(transfer.magnetic_reference_world_T))
        return fail(CalibrationTransferError::MagneticReference);

    if (live_profile.imu.timing.source != DataSource::Hardware ||
        live_profile.mag.timing.source != DataSource::Hardware ||
        live_profile.imu.timing.clock_domain != live_profile.mag.timing.clock_domain ||
        live_profile.imu.timing.epoch != live_profile.mag.timing.epoch ||
        live_profile.estimator.clock_domain != live_profile.imu.timing.clock_domain ||
        live_profile.estimator.epoch != live_profile.imu.timing.epoch)
        return fail(CalibrationTransferError::BaseConfiguration);

    Quaternion sensor_to_body{};
    if (!try_quaternion_from_rotation_matrix(transfer.sensor_to_body, sensor_to_body))
        return fail(CalibrationTransferError::Rotation);

    AppliedGroundStationCalibration candidate;
    candidate.pipeline = live_profile;
    candidate.pipeline.imu.sensor_to_body = sensor_to_body;
    candidate.pipeline.mag.sensor_to_body = sensor_to_body;

    // The captured gyro bias is in raw sensor axes. S2 mounting happens before
    // S3 bias removal, so rotate it into the body frame exactly once.
    candidate.pipeline.imu_calibration = ImuCalibration::identity();
    candidate.pipeline.imu_calibration.gyro_bias_rad_s =
        rotate(sensor_to_body, transfer.gyro_bias_sensor_rad_s);
    // The wizard has no six-position accelerometer or ellipsoid magnetometer
    // fit. Use valid identity placeholders, while the result flags make the
    // missing corrections explicit and keep this transfer non-authorizing.
    candidate.pipeline.mag_calibration = MagCalibration::identity();
    candidate.pipeline.estimator.use_magnetometer = true;
    candidate.pipeline.estimator.heading_reference = HeadingReference::FixedMagneticReference;
    candidate.pipeline.estimator.magnetic_reference_world = transfer.magnetic_reference_world_T;

    const EstimationPipeline checked_pipeline(candidate.pipeline);
    if (!is_usable(candidate.pipeline.imu_calibration) ||
        !is_usable(candidate.pipeline.mag_calibration) ||
        !checked_pipeline.configured())
        return fail(CalibrationTransferError::BaseConfiguration);

    output = candidate;
    if (error) *error = CalibrationTransferError::None;
    return true;
}

}  // namespace adcs
