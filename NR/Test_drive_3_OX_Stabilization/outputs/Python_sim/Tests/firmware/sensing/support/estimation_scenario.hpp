#pragma once

// HOST-ONLY evaluation harness for S3. Chains the real pipeline
//     simulated raw readings (S2 models, or a recorded log)
//  -> acquisition (S2) -> static calibration (S3) -> AttitudeEstimator (S3)
// and compares the estimate with INDEPENDENT truth that only this harness and
// the sensor models see. Nothing here is firmware.

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <vector>

#include "adcs/attitude_estimator.hpp"
#include "adcs/rotation_math.hpp"
#include "adcs/sensor_acquisition.hpp"
#include "adcs/sensor_calibration.hpp"
#include "adcs/simulated_sensors.hpp"
#include "sensor_log.hpp"
#include "sensor_simulation.hpp"

namespace sensing_support {

// ---------------------------------------------------------------------------
// Simulated calibration procedure (what the team would do on the bench)
// ---------------------------------------------------------------------------

struct CalibrationOutcome {
    bool ok = false;
    adcs::ImuCalibration imu;
    adcs::MagCalibration mag;
    adcs::SixPositionReport six;
    adcs::EllipsoidFitResult fit;
};

// 1. Six faces, 2 s each at 200 Hz, through the acquisition stage (body axes).
// 2. Magnetometer: 600 readings at varied attitudes ("turn the cube through as
//    many orientations as possible"), ellipsoid fit.
// The gyro static bias is left at zero: the estimator measures the turn-on bias
// in its own stationary initialization window.
inline CalibrationOutcome simulate_calibration(const adcs::SimulatedImuConfig& imu_cfg,
                                               const adcs::SimulatedMagConfig& mag_cfg,
                                               const adcs::ImuAcquisitionConfig& imu_acq_cfg,
                                               const adcs::MagAcquisitionConfig& mag_acq_cfg, std::uint64_t seed,
                                               double target_field_magnitude) {
    CalibrationOutcome out;
    adcs::SimulatedImu imu(imu_cfg, derived_seed(seed, 20));
    adcs::SimulatedMagnetometer mag(mag_cfg, derived_seed(seed, 21));
    adcs::ImuAcquisition imu_acq(imu_acq_cfg);
    adcs::MagAcquisition mag_acq(mag_acq_cfg);
    const adcs::Quaternion faces[6] = {
        adcs::quaternion_from_euler(0, -adcs::kPi / 2, 0), adcs::quaternion_from_euler(0, adcs::kPi / 2, 0),
        adcs::quaternion_from_euler(adcs::kPi / 2, 0, 0),  adcs::quaternion_from_euler(-adcs::kPi / 2, 0, 0),
        adcs::Quaternion::identity(),                      adcs::quaternion_from_euler(adcs::kPi, 0, 0)};
    adcs::SixPositionInput six;
    std::uint64_t t = 1000;
    for (std::size_t f = 0; f < 6; ++f) {
        adcs::VectorStatistics stats;
        adcs::SensorTruth truth;
        truth.body_to_world = faces[f];
        for (int i = 0; i < 400; ++i) {
            truth.timestamp_us = t;
            t += 5000;
            const adcs::ImuAcquisitionResult r = imu_acq.process(imu.measure(truth));
            if (r.event == adcs::AcquisitionEvent::Accepted) {
                (void)stats.add(r.sample.specific_force_m_s2);
            }
        }
        six.mean_m_s2[f] = stats.mean();
        six.present[f] = stats.count() > 100;
    }
    out.imu = adcs::ImuCalibration::identity();
    if (!adcs::calibrate_accel_six_position(six, adcs::kStandardGravity, out.imu, out.six)) {
        return out;
    }
    adcs::DeterministicRandom r(derived_seed(seed, 22));
    std::vector<adcs::Vector3> field;
    for (int i = 0; i < 600; ++i) {
        adcs::SensorTruth truth;
        truth.timestamp_us = t;
        t += 12500;
        adcs::Vector3 axis{r.standard_normal(), r.standard_normal(), r.standard_normal()};
        adcs::Vector3 unit;
        (void)adcs::try_normalize(axis, unit);
        truth.body_to_world = adcs::quaternion_from_rotation_vector(adcs::scale(unit, r.uniform(0.0, adcs::kPi)));
        const adcs::MagAcquisitionResult m = mag_acq.process(mag.measure(truth));
        if (m.event == adcs::AcquisitionEvent::Accepted) {
            field.push_back(m.sample.field_T);
        }
    }
    adcs::EllipsoidFitConfig fc;
    fc.target_radius = target_field_magnitude;
    if (!adcs::fit_ellipsoid(field.data(), field.size(), fc, out.fit)) {
        return out;
    }
    out.mag = adcs::mag_calibration_from_fit(out.fit);
    out.ok = out.mag.valid && adcs::is_usable(out.imu);
    return out;
}

// ---------------------------------------------------------------------------
// Estimation run and error metrics
// ---------------------------------------------------------------------------

struct EstimationRunConfig {
    adcs::ImuAcquisitionConfig imu_acquisition;
    adcs::MagAcquisitionConfig mag_acquisition;
    adcs::ImuCalibration imu_calibration = adcs::ImuCalibration::identity();
    adcs::MagCalibration mag_calibration = adcs::MagCalibration::identity();
    adcs::AttitudeEstimatorConfig estimator;
    // Errors are evaluated from this time on (after initialization/convergence).
    std::uint64_t evaluation_start_us = 0;
    // Magnetometer samples at or after this time are withheld (drift test).
    std::uint64_t mag_off_from_us = std::numeric_limits<std::uint64_t>::max();
};

struct ErrorRow {
    std::uint64_t t_us = 0;
    bool valid = false;
    double total_deg = 0.0;
    double tilt_deg = 0.0;
    double heading_deg = 0.0;  // signed rotation about world up, estimate relative to truth
    double sigma_deg = 0.0;    // estimator's own 1-sigma attitude uncertainty
};

struct EstimationRunResult {
    bool initialized = false;
    std::uint64_t first_valid_us = 0;
    std::uint32_t evaluated = 0;
    std::uint32_t invalid_after_start = 0;
    double max_total_deg = 0.0;
    double rms_total_deg = 0.0;
    double max_tilt_deg = 0.0;
    double max_heading_deg = 0.0;
    // Least-squares slope of the heading error over the magnetometer-off window
    // (deg/min); 0 when that window is empty.
    double heading_drift_deg_per_min = 0.0;
    double max_sigma_deg = 0.0;
    adcs::EstimatorDiagnostics diagnostics;
    adcs::AcquisitionCounters imu_counters;
    adcs::AcquisitionCounters mag_counters;
    std::vector<ErrorRow> rows;
};

// Rotation of world frame W' (estimator) relative to truth world W for the
// InitialHeading convention: W' = Rz(initial_yaw - yaw_truth(t_init)) W.
inline adcs::Quaternion initial_heading_alignment(const adcs::AttitudeEstimatorConfig& cfg,
                                                  const adcs::Quaternion& truth_at_init) {
    if (cfg.heading_reference == adcs::HeadingReference::FixedMagneticReference) {
        return adcs::Quaternion::identity();
    }
    const double yaw = adcs::euler_from_quaternion(truth_at_init).yaw_rad;
    return adcs::quaternion_from_rotation_vector({0.0, 0.0, cfg.initial_yaw_rad - yaw});
}

// Signed rotation about world +Z contained in the world-frame error q_est q_true^-1.
inline double heading_error_rad(const adcs::Quaternion& q_est, const adcs::Quaternion& q_true) {
    adcs::Quaternion d = adcs::multiply(q_est, adcs::conjugate(q_true));
    if (d.w < 0.0) {
        d = {-d.w, -d.x, -d.y, -d.z};
    }
    return 2.0 * std::atan2(d.z, d.w);
}

inline EstimationRunResult run_estimation(const EstimationRunConfig& cfg, const SensorLog& log,
                                          const TruthSource& truth_at, bool keep_rows = false) {
    EstimationRunResult res;
    adcs::ImuAcquisition imu_acq(cfg.imu_acquisition);
    adcs::MagAcquisition mag_acq(cfg.mag_acquisition);
    adcs::AttitudeEstimator est(cfg.estimator);
    bool aligned = false;
    adcs::Quaternion alignment = adcs::Quaternion::identity();
    double sum2 = 0.0;
    // Drift regression accumulators (t in minutes, heading in degrees).
    double sx = 0, sy = 0, sxx = 0, sxy = 0;
    std::uint32_t nd = 0;
    for (const SensorRecord& rec : log.records) {
        if (rec.kind == RecordKind::Mag) {
            const adcs::MagAcquisitionResult m = mag_acq.process(rec.mag);
            if (m.event == adcs::AcquisitionEvent::Accepted && rec.mag.timestamp_us < cfg.mag_off_from_us) {
                est.process_mag(adcs::apply_mag_calibration(cfg.mag_calibration, m.sample));
            }
            continue;
        }
        const adcs::ImuAcquisitionResult a = imu_acq.process(rec.imu);
        if (a.event != adcs::AcquisitionEvent::Accepted) {
            continue;
        }
        est.process_imu(adcs::apply_imu_calibration(cfg.imu_calibration, a.sample));
        if (est.state() != adcs::EstimatorState::Running) {
            continue;
        }
        const adcs::Attitude3DEstimate e = est.estimate();
        adcs::SensorTruth truth;
        if (!truth_at(e.meta.timestamp_us, truth)) {
            continue;
        }
        if (!aligned) {
            alignment = initial_heading_alignment(cfg.estimator, truth.body_to_world);
            aligned = true;
            res.initialized = true;
        }
        if (e.meta.timestamp_us < cfg.evaluation_start_us) {
            continue;
        }
        const adcs::Quaternion q_true = adcs::multiply(alignment, truth.body_to_world);
        ErrorRow row;
        row.t_us = e.meta.timestamp_us;
        row.valid = e.meta.validity == adcs::SampleValidity::Valid;
        row.sigma_deg = est.attitude_sigma_rad() / adcs::kDegToRad;
        if (!row.valid) {
            ++res.invalid_after_start;
        } else if (res.first_valid_us == 0) {
            res.first_valid_us = row.t_us;
        }
        // The INTERNAL attitude is evaluated even while the output is Invalid
        // (too uncertain), so drift is measured over the whole window.
        const adcs::Quaternion q_est = est.attitude();
        row.total_deg = adcs::rotation_angle_between(q_est, q_true) / adcs::kDegToRad;
        const adcs::Vector3 up_est = adcs::rotate_inverse(q_est, {0, 0, 1});
        const adcs::Vector3 up_true = adcs::rotate_inverse(q_true, {0, 0, 1});
        row.tilt_deg = std::acos(std::fmin(1.0, std::fmax(-1.0, adcs::dot(up_est, up_true)))) / adcs::kDegToRad;
        row.heading_deg = heading_error_rad(q_est, q_true) / adcs::kDegToRad;
        ++res.evaluated;
        sum2 += row.total_deg * row.total_deg;
        res.max_total_deg = std::fmax(res.max_total_deg, row.total_deg);
        res.max_tilt_deg = std::fmax(res.max_tilt_deg, row.tilt_deg);
        res.max_heading_deg = std::fmax(res.max_heading_deg, std::fabs(row.heading_deg));
        res.max_sigma_deg = std::fmax(res.max_sigma_deg, row.sigma_deg);
        if (row.t_us >= cfg.mag_off_from_us) {
            const double x = static_cast<double>(row.t_us - cfg.mag_off_from_us) * 1e-6 / 60.0;
            sx += x;
            sy += row.heading_deg;
            sxx += x * x;
            sxy += x * row.heading_deg;
            ++nd;
        }
        if (keep_rows) {
            res.rows.push_back(row);
        }
    }
    res.rms_total_deg = res.evaluated > 0 ? std::sqrt(sum2 / res.evaluated) : 0.0;
    if (nd > 2) {
        const double n = static_cast<double>(nd);
        const double den = n * sxx - sx * sx;
        res.heading_drift_deg_per_min = den > 0.0 ? (n * sxy - sx * sy) / den : 0.0;
    }
    res.diagnostics = est.diagnostics();
    res.imu_counters = imu_acq.counters();
    res.mag_counters = mag_acq.counters();
    return res;
}

// ---------------------------------------------------------------------------
// The documented Level 2 simulation setup (shared by the tests and the tool)
// ---------------------------------------------------------------------------

// True mountings, also declared to the acquisition stage: the IMU is turned
// 90 deg about body Z and the magnetometer is flipped about body X, so frame
// handling is exercised (they are NOT claims about the real cube).
inline adcs::Quaternion level2_imu_mount() { return adcs::quaternion_from_rotation_vector({0.0, 0.0, adcs::kPi / 2.0}); }
inline adcs::Quaternion level2_mag_mount() { return adcs::quaternion_from_rotation_vector({adcs::kPi, 0.0, 0.0}); }

struct Level2Setup {
    SensorSimulationConfig sim;
    EstimationRunConfig run;
    CalibrationOutcome calibration;
};

// MPU-6050 / LIS3MDL datasheet profiles drawn from `seed`; IMU 200 Hz and
// magnetometer 80 Hz with 200 us jitter, 0.5 % drops and 0.2 % IMU bus errors;
// simulated calibration procedure; simulation-tuned estimator starting config.
inline Level2Setup make_level2_setup(std::uint64_t seed, std::uint64_t first_us, std::uint64_t end_us) {
    Level2Setup s;
    adcs::DeterministicRandom draw(derived_seed(seed, 10));
    s.sim.imu = adcs::mpu6050_datasheet_imu_config(draw, 44.0, 44.0);
    s.sim.imu.sensor_to_body = level2_imu_mount();
    s.sim.mag = adcs::lis3mdl_datasheet_mag_config(draw, adcs::example_field_world_T());
    s.sim.mag.sensor_to_body = level2_mag_mount();
    s.sim.seed = seed;
    s.sim.meta = {adcs::ClockDomain::Simulation, 0, adcs::DataSource::Simulated};
    s.sim.imu_schedule.start_us = first_us + 5000;
    s.sim.imu_schedule.period_us = 5000;
    s.sim.imu_schedule.end_us = end_us;
    s.sim.imu_schedule.jitter_us = 200;
    s.sim.imu_schedule.drop_probability = 0.005;
    s.sim.imu_schedule.bus_error_probability = 0.002;
    s.sim.mag_schedule.start_us = first_us + 12500;
    s.sim.mag_schedule.period_us = 12500;
    s.sim.mag_schedule.end_us = end_us;
    s.sim.mag_schedule.jitter_us = 200;
    s.sim.mag_schedule.drop_probability = 0.005;

    s.run.imu_acquisition.timing = {adcs::DataSource::Simulated, adcs::ClockDomain::Simulation, 0, 5000, 0};
    s.run.imu_acquisition.sensor_to_body = level2_imu_mount();
    s.run.imu_acquisition.gyro_saturation_rad_s = s.sim.imu.gyro.full_scale;
    s.run.imu_acquisition.accel_saturation_m_s2 = s.sim.imu.accel.full_scale;
    s.run.mag_acquisition.timing = {adcs::DataSource::Simulated, adcs::ClockDomain::Simulation, 0, 12500, 0};
    s.run.mag_acquisition.sensor_to_body = level2_mag_mount();
    s.run.mag_acquisition.field_saturation_T = s.sim.mag.field.full_scale;

    s.calibration = simulate_calibration(s.sim.imu, s.sim.mag, s.run.imu_acquisition, s.run.mag_acquisition, seed,
                                         adcs::norm(adcs::example_field_world_T()));
    s.run.imu_calibration = s.calibration.imu;
    s.run.mag_calibration = s.calibration.mag;
    s.run.estimator = adcs::mpu6050_lis3mdl_starting_config(adcs::ClockDomain::Simulation, 0);
    return s;
}

}  // namespace sensing_support
