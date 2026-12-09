// S3 documented Level 2 scenarios in SIMULATION (kinematic truth, datasheet
// sensor errors, simulated calibration procedure, the full acquisition ->
// calibration -> estimator chain). The pass criteria are the guide's Level 2
// numbers: error < 2 deg and drift < 2 deg/min against independent truth.
// Hypothetical parameters: see Docs/firmware/S3_CALIBRATION_AND_ESTIMATION.md.
// This is simulation evidence only; it is not a Level 2 demonstration.
#include <cmath>
#include <cstdint>
#include <cstdio>

#include "adcs/attitude_estimator.hpp"
#include "adcs/deterministic_random.hpp"
#include "adcs/rotation_math.hpp"
#include "adcs/sensor_acquisition.hpp"
#include "adcs/sensor_calibration.hpp"
#include "adcs/simulated_sensors.hpp"
#include "check.hpp"
#include "support/estimation_scenario.hpp"
#include "support/kinematic_trajectory.hpp"
#include "support/sensor_simulation.hpp"

using namespace adcs;
using namespace sensing_support;

namespace {

using Setup = Level2Setup;

Setup make_setup(std::uint64_t seed, std::uint64_t end_us) { return make_level2_setup(seed, 0, end_us); }

PiecewiseRotation accuracy_trajectory() {
    PiecewiseRotation traj(quaternion_from_euler(2.0 * kDegToRad, -1.0 * kDegToRad, 10.0 * kDegToRad));
    traj.rest(5.0);
    const Vector3 axes[] = {{0, 0, 1}, {0, 1, 0}, {1, 0, 0}, {0, 0, 1}, {0, 1, 0}, {1, 0, 0}, {0, 0, 1}};
    const double angles_deg[] = {45, 30, -20, -90, -30, 20, 45};
    for (int i = 0; i < 7; ++i) {
        traj.slew(axes[i], angles_deg[i] * kDegToRad, 0.25, 0.5).rest(8.0);
    }
    return traj;
}

EstimationRunResult run(Setup& s, const PiecewiseRotation& traj) {
    const SensorLog log = simulate_sensors(s.sim, [&](std::uint64_t t, SensorTruth& out) {
        out = traj.at_us(t);
        return true;
    });
    return run_estimation(s.run, log, [&](std::uint64_t t, SensorTruth& out) {
        out = traj.at_us(t);
        return true;
    });
}

void test_accuracy_with_full_aiding() {
    const PiecewiseRotation traj = accuracy_trajectory();
    const std::uint64_t end = static_cast<std::uint64_t>(traj.duration_s() * 1e6);
    for (std::uint64_t seed = 1; seed <= 5; ++seed) {
        Setup s = make_setup(seed, end);
        CHECK(s.calibration.ok);
        s.run.evaluation_start_us = 4000000;  // 2 s initialization window + margin
        const EstimationRunResult r = run(s, traj);
        std::printf(
            "L2-A seed %llu (%.0f s, slews 20-90 deg): max %.3f deg, rms %.3f deg, max tilt %.3f deg, max heading "
            "%.3f deg, invalid %u, accel upd %u, mag upd %u, imu gaps %u\n",
            static_cast<unsigned long long>(seed), traj.duration_s(), r.max_total_deg, r.rms_total_deg,
            r.max_tilt_deg, r.max_heading_deg, r.invalid_after_start, r.diagnostics.accel_updates,
            r.diagnostics.mag_updates, r.imu_counters.gaps);
        CHECK(r.initialized && r.evaluated > 15000);
        CHECK(r.invalid_after_start == 0);
        CHECK(r.max_total_deg < 2.0);  // Level 2 accuracy criterion
        CHECK(r.diagnostics.reinitializations == 0);
    }
}

void test_drift_without_magnetometer_at_rest() {
    PiecewiseRotation traj(quaternion_from_euler(3.0 * kDegToRad, 2.0 * kDegToRad, -40.0 * kDegToRad));
    traj.rest(130.0);
    const std::uint64_t end = static_cast<std::uint64_t>(traj.duration_s() * 1e6);
    for (std::uint64_t seed = 11; seed <= 15; ++seed) {
        Setup s = make_setup(seed, end);
        s.run.evaluation_start_us = 5000000;
        s.run.mag_off_from_us = 5000000;  // heading from the gyro alone afterwards
        const EstimationRunResult r = run(s, traj);
        std::printf("L2-B seed %llu (125 s at rest, magnetometer withheld): heading drift %.3f deg/min, max heading "
                    "%.3f deg, max tilt %.3f deg, outputs Invalid (sigma above limit) %u of %u\n",
                    static_cast<unsigned long long>(seed), r.heading_drift_deg_per_min, r.max_heading_deg,
                    r.max_tilt_deg, r.invalid_after_start, r.evaluated);
        CHECK(std::fabs(r.heading_drift_deg_per_min) < 2.0);  // Level 2 drift criterion (gyro only)
        CHECK(r.max_tilt_deg < 0.5);
    }
}

void test_slews_without_magnetometer_informational() {
    // Heading after slews without magnetometer also absorbs the gyro cross-axis
    // errors (datasheet +-2 %). Reported for information; only a loose sanity bound.
    const PiecewiseRotation traj = accuracy_trajectory();
    const std::uint64_t end = static_cast<std::uint64_t>(traj.duration_s() * 1e6);
    Setup s = make_setup(21, end);
    s.run.evaluation_start_us = 5000000;
    s.run.mag_off_from_us = 5000000;
    const EstimationRunResult r = run(s, traj);
    std::printf("L2-C (slews, magnetometer withheld): heading drift %.3f deg/min, max heading %.3f deg, max tilt "
                "%.3f deg\n",
                r.heading_drift_deg_per_min, r.max_heading_deg, r.max_tilt_deg);
    CHECK(r.max_tilt_deg < 2.0);
    CHECK(r.max_heading_deg < 15.0);
}

void test_uncertainty_is_not_overconfident() {
    // The estimator's own 1-sigma should cover the true error most of the time.
    const PiecewiseRotation traj = accuracy_trajectory();
    const std::uint64_t end = static_cast<std::uint64_t>(traj.duration_s() * 1e6);
    Setup s = make_setup(31, end);
    s.run.evaluation_start_us = 4000000;
    const SensorLog log = simulate_sensors(s.sim, [&](std::uint64_t t, SensorTruth& out) {
        out = traj.at_us(t);
        return true;
    });
    const EstimationRunResult r = run_estimation(
        s.run, log,
        [&](std::uint64_t t, SensorTruth& out) {
            out = traj.at_us(t);
            return true;
        },
        true);
    std::uint32_t within = 0;
    std::uint32_t total = 0;
    for (const ErrorRow& row : r.rows) {
        if (row.valid) {
            ++total;
            within += row.total_deg <= 3.0 * row.sigma_deg ? 1u : 0u;
        }
    }
    const double fraction = total > 0 ? static_cast<double>(within) / total : 0.0;
    std::printf("Consistency: %.1f %% of %u samples within 3 sigma (max sigma %.3f deg)\n", 100.0 * fraction, total,
                r.max_sigma_deg);
    CHECK(total > 15000);
    CHECK(fraction > 0.95);
}

void test_calibration_is_required() {
    // With identity calibration the datasheet offsets break the 2 deg criterion
    // (or the estimator refuses to initialize), showing why S3 calibrates first.
    const PiecewiseRotation traj = accuracy_trajectory();
    const std::uint64_t end = static_cast<std::uint64_t>(traj.duration_s() * 1e6);
    Setup s = make_setup(1, end);
    s.run.imu_calibration = ImuCalibration::identity();
    s.run.mag_calibration = MagCalibration::identity();
    s.run.evaluation_start_us = 4000000;
    const EstimationRunResult r = run(s, traj);
    std::printf("Uncalibrated (seed 1): initialized %d, max %.3f deg\n", r.initialized ? 1 : 0, r.max_total_deg);
    CHECK(!r.initialized || r.max_total_deg > 2.0);
}
}  // namespace

int main() {
    test_accuracy_with_full_aiding();
    test_drift_without_magnetometer_at_rest();
    test_slews_without_magnetometer_informational();
    test_uncertainty_is_not_overconfident();
    test_calibration_is_required();
    return finish("sensing.level2_scenarios");
}
