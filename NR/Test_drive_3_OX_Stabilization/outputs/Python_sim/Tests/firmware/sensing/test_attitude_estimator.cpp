// S3 attitude estimator (MEKF): configuration, initialization in both heading
// modes, linearizations against finite differences, accuracy with ideal
// sensors, bias tracking, gating, timing/epoch/source rules, output validity,
// generic direction updates and determinism.
#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>
#include <utility>

#include "adcs/attitude_estimator.hpp"
#include "adcs/attitude_initialization.hpp"
#include "adcs/deterministic_random.hpp"
#include "adcs/rotation_math.hpp"
#include "adcs/sample_validation.hpp"
#include "adcs/sensor_acquisition.hpp"
#include "adcs/simulated_sensors.hpp"
#include "adcs/small_linear_algebra.hpp"
#include "check.hpp"
#include "support/kinematic_trajectory.hpp"

using namespace adcs;
using sensing_support::PiecewiseRotation;

namespace {
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
const double g = kStandardGravity;

AttitudeEstimatorConfig base_config() { return mpu6050_lis3mdl_starting_config(ClockDomain::Simulation, 0); }

ImuSample imu_sample(std::uint64_t t, const Vector3& gyro, const Vector3& f, DataSource src = DataSource::Simulated,
                     std::uint32_t epoch = 0) {
    ImuSample s;
    s.meta = {t, ClockDomain::Simulation, src, SampleValidity::Valid, epoch};
    s.gyro_rad_s = gyro;
    s.specific_force_m_s2 = f;
    return s;
}

MagnetometerSample mag_sample(std::uint64_t t, const Vector3& b) {
    MagnetometerSample s;
    s.meta = {t, ClockDomain::Simulation, DataSource::Simulated, SampleValidity::Valid, 0};
    s.field_T = b;
    return s;
}

// Feeds ideal (or modified) sensor data from a truth function: IMU every 5 ms,
// magnetometer every 12.5 ms. `imu_hook` may alter a sample before it is fed.
struct Feeder {
    explicit Feeder(std::function<SensorTruth(std::uint64_t)> truth_source) : truth(std::move(truth_source)) {}

    std::function<SensorTruth(std::uint64_t)> truth;
    Vector3 field_world = example_field_world_T();
    std::function<void(ImuSample&)> imu_hook;
    std::function<void(MagnetometerSample&)> mag_hook;
    std::uint64_t next_imu = 5000;
    std::uint64_t next_mag = 12500;

    void run_until(AttitudeEstimator& est, std::uint64_t end_us,
                   const std::function<void(const AttitudeEstimator&, std::uint64_t)>& after_imu = nullptr) {
        while (next_imu <= end_us || next_mag <= end_us) {
            if (next_imu <= next_mag) {
                const SensorTruth t = truth(next_imu);
                ImuSample s = imu_sample(next_imu, t.body_rate_rad_s, rotate_inverse(t.body_to_world, {0, 0, g}));
                if (imu_hook) {
                    imu_hook(s);
                }
                est.process_imu(s);
                if (after_imu) {
                    after_imu(est, next_imu);
                }
                next_imu += 5000;
            } else {
                const SensorTruth t = truth(next_mag);
                MagnetometerSample m = mag_sample(next_mag, rotate_inverse(t.body_to_world, field_world));
                if (mag_hook) {
                    mag_hook(m);
                }
                est.process_mag(m);
                next_mag += 12500;
            }
        }
    }
};

std::function<SensorTruth(std::uint64_t)> static_truth(const Quaternion& q) {
    return [q](std::uint64_t t) {
        SensorTruth s;
        s.timestamp_us = t;
        s.body_to_world = q;
        return s;
    };
}

Quaternion align_initial_heading(const Quaternion& truth, double initial_yaw) {
    const double yaw = euler_from_quaternion(truth).yaw_rad;
    return multiply(quaternion_from_rotation_vector({0, 0, initial_yaw - yaw}), truth);
}

void test_configuration() {
    CHECK(!estimator_config_ok(AttitudeEstimatorConfig{}));
    CHECK(!AttitudeEstimator(AttitudeEstimatorConfig{}).config_valid());
    CHECK(estimator_config_ok(base_config()));
    AttitudeEstimatorConfig c = base_config();
    c.gyro_noise_std_rad_s = 0.0;
    CHECK(!estimator_config_ok(c));
    c = base_config();
    c.accel_direction_sigma_rad = kNaN;
    CHECK(!estimator_config_ok(c));
    c = base_config();
    c.clock_domain = static_cast<ClockDomain>(7);
    CHECK(!estimator_config_ok(c));
    c = base_config();
    c.max_gyro_interval_us = 0;
    CHECK(!estimator_config_ok(c));
    c = base_config();
    c.mag_min_horizontal_fraction = 1.0;
    CHECK(!estimator_config_ok(c));
    c = base_config();
    c.heading_reference = HeadingReference::FixedMagneticReference;
    c.magnetic_reference_world = {0.0, 0.0, -45e-6};  // vertical: no heading information
    CHECK(!estimator_config_ok(c));
    c.magnetic_reference_world = example_field_world_T();
    CHECK(estimator_config_ok(c));
    c.use_magnetometer = false;  // fixed magnetic reference without a magnetometer
    CHECK(!estimator_config_ok(c));
    c = base_config();
    c.use_magnetometer = false;
    c.mag_direction_sigma_rad = 0.0;  // irrelevant without magnetometer
    CHECK(estimator_config_ok(c));
    // An invalid estimator never produces an estimate, whatever it is fed.
    AttitudeEstimator bad(AttitudeEstimatorConfig{});
    for (std::uint64_t t = 5000; t < 4000000; t += 5000) {
        bad.process_imu(imu_sample(t, {}, {0, 0, g}));
    }
    CHECK(bad.state() == EstimatorState::WaitingForData);
    CHECK(bad.estimate().meta.validity == SampleValidity::Unavailable);
    CHECK(bad.diagnostics().imu_rejected > 0);
}

void test_initialization_modes() {
    const Quaternion q_true = quaternion_from_euler(0.1, -0.2, 0.7);
    // InitialHeading: yaw defined as initial_yaw_rad.
    {
        AttitudeEstimatorConfig c = base_config();
        c.initial_yaw_rad = 0.25;
        AttitudeEstimator est(c);
        CHECK(est.estimate().meta.validity == SampleValidity::Unavailable);
        CHECK(est.state() == EstimatorState::WaitingForData);
        Feeder f{static_truth(q_true)};
        f.run_until(est, 1000000);
        CHECK(est.state() == EstimatorState::Initializing);
        CHECK(est.estimate().meta.validity == SampleValidity::Unavailable);
        f.run_until(est, 2100000);
        CHECK(est.state() == EstimatorState::Running);
        const Attitude3DEstimate e = est.estimate();
        CHECK(e.meta.validity == SampleValidity::Valid);
        CHECK(e.meta.source == DataSource::Simulated && e.meta.clock_domain == ClockDomain::Simulation);
        CHECK(e.meta.timestamp_us == 2100000);
        CHECK(rotation_angle_between(e.body_to_world, align_initial_heading(q_true, 0.25)) < 1e-9);
        CHECK(std::fabs(euler_from_quaternion(e.body_to_world).yaw_rad - 0.25) < 1e-9);
        CHECK(norm(e.body_rate_rad_s) < 1e-12);
        CHECK(check_attitude_3d(e, {2100000, ClockDomain::Simulation, 0, 10000}) == DataCheck::Usable);
        // The magnetic reference was measured in the estimator's world frame.
        CHECK(norm(sub(est.magnetic_reference_world(),
                       rotate(align_initial_heading(q_true, 0.25), rotate_inverse(q_true, example_field_world_T())))) <
              1e-15);
    }
    // FixedMagneticReference: absolute heading from the supplied field.
    {
        AttitudeEstimatorConfig c = base_config();
        c.heading_reference = HeadingReference::FixedMagneticReference;
        c.magnetic_reference_world = example_field_world_T();
        AttitudeEstimator est(c);
        Feeder f{static_truth(q_true)};
        f.run_until(est, 2100000);
        CHECK(est.state() == EstimatorState::Running);
        CHECK(rotation_angle_between(est.estimate().body_to_world, q_true) < 1e-9);
    }
    // No magnetometer: gravity + declared yaw.
    {
        AttitudeEstimatorConfig c = base_config();
        c.use_magnetometer = false;
        AttitudeEstimator est(c);
        Feeder f{static_truth(q_true)};
        f.run_until(est, 2100000);
        CHECK(est.state() == EstimatorState::Running);
        CHECK(rotation_angle_between(est.estimate().body_to_world, align_initial_heading(q_true, 0.0)) < 1e-9);
    }
    // TRIAD and gravity helpers refuse degenerate geometry.
    Quaternion q;
    CHECK(!triad({0, 0, 1}, {0, 0, 2}, {0, 0, 1}, {1, 0, 0}, q));
    CHECK(!triad({0, 0, 0}, {1, 0, 0}, {0, 0, 1}, {1, 0, 0}, q));
    CHECK(!attitude_from_gravity({0, 0, 0}, 0.0, q));
    CHECK(!attitude_from_gravity({0, 0, 1}, kNaN, q));
    CHECK(attitude_from_gravity({0, 0, 1}, 0.0, q) && rotation_angle_between(q, Quaternion::identity()) < 1e-15);
}

void test_initialization_needs_stillness() {
    AttitudeEstimator est(base_config());
    // Swinging at 0.05 rad/s amplitude around Z: gyro spread too large.
    Feeder f{[](std::uint64_t t) {
        SensorTruth s;
        s.timestamp_us = t;
        const double ts = static_cast<double>(t) * 1e-6;
        s.body_to_world = quaternion_from_rotation_vector({0, 0, 0.05 * std::sin(3.0 * ts)});
        s.body_rate_rad_s = {0, 0, 0.15 * std::cos(3.0 * ts)};
        return s;
    }};
    f.run_until(est, 7000000);
    CHECK(est.state() == EstimatorState::Initializing);
    CHECK(est.diagnostics().init_restarts >= 2);
    CHECK(est.estimate().meta.validity == SampleValidity::Unavailable);
    // Once still, initialization succeeds: the window that straddles the change
    // (ends ~8.4 s) is refused, the next full still window (2 s) is accepted.
    f.truth = static_truth(Quaternion::identity());
    f.run_until(est, 11000000);
    CHECK(est.state() == EstimatorState::Running);
    // Initialization also waits for magnetometer samples when they are required.
    AttitudeEstimator no_mag_yet(base_config());
    Feeder f2{static_truth(Quaternion::identity())};
    f2.mag_hook = [](MagnetometerSample& m) { m.meta.validity = SampleValidity::Unavailable; };
    f2.run_until(no_mag_yet, 5000000);
    CHECK(no_mag_yet.state() == EstimatorState::Initializing);
}

void test_heading_linearization_finite_difference() {
    DeterministicRandom r(31);
    const Vector3 m_ref = example_field_world_T();
    for (int k = 0; k < 200; ++k) {
        const Quaternion q_hat = quaternion_from_euler(r.uniform(-0.6, 0.6), r.uniform(-0.6, 0.6), r.uniform(-3, 3));
        const Vector3 dtheta{r.uniform(-1, 1) * 1e-4, r.uniform(-1, 1) * 1e-4, r.uniform(-1, 1) * 1e-4};
        const Quaternion q_true = multiply(q_hat, quaternion_from_rotation_vector(dtheta));
        const Vector3 m_body = rotate_inverse(q_true, m_ref);
        const estimator_detail::HeadingLinearization lin = estimator_detail::heading_linearization(q_hat, m_body, m_ref);
        const double predicted = dot(lin.h_theta, dtheta);
        CHECK(std::fabs(lin.innovation - predicted) < 1e-7);  // second order in |dtheta| ~ 1e-4
    }
    // Pure heading error about world up gives an innovation equal to that angle.
    const Quaternion q_hat = quaternion_from_euler(0.2, -0.1, 1.0);
    const Quaternion q_true = multiply(quaternion_from_rotation_vector({0, 0, 0.01}), q_hat);
    const estimator_detail::HeadingLinearization lin =
        estimator_detail::heading_linearization(q_hat, rotate_inverse(q_true, m_ref), m_ref);
    CHECK(std::fabs(lin.innovation - 0.01) < 1e-6);
}

void test_vector_measurement_linearization() {
    // y(q_hat Exp(d)) = y_hat + [y_hat x] d  to first order (used by vector_update).
    DeterministicRandom r(32);
    for (int k = 0; k < 100; ++k) {
        const Quaternion q_hat = quaternion_from_euler(r.uniform(-3, 3), r.uniform(-1.5, 1.5), r.uniform(-3, 3));
        const Vector3 d{r.uniform(-1, 1) * 1e-4, r.uniform(-1, 1) * 1e-4, r.uniform(-1, 1) * 1e-4};
        const Vector3 ref{0.3, -0.5, 0.81};
        const Vector3 y_hat = rotate_inverse(q_hat, ref);
        const Vector3 y = rotate_inverse(multiply(q_hat, quaternion_from_rotation_vector(d)), ref);
        CHECK(norm(sub(sub(y, y_hat), cross(y_hat, d))) < 1e-7);
    }
}

void test_joseph_update() {
    // For the optimal gain the Joseph form equals (I - K H) P exactly; it also
    // stays symmetric. Checked for a 3-dimensional and a scalar measurement.
    DeterministicRandom r(41);
    Mat<6, 6> a;
    for (auto& row : a.m) {
        for (double& v : row) {
            v = r.uniform(-1.0, 1.0);
        }
    }
    Mat<6, 6> p = a * transpose(a);
    for (std::size_t i = 0; i < 6; ++i) {
        p.m[i][i] += 0.1;
    }
    Mat<3, 6> h;
    for (auto& row : h.m) {
        for (double& v : row) {
            v = r.uniform(-1.0, 1.0);
        }
    }
    Mat<3, 3> rm;
    rm.m[0][0] = 0.04;
    rm.m[1][1] = 0.09;
    rm.m[2][2] = 0.01;
    Mat<3, 3> s = h * p * transpose(h) + rm;
    Mat<3, 3> s_inv;
    CHECK(spd_inverse(s, s_inv));
    const Mat<6, 3> k = p * transpose(h) * s_inv;
    const Mat<6, 6> joseph = estimator_detail::joseph_update<3>(p, k, h, rm);
    const Mat<6, 6> short_form = (Mat<6, 6>::identity() - k * h) * p;
    double diff = 0.0;
    for (std::size_t i = 0; i < 6; ++i) {
        for (std::size_t j = 0; j < 6; ++j) {
            diff = std::fmax(diff, std::fabs(joseph.m[i][j] - short_form.m[i][j]));
            CHECK(joseph.m[i][j] == joseph.m[j][i]);
        }
    }
    CHECK(diff < 1e-12);
    Mat<1, 6> h1;
    for (double& v : h1.m[0]) {
        v = r.uniform(-1.0, 1.0);
    }
    Mat<1, 1> r1;
    r1.m[0][0] = 0.02;
    const double s1 = (h1 * p * transpose(h1)).m[0][0] + r1.m[0][0];
    Mat<6, 1> k1 = p * transpose(h1);
    for (auto& row : k1.m) {
        row[0] /= s1;
    }
    const Mat<6, 6> j1 = estimator_detail::joseph_update<1>(p, k1, h1, r1);
    const Mat<6, 6> sf1 = (Mat<6, 6>::identity() - k1 * h1) * p;
    double d1 = 0.0;
    for (std::size_t i = 0; i < 6; ++i) {
        for (std::size_t j = 0; j < 6; ++j) {
            d1 = std::fmax(d1, std::fabs(j1.m[i][j] - sf1.m[i][j]));
        }
    }
    CHECK(d1 < 1e-12);
}

void test_accuracy_ideal_sensors_slews() {
    PiecewiseRotation traj(quaternion_from_euler(0.05, -0.03, 0.4));
    traj.rest(3.0)
        .slew({0, 0, 1}, 0.8, 0.25, 0.5)
        .rest(2.0)
        .slew({0, 1, 0}, 0.5, 0.25, 0.5)
        .rest(2.0)
        .slew({1, 0, 0}, -0.4, 0.25, 0.5)
        .rest(2.0)
        .slew({0.6, 0, 0.8}, 1.2, 0.25, 0.5)
        .rest(3.0);
    for (const HeadingReference mode : {HeadingReference::InitialHeading, HeadingReference::FixedMagneticReference}) {
        AttitudeEstimatorConfig c = base_config();
        c.heading_reference = mode;
        c.magnetic_reference_world = example_field_world_T();
        AttitudeEstimator est(c);
        Feeder f{[&](std::uint64_t t) { return traj.at_us(t); }};
        Quaternion alignment = Quaternion::identity();
        bool aligned = false;
        double worst = 0.0;
        f.run_until(est, static_cast<std::uint64_t>(traj.duration_s() * 1e6),
                    [&](const AttitudeEstimator& e, std::uint64_t t) {
                        if (e.state() != EstimatorState::Running) {
                            return;
                        }
                        const Quaternion q_t = traj.at_us(t).body_to_world;
                        if (!aligned) {
                            alignment = mode == HeadingReference::InitialHeading
                                            ? quaternion_from_rotation_vector({0, 0, -euler_from_quaternion(q_t).yaw_rad})
                                            : Quaternion::identity();
                            aligned = true;
                        }
                        const Attitude3DEstimate a = e.estimate();
                        CHECK(a.meta.validity == SampleValidity::Valid);
                        worst = std::fmax(worst, rotation_angle_between(a.body_to_world, multiply(alignment, q_t)));
                    });
        CHECK(aligned);
        CHECK(worst < 0.02 * kDegToRad);  // ideal data: midpoint integration error only
        CHECK(est.diagnostics().accel_updates > 1000);
        CHECK(est.diagnostics().mag_updates > 500);
        CHECK(est.diagnostics().accel_rejected_rate == 0);
    }
}

void test_bias_estimation_and_tracking() {
    AttitudeEstimatorConfig c = base_config();
    AttitudeEstimator est(c);
    const Vector3 turn_on{0.02, -0.01, 0.03};
    Vector3 extra{};
    Feeder f{static_truth(quaternion_from_euler(0.1, 0.05, -0.3))};
    f.imu_hook = [&](ImuSample& s) { s.gyro_rad_s = add(s.gyro_rad_s, add(turn_on, extra)); };
    f.run_until(est, 2100000);
    CHECK(est.state() == EstimatorState::Running);
    CHECK(norm(sub(est.gyro_bias_rad_s(), turn_on)) < 1e-12);  // measured in the stationary window
    // A later bias change of 0.002 rad/s on every axis is tracked at rest
    // (tilt via gravity, heading via magnetometer).
    extra = {0.002, 0.002, 0.002};
    f.run_until(est, 120000000);
    CHECK(norm(sub(est.gyro_bias_rad_s(), add(turn_on, extra))) < 2e-4);
    CHECK(norm(est.estimate().body_rate_rad_s) < 3e-4);
}

void test_gating() {
    const Quaternion q0 = quaternion_from_euler(0.1, -0.1, 0.3);
    // Linear acceleration of the pivot: |f| != g -> accelerometer update skipped.
    {
        AttitudeEstimator est(base_config());
        Feeder f{static_truth(q0)};
        f.run_until(est, 2100000);
        const std::uint32_t before = est.diagnostics().accel_rejected_magnitude;
        // 1 m/s^2 along the measured gravity direction: |f| = g + 1.
        f.imu_hook = [](ImuSample& s) {
            s.specific_force_m_s2 = scale(s.specific_force_m_s2, (g + 1.0) / norm(s.specific_force_m_s2));
        };
        f.run_until(est, 3000000);
        CHECK(est.diagnostics().accel_rejected_magnitude > before + 100);
    }
    // Fast rotation: accelerometer not trusted (centripetal terms).
    {
        AttitudeEstimator est(base_config());
        PiecewiseRotation traj(q0);
        traj.rest(2.5).add({2.0, {0, 0, 1}, 0.8, 0.0});
        Feeder f{[&](std::uint64_t t) { return traj.at_us(t); }};
        f.run_until(est, 4400000);
        CHECK(est.diagnostics().accel_rejected_rate > 300);
    }
    // Magnetic disturbance (e.g. a motor): magnitude and dip checks reject it.
    {
        AttitudeEstimator est(base_config());
        Feeder f{static_truth(q0)};
        f.run_until(est, 2100000);
        f.mag_hook = [](MagnetometerSample& m) { m.field_T = add(m.field_T, {0.0, 0.0, 15e-6}); };
        f.run_until(est, 4000000);
        const EstimatorDiagnostics& d = est.diagnostics();
        CHECK(d.mag_rejected_magnitude + d.mag_rejected_dip > 140);
        CHECK(rotation_angle_between(est.estimate().body_to_world, align_initial_heading(q0, 0.0)) < 1e-3);
    }
    // Same magnitude, inclination changed by 10 deg: only the dip check catches it.
    {
        AttitudeEstimator est(base_config());
        Feeder f{static_truth(q0)};
        f.run_until(est, 2100000);
        const Vector3 fw = example_field_world_T();
        const Quaternion tilt_field = quaternion_from_rotation_vector({0.0, 10.0 * kDegToRad, 0.0});
        f.mag_hook = [&](MagnetometerSample& m) { m.field_T = rotate_inverse(q0, rotate(tilt_field, fw)); };
        f.run_until(est, 3000000);
        CHECK(est.diagnostics().mag_rejected_dip > 60);
        CHECK(est.diagnostics().mag_rejected_magnitude == 0);
    }
    // Chi-square gate: a heading jump of 30 deg in the magnetometer is refused.
    {
        AttitudeEstimator est(base_config());
        Feeder f{static_truth(q0)};
        f.run_until(est, 2100000);
        const Quaternion turn = quaternion_from_rotation_vector({0, 0, 30.0 * kDegToRad});
        f.mag_hook = [&](MagnetometerSample& m) {
            m.field_T = rotate_inverse(q0, rotate(turn, example_field_world_T()));
        };
        f.run_until(est, 2500000);
        CHECK(est.diagnostics().mag_rejected_gate > 20);
        CHECK(rotation_angle_between(est.estimate().body_to_world, align_initial_heading(q0, 0.0)) < 1e-3);
    }
}

// S9 additions. A horizontal 5 Hz, 2 m/s^2 shaking keeps |f| within the
// magnitude tolerance but swings the measured "up" by about 11 deg. With the
// scatter-based accelerometer noise it is averaged and reported as a larger
// accel sigma. (With noisy sensors and without it, the chi-square gate locked
// onto one side of the sinusoid: sensing.robustness C1 shows both cases.) A
// zero-mean angular vibration does not stop the accelerometer updates with the
// low-passed rate gate.
void test_vibration_robustness() {
    const Quaternion q0 = quaternion_from_euler(0.1, -0.1, 0.3);
    auto tilt_error_deg = [&](const AttitudeEstimator& est) {
        const Vector3 a = rotate_inverse(est.attitude(), {0, 0, 1});
        const Vector3 b = rotate_inverse(q0, {0, 0, 1});
        return std::atan2(norm(cross(a, b)), dot(a, b)) / kDegToRad;
    };
    auto shake = [&](ImuSample& s) {
        const double t = 1e-6 * static_cast<double>(s.meta.timestamp_us);
        const Vector3 a_world{2.0 * std::sin(2.0 * kPi * 5.0 * t), 0.0, 0.0};
        s.specific_force_m_s2 = add(s.specific_force_m_s2, rotate_inverse(q0, a_world));
    };
    AttitudeEstimatorConfig s3 = base_config();
    s3.accel_scatter_time_constant_s = 0.0;
    s3.accel_rate_filter_time_constant_s = 0.0;
    {
        AttitudeEstimator est(base_config());
        Feeder f{static_truth(q0)};
        f.run_until(est, 3000000);
        CHECK(est.accel_sigma_rad() < 1.1 * base_config().accel_direction_sigma_rad);  // still: no scatter
        f.imu_hook = shake;
        f.run_until(est, 60000000);
        CHECK(tilt_error_deg(est) < 0.5);
        CHECK(est.accel_sigma_rad() > 0.08);  // about sqrt(0.03^2 + 0.2^2 / 4)
        CHECK(est.estimate().meta.validity == SampleValidity::Valid);
    }
    {
        AttitudeEstimator est(s3);
        Feeder f{static_truth(q0)};
        f.run_until(est, 3000000);
        f.imu_hook = shake;
        f.run_until(est, 60000000);
        CHECK(est.accel_sigma_rad() == s3.accel_direction_sigma_rad);  // time constants 0: S3 behaviour
    }
    // Angular vibration about body X: 0.2 deg at 50 Hz (rate amplitude 1.1 rad/s).
    const double amp = 0.2 * kDegToRad;
    const double w = 2.0 * kPi * 50.0;
    const auto vibrating = [&](std::uint64_t t_us) {
        const double t = 1e-6 * static_cast<double>(t_us);
        const double on = t > 3.0 ? 1.0 : 0.0;
        SensorTruth tr;
        tr.timestamp_us = t_us;
        tr.body_to_world = multiply(q0, quaternion_from_rotation_vector({on * amp * std::sin(w * t), 0.0, 0.0}));
        tr.body_rate_rad_s = {on * amp * w * std::cos(w * t), 0.0, 0.0};
        return tr;
    };
    std::uint32_t rejected_filtered = 0;
    std::uint32_t rejected_instant = 0;
    for (int k = 0; k < 2; ++k) {
        AttitudeEstimator est(k == 0 ? base_config() : s3);
        Feeder f{vibrating};
        f.run_until(est, 3000000);
        const std::uint32_t before = est.diagnostics().accel_rejected_rate;
        f.run_until(est, 13000000);
        (k == 0 ? rejected_filtered : rejected_instant) = est.diagnostics().accel_rejected_rate - before;
    }
    CHECK(rejected_filtered < 100);    // of 2000 updates
    CHECK(rejected_instant > 500);
    // A 15 deg tilt step in the accelerometer (no gyro motion), e.g. a large
    // tilt error. The S3 estimator's chi-square gate refuses it until the
    // covariance has grown (tens of seconds). With the S9 additions the step
    // first shows as scatter (the gate opens), then the running mean follows
    // the new direction, so the sigma returns to its configured value.
    double converge_s[2] = {0.0, 0.0};
    for (int k = 0; k < 2; ++k) {
        AttitudeEstimator est(k == 0 ? base_config() : s3);
        Feeder f{static_truth(q0)};
        f.run_until(est, 3000000);
        const Quaternion step = quaternion_from_rotation_vector({15.0 * kDegToRad, 0.0, 0.0});
        f.imu_hook = [&](ImuSample& smp) { smp.specific_force_m_s2 = rotate(step, smp.specific_force_m_s2); };
        const Vector3 new_up = rotate(step, rotate_inverse(q0, {0, 0, 1}));
        f.run_until(est, 60000000, [&](const AttitudeEstimator& e, std::uint64_t t) {
            const Vector3 up = rotate_inverse(e.attitude(), {0, 0, 1});
            const double err = std::atan2(norm(cross(up, new_up)), dot(up, new_up)) / kDegToRad;
            if (converge_s[k] == 0.0 && err < 0.5) {
                converge_s[k] = 1e-6 * static_cast<double>(t) - 3.0;
            }
        });
        if (k == 0) {
            CHECK(est.accel_sigma_rad() < 1.1 * base_config().accel_direction_sigma_rad);
        }
    }
    std::printf("tilt step 15 deg: within 0.5 deg after %.2f s (S3 behaviour %.2f s)\n", converge_s[0],
                converge_s[1]);
    CHECK(converge_s[0] > 0.0 && converge_s[0] < 4.0);  // 5.3 s if the running mean did not follow
    CHECK(converge_s[1] > 5.0 * converge_s[0]);
    AttitudeEstimatorConfig c = base_config();
    c.accel_scatter_time_constant_s = -1.0;
    CHECK(!estimator_config_ok(c));
    c = base_config();
    c.accel_rate_filter_time_constant_s = kNaN;
    CHECK(!estimator_config_ok(c));
}

void test_timing_epoch_and_source_rules() {
    const Quaternion q0 = quaternion_from_euler(0.0, 0.1, 0.0);
    AttitudeEstimator est(base_config());
    Feeder f{static_truth(q0)};
    f.run_until(est, 2100000);
    CHECK(est.state() == EstimatorState::Running);
    const std::uint32_t rejected = est.diagnostics().imu_rejected;
    const Vector3 up = rotate_inverse(q0, {0, 0, g});
    est.process_imu(imu_sample(2100000, {}, up));                          // duplicate time
    est.process_imu(imu_sample(2000000, {}, up));                          // older
    est.process_imu(imu_sample(2105000, {}, up, DataSource::Fixture));     // fixture
    est.process_imu(imu_sample(2105000, {}, up, DataSource::Hardware));    // source switch
    est.process_imu(imu_sample(2105000, {}, up, DataSource::Simulated, 1));  // other epoch
    ImuSample nan = imu_sample(2105000, {kNaN, 0, 0}, up);
    est.process_imu(nan);
    ImuSample invalid = imu_sample(2105000, {}, up);
    invalid.meta.validity = SampleValidity::Invalid;
    est.process_imu(invalid);
    CHECK(est.diagnostics().imu_rejected == rejected + 7);
    CHECK(est.estimate().meta.timestamp_us == 2100000);
    // No new gyro data: the estimate keeps its time and ages into Stale.
    const Attitude3DEstimate held = est.estimate();
    CHECK(check_attitude_3d(held, {2100000 + 60000, ClockDomain::Simulation, 0, 50000}) == DataCheck::Stale);
    // A magnetometer sample far from the state time is refused.
    est.process_mag(mag_sample(2200000, rotate_inverse(q0, example_field_world_T())));
    CHECK(est.diagnostics().mag_rejected_time == 1);
    // A gyro gap longer than max_gyro_interval_us restarts initialization.
    f.next_imu = 2300000;
    f.next_mag = 2300000;
    f.run_until(est, 2310000);
    CHECK(est.diagnostics().reinitializations == 1);
    CHECK(est.state() == EstimatorState::Initializing);
    CHECK(est.estimate().meta.validity == SampleValidity::Unavailable);
    f.run_until(est, 4400000);
    CHECK(est.state() == EstimatorState::Running);
    // Fixture data never drives the estimator, even as the first source of a run.
    AttitudeEstimator fixture_only(base_config());
    for (std::uint64_t t = 5000; t <= 3000000; t += 5000) {
        fixture_only.process_imu(imu_sample(t, {}, {0, 0, g}, DataSource::Fixture));
    }
    CHECK(fixture_only.state() == EstimatorState::WaitingForData);
    CHECK(fixture_only.diagnostics().imu_rejected == 600);
    // reset() starts a new epoch: old-epoch samples are refused afterwards.
    est.reset(1);
    CHECK(est.state() == EstimatorState::WaitingForData && est.diagnostics().imu_rejected == 0);
    est.process_imu(imu_sample(4405000, {}, up, DataSource::Simulated, 0));
    CHECK(est.diagnostics().imu_rejected == 1);
    est.process_imu(imu_sample(4405000, {}, up, DataSource::Simulated, 1));
    CHECK(est.state() == EstimatorState::Initializing);
}

void test_output_invalid_when_uncertain() {
    AttitudeEstimatorConfig c = base_config();
    c.max_attitude_sigma_rad = 1e-6;  // stricter than anything achievable
    AttitudeEstimator est(c);
    Feeder f{static_truth(Quaternion::identity())};
    f.run_until(est, 2100000);
    CHECK(est.state() == EstimatorState::Running);
    const Attitude3DEstimate e = est.estimate();
    CHECK(e.meta.validity == SampleValidity::Invalid);
    CHECK(e.body_to_world.w == 0.0);  // storage only; never a plausible pose
    CHECK(check_attitude_3d(e, {2100000, ClockDomain::Simulation, 0, 1000}) == DataCheck::InvalidData);
    // Without magnetometer the heading uncertainty grows with time.
    AttitudeEstimatorConfig nm = base_config();
    nm.use_magnetometer = false;
    AttitudeEstimator est2(nm);
    Feeder f2{static_truth(Quaternion::identity())};
    f2.run_until(est2, 2100000);
    const double h0 = est2.heading_sigma_rad();
    CHECK(est2.estimate().meta.validity == SampleValidity::Valid);
    f2.run_until(est2, 60000000);
    CHECK(est2.heading_sigma_rad() > h0);
    CHECK(est2.attitude_sigma_rad() >= est2.heading_sigma_rad() - 1e-12);
    // This is an intentionally unavailable yaw reference, not a reason to
    // widen the acceptance threshold: even ideal stationary IMU data cannot
    // indefinitely certify the full three-axis estimate.
    CHECK(est2.attitude_sigma_rad() > nm.max_attitude_sigma_rad);
    CHECK(est2.estimate().meta.validity == SampleValidity::Invalid);
}

void test_direction_update() {
    AttitudeEstimatorConfig c = base_config();
    c.use_magnetometer = false;
    AttitudeEstimator est(c);
    CHECK(!est.update_direction({1, 0, 0}, {1, 0, 0}, 0.01, 0));  // not running
    Feeder f{static_truth(Quaternion::identity())};
    f.run_until(est, 2100000);
    // The estimate believes yaw = 0; a direction observation of a world target
    // at world +X, seen in body axes 5 deg to the right, means the body yaw is
    // +5 deg. Repeated observations pull the heading there.
    const double yaw = 5.0 * kDegToRad;
    const Vector3 target_world{1.0, 0.0, 0.0};
    const Vector3 seen = rotate_inverse(quaternion_from_rotation_vector({0, 0, yaw}), target_world);
    std::uint64_t t = 2100000;
    for (int i = 0; i < 200; ++i) {
        t += 5000;
        est.process_imu(imu_sample(t, {}, {0, 0, g}));
        CHECK(est.update_direction(seen, target_world, 0.01, t, 0.0));
    }
    CHECK(std::fabs(euler_from_quaternion(est.estimate().body_to_world).yaw_rad - yaw) < 0.1 * kDegToRad);
    CHECK(est.diagnostics().direction_updates == 200);
    CHECK(!est.update_direction({0, 0, 0}, target_world, 0.01, t));
    CHECK(!est.update_direction(seen, target_world, 0.0, t));
    CHECK(!est.update_direction(seen, target_world, 0.01, t + 1000000));  // far from the state time
    CHECK(est.diagnostics().direction_rejected == 4);
}

void test_determinism() {
    PiecewiseRotation traj(quaternion_from_euler(0.05, -0.03, 0.4));
    traj.rest(2.5).slew({0, 0, 1}, 0.8, 0.25, 0.5).rest(1.0);
    AttitudeEstimator a(base_config());
    AttitudeEstimator b(base_config());
    Feeder fa{[&](std::uint64_t t) { return traj.at_us(t); }};
    Feeder fb{[&](std::uint64_t t) { return traj.at_us(t); }};
    fa.run_until(a, 7000000);
    fb.run_until(b, 7000000);
    const Attitude3DEstimate ea = a.estimate();
    const Attitude3DEstimate eb = b.estimate();
    CHECK(ea.body_to_world.w == eb.body_to_world.w && ea.body_to_world.z == eb.body_to_world.z);
    CHECK(a.covariance().m[2][2] == b.covariance().m[2][2]);
}
}  // namespace

int main() {
    test_configuration();
    test_initialization_modes();
    test_initialization_needs_stillness();
    test_heading_linearization_finite_difference();
    test_vector_measurement_linearization();
    test_joseph_update();
    test_accuracy_ideal_sensors_slews();
    test_bias_estimation_and_tracking();
    test_gating();
    test_vibration_robustness();
    test_timing_epoch_and_source_rules();
    test_output_invalid_when_uncertain();
    test_direction_update();
    test_determinism();
    return finish("sensing.attitude_estimator");
}
