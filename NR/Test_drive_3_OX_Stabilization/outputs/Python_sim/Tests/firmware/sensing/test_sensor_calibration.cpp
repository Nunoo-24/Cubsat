// S3 static calibration: application rules, streaming statistics, gyro bias
// with stationarity checks, accelerometer six-position calibration and the
// ellipsoid fit (hard/soft iron), using exact synthetic data and the S2
// datasheet-profile sensor models.
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <vector>

#include "adcs/deterministic_random.hpp"
#include "adcs/rotation_math.hpp"
#include "adcs/sensor_calibration.hpp"
#include "adcs/simulated_sensors.hpp"
#include "check.hpp"
#include "support/kinematic_trajectory.hpp"

using namespace adcs;

namespace {
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
const double g = kStandardGravity;

SampleMeta valid_meta(std::uint64_t t) {
    SampleMeta m;
    m.timestamp_us = t;
    m.clock_domain = ClockDomain::Simulation;
    m.source = DataSource::Simulated;
    m.validity = SampleValidity::Valid;
    return m;
}

Vector3 random_unit(DeterministicRandom& r) {
    Vector3 v{r.standard_normal(), r.standard_normal(), r.standard_normal()};
    Vector3 u;
    (void)try_normalize(v, u);
    return u;
}

double max_abs_diff(const Matrix3& a, const Matrix3& b) {
    double m = 0.0;
    for (std::size_t i = 0; i < 3; ++i) {
        for (std::size_t j = 0; j < 3; ++j) {
            m = std::fmax(m, std::fabs(a.m[i][j] - b.m[i][j]));
        }
    }
    return m;
}

void test_apply_rules() {
    ImuSample s;
    s.meta = valid_meta(10);
    s.gyro_rad_s = {0.1, 0.2, 0.3};
    s.specific_force_m_s2 = {1.0, 2.0, 10.0};
    // Default calibration is invalid: a Valid sample becomes Invalid, values cleared.
    const ImuSample bad = apply_imu_calibration(ImuCalibration{}, s);
    CHECK(bad.meta.validity == SampleValidity::Invalid && bad.gyro_rad_s.x == 0.0);
    CHECK(bad.meta.timestamp_us == 10);
    // Identity leaves values unchanged.
    const ImuSample same = apply_imu_calibration(ImuCalibration::identity(), s);
    CHECK(same.meta.validity == SampleValidity::Valid && same.gyro_rad_s.z == 0.3 && same.specific_force_m_s2.z == 10.0);
    // x = C (y - b)
    ImuCalibration c = ImuCalibration::identity();
    c.gyro_bias_rad_s = {0.1, 0.1, 0.1};
    c.accel_bias_m_s2 = {1.0, 0.0, 0.0};
    c.accel_correction = Matrix3::diagonal({2.0, 1.0, 0.5});
    const ImuSample out = apply_imu_calibration(c, s);
    CHECK(std::fabs(out.gyro_rad_s.y - 0.1) < 1e-15);
    CHECK(out.specific_force_m_s2.x == 0.0 && out.specific_force_m_s2.y == 2.0 && out.specific_force_m_s2.z == 5.0);
    // Non-Valid input passes through unchanged.
    ImuSample unavailable = s;
    unavailable.meta.validity = SampleValidity::Unavailable;
    CHECK(apply_imu_calibration(c, unavailable).specific_force_m_s2.x == 1.0);
    // Non-finite calibration is unusable.
    ImuCalibration nan = ImuCalibration::identity();
    nan.accel_bias_m_s2.y = kNaN;
    CHECK(apply_imu_calibration(nan, s).meta.validity == SampleValidity::Invalid);

    MagnetometerSample m;
    m.meta = valid_meta(20);
    m.field_T = {3e-5, 0.0, -4e-5};
    CHECK(apply_mag_calibration(MagCalibration{}, m).meta.validity == SampleValidity::Invalid);
    MagCalibration mc = MagCalibration::identity();
    mc.hard_iron_T = {1e-5, 0.0, 0.0};
    const MagnetometerSample mo = apply_mag_calibration(mc, m);
    CHECK(std::fabs(mo.field_T.x - 2e-5) < 1e-20 && mo.meta.validity == SampleValidity::Valid);
}

void test_vector_statistics() {
    VectorStatistics s;
    CHECK(s.count() == 0 && s.variance().x == 0.0);
    const double xs[] = {1.0, 2.0, 3.0, 4.0};
    for (const double x : xs) {
        CHECK(s.add({x, -x, 10.0}));
    }
    CHECK(!s.add({kNaN, 0, 0}));
    CHECK(s.count() == 4 && s.rejected() == 1);
    CHECK(std::fabs(s.mean().x - 2.5) < 1e-15 && std::fabs(s.mean().y + 2.5) < 1e-15);
    CHECK(std::fabs(s.variance().x - 5.0 / 3.0) < 1e-14);  // sample variance
    CHECK(s.variance().z == 0.0);
    // Numerical stability around a large offset.
    VectorStatistics big;
    for (int i = 0; i < 1000; ++i) {
        (void)big.add({1e9 + (i % 2 == 0 ? 1.0 : -1.0), 0, 0});
    }
    CHECK(std::fabs(big.standard_deviation().x - 1.0) < 1e-3);
    s.reset();
    CHECK(s.count() == 0 && s.rejected() == 0);
}

StationarityLimits limits() {
    StationarityLimits l;
    l.min_samples = 100;
    l.max_gyro_std_rad_s = 0.005;
    l.max_accel_std_m_s2 = 0.1;
    l.gravity_m_s2 = g;
    l.max_gravity_error_m_s2 = 1.5;  // uncalibrated: offsets up to 80 mg plus 3 % scale
    return l;
}

void test_gyro_bias_from_datasheet_sensor() {
    for (std::uint64_t seed = 1; seed <= 10; ++seed) {
        DeterministicRandom draw(seed);
        const SimulatedImuConfig cfg = mpu6050_datasheet_imu_config(draw, 44.0, 44.0);
        SimulatedImu imu(cfg, seed);
        VectorStatistics gs;
        VectorStatistics as;
        SensorTruth t;
        t.body_to_world = quaternion_from_euler(0.1, -0.05, 1.0);
        for (int i = 0; i < 400; ++i) {
            t.timestamp_us = static_cast<std::uint64_t>(i) * 5000;
            const RawImuReading r = imu.measure(t);
            (void)gs.add(r.gyro_rad_s);
            (void)as.add(r.specific_force_m_s2);
        }
        const GyroBiasResult b = estimate_gyro_bias(gs, as, limits());
        CHECK(b.status == StationarityResult::Stationary);
        // The mean includes the cross-axis term (zero at rest) and the bias walk.
        const Vector3 err = sub(b.bias_rad_s, imu.true_gyro_bias());
        CHECK(norm(err) < 6.0 * norm(b.bias_standard_error_rad_s) + 1e-4);
        CHECK(b.samples == 400);
    }
}

void test_stationarity_rejections() {
    VectorStatistics gs;
    VectorStatistics as;
    CHECK(estimate_gyro_bias(gs, as, limits()).status == StationarityResult::TooFewSamples);
    StationarityLimits bad = limits();
    bad.max_gyro_std_rad_s = 0.0;
    CHECK(check_stationary(gs, as, bad) == StationarityResult::InvalidLimits);
    // Moving: a slew during the window.
    sensing_support::PiecewiseRotation traj;
    traj.slew({0, 0, 1}, 0.5, 0.3, 0.6);
    SimulatedImu imu(ideal_imu_config(), 1);
    for (int i = 0; i < 400; ++i) {
        const RawImuReading r = imu.measure(traj.at_us(static_cast<std::uint64_t>(i) * 5000));
        (void)gs.add(r.gyro_rad_s);
        (void)as.add(r.specific_force_m_s2);
    }
    const GyroBiasResult moving = estimate_gyro_bias(gs, as, limits());
    CHECK(moving.status == StationarityResult::GyroNotSteady);
    CHECK(moving.bias_rad_s.z == 0.0);  // not reported when not stationary
    // Vibrating accelerometer.
    VectorStatistics g2;
    VectorStatistics a2;
    DeterministicRandom r(4);
    for (int i = 0; i < 200; ++i) {
        (void)g2.add({0, 0, 0});
        (void)a2.add({r.normal(0, 0.5), 0, g});
    }
    CHECK(check_stationary(g2, a2, limits()) == StationarityResult::AccelNotSteady);
    // Wrong gravity magnitude (e.g. accelerometer range misconfigured by 2x).
    VectorStatistics g3;
    VectorStatistics a3;
    for (int i = 0; i < 200; ++i) {
        (void)g3.add({0, 0, 0});
        (void)a3.add({0, 0, 2.0 * g});
    }
    CHECK(check_stationary(g3, a3, limits()) == StationarityResult::GravityMismatch);
}

Vector3 face_vector(AccelFace face) {
    switch (face) {
        case AccelFace::XUp:
            return {g, 0, 0};
        case AccelFace::XDown:
            return {-g, 0, 0};
        case AccelFace::YUp:
            return {0, g, 0};
        case AccelFace::YDown:
            return {0, -g, 0};
        case AccelFace::ZUp:
            return {0, 0, g};
        case AccelFace::ZDown:
            return {0, 0, -g};
    }
    return {};
}

void test_six_position_exact() {
    Matrix3 m = Matrix3::diagonal({1.02, 0.97, 1.01});
    m.m[0][1] = 0.015;
    m.m[1][2] = -0.01;
    m.m[2][0] = 0.02;
    const Vector3 b{0.3, -0.2, 0.6};
    SixPositionInput in;
    for (std::size_t i = 0; i < 6; ++i) {
        in.mean_m_s2[i] = add(mul(m, face_vector(static_cast<AccelFace>(i))), b);
        in.present[i] = true;
    }
    ImuCalibration cal = ImuCalibration::identity();
    SixPositionReport rep;
    CHECK(calibrate_accel_six_position(in, g, cal, rep));
    CHECK(rep.valid && rep.bias_consistency_m_s2 < 1e-12 && rep.max_gravity_error_m_s2 < 1e-12);
    CHECK(norm(sub(cal.accel_bias_m_s2, b)) < 1e-12);
    Matrix3 m_inv;
    CHECK(inverse3(m, m_inv));
    CHECK(max_abs_diff(cal.accel_correction, m_inv) < 1e-12);
    // The gyro part is not touched.
    CHECK(cal.gyro_correction.m[1][1] == 1.0);

    SixPositionInput missing = in;
    missing.present[3] = false;
    CHECK(!calibrate_accel_six_position(missing, g, cal, rep) && !rep.valid);
    SixPositionInput swapped = in;  // XUp and XDown exchanged: negative scale
    swapped.mean_m_s2[0] = in.mean_m_s2[1];
    swapped.mean_m_s2[1] = in.mean_m_s2[0];
    CHECK(!calibrate_accel_six_position(swapped, g, cal, rep));
    SixPositionInput nan = in;
    nan.mean_m_s2[4].z = kNaN;
    CHECK(!calibrate_accel_six_position(nan, g, cal, rep));
    CHECK(!calibrate_accel_six_position(in, 0.0, cal, rep));
}

void test_six_position_with_datasheet_sensor() {
    for (std::uint64_t seed = 1; seed <= 10; ++seed) {
        DeterministicRandom draw(100 + seed);
        const SimulatedImuConfig cfg = mpu6050_datasheet_imu_config(draw, 44.0, 44.0);
        SimulatedImu imu(cfg, seed);
        // Body attitudes that put each face up (world Z up).
        const Quaternion attitudes[6] = {
            quaternion_from_euler(0, -kPi / 2, 0),  // body +X up
            quaternion_from_euler(0, kPi / 2, 0),   // body +X down
            quaternion_from_euler(kPi / 2, 0, 0),   // body +Y up
            quaternion_from_euler(-kPi / 2, 0, 0),  // body +Y down
            Quaternion::identity(),                 // body +Z up
            quaternion_from_euler(kPi, 0, 0),       // body +Z down
        };
        SixPositionInput in;
        std::uint64_t t = 0;
        for (std::size_t f = 0; f < 6; ++f) {
            VectorStatistics s;
            SensorTruth truth;
            truth.body_to_world = attitudes[f];
            for (int i = 0; i < 400; ++i) {
                truth.timestamp_us = t;
                t += 5000;
                (void)s.add(imu.measure(truth).specific_force_m_s2);
            }
            in.mean_m_s2[f] = s.mean();
            in.present[f] = true;
            CHECK(norm(sub(rotate_inverse(attitudes[f], {0, 0, g}), face_vector(static_cast<AccelFace>(f)))) < 1e-9);
        }
        ImuCalibration cal = ImuCalibration::identity();
        SixPositionReport rep;
        CHECK(calibrate_accel_six_position(in, g, cal, rep));
        // Tilt error after calibration at random attitudes: well below 0.1 deg
        // (before calibration the datasheet offsets alone allow several degrees).
        DeterministicRandom r(seed);
        double worst_before = 0.0;
        double worst_after = 0.0;
        for (int k = 0; k < 50; ++k) {
            SensorTruth truth;
            truth.timestamp_us = t;
            t += 5000;
            truth.body_to_world = quaternion_from_rotation_vector(scale(random_unit(r), r.uniform(0, kPi)));
            VectorStatistics s;
            for (int i = 0; i < 100; ++i) {
                truth.timestamp_us = t;
                t += 5000;
                (void)s.add(imu.measure(truth).specific_force_m_s2);
            }
            const Vector3 up_true = rotate_inverse(truth.body_to_world, {0, 0, 1});
            ImuSample sample;
            sample.meta = valid_meta(t);
            sample.specific_force_m_s2 = s.mean();
            const Vector3 corrected = apply_imu_calibration(cal, sample).specific_force_m_s2;
            Vector3 u_raw;
            Vector3 u_cor;
            (void)try_normalize(s.mean(), u_raw);
            (void)try_normalize(corrected, u_cor);
            worst_before = std::fmax(worst_before, std::acos(std::fmin(1.0, dot(u_raw, up_true))));
            worst_after = std::fmax(worst_after, std::acos(std::fmin(1.0, dot(u_cor, up_true))));
        }
        CHECK(worst_after < 0.1 * kDegToRad);
        CHECK(worst_after < worst_before);
    }
}

std::vector<Vector3> sphere_samples(DeterministicRandom& r, std::size_t n, double radius, const Matrix3& m,
                                    const Vector3& center, double noise) {
    std::vector<Vector3> out;
    for (std::size_t i = 0; i < n; ++i) {
        const Vector3 x = scale(random_unit(r), radius);
        Vector3 y = add(mul(m, x), center);
        y = add(y, {r.normal(0, noise), r.normal(0, noise), r.normal(0, noise)});
        out.push_back(y);
    }
    return out;
}

Matrix3 symmetric_soft_iron() {
    Matrix3 m = Matrix3::diagonal({1.05, 0.93, 1.02});
    m.m[0][1] = m.m[1][0] = 0.03;
    m.m[0][2] = m.m[2][0] = -0.02;
    m.m[1][2] = m.m[2][1] = 0.025;
    return m;
}

void test_ellipsoid_exact_recovery() {
    DeterministicRandom r(10);
    const double radius = 45e-6;
    const Matrix3 m = symmetric_soft_iron();
    const Vector3 center{8e-5, -3e-5, 6e-5};  // hard iron larger than the field itself
    const std::vector<Vector3> s = sphere_samples(r, 400, radius, m, center, 0.0);
    EllipsoidFitConfig cfg;
    cfg.target_radius = radius;
    EllipsoidFitResult fit;
    CHECK(fit_ellipsoid(s.data(), s.size(), cfg, fit));
    CHECK(fit.status == EllipsoidFitStatus::Ok);
    CHECK(norm(sub(fit.center, center)) < 1e-15);
    Matrix3 m_inv;
    CHECK(inverse3(m, m_inv));
    CHECK(max_abs_diff(fit.correction, m_inv) < 1e-9);
    CHECK(fit.residual_rms_relative < 1e-10);
    CHECK(fit.coverage > 0.25);
    CHECK(fit.samples_used == 400 && fit.outliers_excluded == 0);
    // Volume-equivalent radius when the target is not given.
    EllipsoidFitResult fit2;
    CHECK(fit_ellipsoid(s.data(), s.size(), EllipsoidFitConfig{}, fit2));
    CHECK(std::fabs(fit2.radius - radius * std::cbrt(determinant(m))) < 1e-15);
}

void test_ellipsoid_with_datasheet_noise_and_heading_accuracy() {
    DeterministicRandom draw(11);
    const Vector3 field = example_field_world_T();
    const SimulatedMagConfig cfg = lis3mdl_datasheet_mag_config(draw, field);
    SimulatedMagnetometer mag(cfg, 3);
    DeterministicRandom r(12);
    std::vector<Vector3> s;
    for (int i = 0; i < 600; ++i) {
        SensorTruth t;
        t.timestamp_us = static_cast<std::uint64_t>(i) * 12500;
        t.body_to_world = quaternion_from_rotation_vector(scale(random_unit(r), r.uniform(0, kPi)));
        s.push_back(mag.measure(t).field_T);
    }
    EllipsoidFitConfig fc;
    fc.target_radius = norm(field);
    EllipsoidFitResult fit;
    CHECK(fit_ellipsoid(s.data(), s.size(), fc, fit));
    CHECK(norm(sub(fit.center, cfg.field.constant_bias)) < 0.3e-6);  // hard iron within 0.3 uT
    CHECK(fit.residual_rms_relative < 0.02);
    const MagCalibration cal = mag_calibration_from_fit(fit);
    CHECK(cal.valid);
    // Direction error of corrected readings at new random attitudes.
    double worst = 0.0;
    for (int k = 0; k < 200; ++k) {
        SensorTruth t;
        t.timestamp_us = 10000000 + static_cast<std::uint64_t>(k) * 12500;
        t.body_to_world = quaternion_from_rotation_vector(scale(random_unit(r), r.uniform(0, kPi)));
        MagnetometerSample sample;
        sample.meta = valid_meta(t.timestamp_us);
        sample.field_T = mag.measure(t).field_T;
        const Vector3 corrected = apply_mag_calibration(cal, sample).field_T;
        Vector3 u;
        Vector3 truth_u;
        (void)try_normalize(corrected, u);
        (void)try_normalize(rotate_inverse(t.body_to_world, field), truth_u);
        worst = std::fmax(worst, std::acos(std::fmin(1.0, dot(u, truth_u))));
    }
    CHECK(worst < 2.0 * kDegToRad);
}

void test_ellipsoid_failures_and_outliers() {
    DeterministicRandom r(13);
    const Matrix3 m = symmetric_soft_iron();
    const Vector3 c{1e-5, 2e-5, -1e-5};
    EllipsoidFitResult fit;
    // Too few samples.
    std::vector<Vector3> few = sphere_samples(r, 20, 45e-6, m, c, 0.0);
    CHECK(!fit_ellipsoid(few.data(), few.size(), EllipsoidFitConfig{}, fit));
    CHECK(fit.status == EllipsoidFitStatus::TooFewSamples);
    // Non-finite sample.
    std::vector<Vector3> s = sphere_samples(r, 200, 45e-6, m, c, 0.0);
    s[50].y = kNaN;
    CHECK(!fit_ellipsoid(s.data(), s.size(), EllipsoidFitConfig{}, fit));
    CHECK(fit.status == EllipsoidFitStatus::NonFiniteSample);
    // Rotation in one plane only (yaw sweep with fixed tilt): soft iron about the
    // missing axis is not observable -> refused.
    std::vector<Vector3> planar;
    for (int i = 0; i < 300; ++i) {
        const double a = 2.0 * kPi * i / 300.0;
        planar.push_back(add(mul(m, Vector3{45e-6 * std::cos(a), 45e-6 * std::sin(a), 0.0}), c));
    }
    CHECK(!fit_ellipsoid(planar.data(), planar.size(), EllipsoidFitConfig{}, fit));
    CHECK(fit.status == EllipsoidFitStatus::Degenerate || fit.status == EllipsoidFitStatus::NotAnEllipsoid ||
          fit.status == EllipsoidFitStatus::PoorCoverage);
    // Small cap of directions: fits but coverage is reported as poor.
    std::vector<Vector3> cap;
    for (int i = 0; i < 300; ++i) {
        Vector3 d = random_unit(r);
        d = {d.x * 0.25, d.y * 0.25, 1.0};
        Vector3 u;
        (void)try_normalize(d, u);
        cap.push_back(add(mul(m, scale(u, 45e-6)), add(c, {r.normal(0, 1e-8), r.normal(0, 1e-8), r.normal(0, 1e-8)})));
    }
    const bool cap_ok = fit_ellipsoid(cap.data(), cap.size(), EllipsoidFitConfig{}, fit);
    CHECK(!cap_ok);
    CHECK(fit.status != EllipsoidFitStatus::Ok);
    // Identical points.
    std::vector<Vector3> same(100, Vector3{1e-5, 1e-5, 1e-5});
    CHECK(!fit_ellipsoid(same.data(), same.size(), EllipsoidFitConfig{}, fit));
    CHECK(!fit_ellipsoid(nullptr, 100, EllipsoidFitConfig{}, fit));
    CHECK(fit.status == EllipsoidFitStatus::InvalidConfig);
    EllipsoidFitConfig bad;
    bad.target_radius = kNaN;
    CHECK(!fit_ellipsoid(s.data(), s.size(), bad, fit));
    // Outliers: 5 % of samples pushed 25 % outwards (e.g. a motor nearby).
    std::vector<Vector3> o = sphere_samples(r, 400, 45e-6, m, c, 0.2e-6);
    for (std::size_t i = 0; i < o.size(); i += 20) {
        o[i] = add(c, scale(sub(o[i], c), 1.25));
    }
    EllipsoidFitConfig oc;
    oc.target_radius = 45e-6;
    EllipsoidFitConfig no_reject = oc;
    no_reject.outlier_passes = 0;
    EllipsoidFitResult with;
    EllipsoidFitResult without;
    CHECK(fit_ellipsoid(o.data(), o.size(), oc, with));
    CHECK(fit_ellipsoid(o.data(), o.size(), no_reject, without));
    std::printf("outliers excluded: %u of 20 injected\n", with.outliers_excluded);
    CHECK(with.outliers_excluded >= 20 && with.outliers_excluded <= 26);
    CHECK(norm(sub(with.center, c)) < norm(sub(without.center, c)));
    CHECK(norm(sub(with.center, c)) < 0.2e-6);
    CHECK(with.residual_rms_relative < without.residual_rms_relative);
    // Invalid fit gives an invalid calibration.
    EllipsoidFitResult failed;
    failed.status = EllipsoidFitStatus::PoorCoverage;
    CHECK(!mag_calibration_from_fit(failed).valid);
}
}  // namespace

int main() {
    test_apply_rules();
    test_vector_statistics();
    test_gyro_bias_from_datasheet_sensor();
    test_stationarity_rejections();
    test_six_position_exact();
    test_six_position_with_datasheet_sensor();
    test_ellipsoid_exact_recovery();
    test_ellipsoid_with_datasheet_noise_and_heading_accuracy();
    test_ellipsoid_failures_and_outliers();
    return finish("sensing.sensor_calibration");
}
