#pragma once

// Full-attitude estimator (S3, Sensing-owned): multiplicative extended Kalman
// filter (MEKF) with online gyro-bias estimation.
//
// State:  q_WB (Hamilton, body -> world) and residual gyro bias b (rad/s).
// Error:  6 components, dx = [dtheta (body axes, rad), db (rad/s)], with the
//         true attitude q = q_hat (x) Exp(dtheta) and b = b_hat + db.
// Inputs: CALIBRATED S1 samples (after apply_imu_calibration /
//         apply_mag_calibration). Plant truth is never an input.
//
//   propagation   gyro, midpoint rate (w_prev + w_now)/2 - b, exact rotation
//   accelerometer gravity direction update, gated (|f| ~ g, low rate, chi^2)
//   magnetometer  HEADING-ONLY update: the horizontal field direction corrects
//                 yaw; the exact linearization (including its small tilt
//                 coupling) is used, so field inclination errors do not tilt
//                 the estimate. Gated (magnitude, dip angle, chi^2).
//   direction     generic body/world unit-vector update for later visual aiding (S8)
//
// Initialization: a stationary window gives the gravity direction and the
// initial residual gyro bias. Heading is either
//   InitialHeading         world X is defined by the initial heading (yaw =
//                          initial_yaw_rad, contract v0.1: "yaw zero is the
//                          declared initial/reference direction"), and the
//                          magnetic reference is measured at that moment; or
//   FixedMagneticReference the world magnetic field direction is supplied (TRIAD).
//
// Output (Attitude3DEstimate): timestamp = time of the last gyro propagation.
// Unavailable before initialization; Invalid while the 1-sigma attitude
// uncertainty exceeds the configured limit; Valid otherwise. No gyro data means
// no propagation, so the timestamp ages and consumers see Stale (S1 checks):
// the estimator never fabricates a newer estimate.
//
// Pure C++17 on S1 types, fixed-size matrices, no allocation, clocks or I/O.
// Cost per IMU step is a few thousand floating-point operations (6x6 matrices).

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>

#include "adcs/attitude_initialization.hpp"
#include "adcs/data_types.hpp"
#include "adcs/rotation_math.hpp"
#include "adcs/sample_validation.hpp"
#include "adcs/sensor_calibration.hpp"
#include "adcs/small_linear_algebra.hpp"

namespace adcs {

enum class HeadingReference : std::uint8_t { InitialHeading, FixedMagneticReference };

enum class EstimatorState : std::uint8_t {
    WaitingForData,  // nothing accepted yet in this epoch
    Initializing,    // collecting a stationary window
    Running          // propagating and updating
};

struct AttitudeEstimatorConfig {
    // Inputs must carry this clock domain and epoch.
    ClockDomain clock_domain = ClockDomain::Monotonic;
    std::uint32_t epoch = 0;

    // Process noise.
    double gyro_noise_std_rad_s = 0.0;               // per-sample white noise, > 0
    double gyro_bias_walk_rad_s_per_sqrt_s = 0.0;    // residual bias random walk, >= 0
    // Rate-proportional process noise for uncalibrated gyro scale/cross-axis
    // errors: an extra per-step attitude sigma of fraction * |omega| * dt. >= 0.
    // Systematic errors are not white; this only keeps the covariance from
    // becoming overconfident during rotations.
    double gyro_scale_error_fraction = 0.0;

    // Accelerometer (gravity direction) aiding.
    double gravity_m_s2 = 9.80665;
    double accel_direction_sigma_rad = 0.0;          // > 0
    double accel_magnitude_tolerance_m_s2 = 0.0;     // > 0: reject when | |f| - g | larger
    double accel_max_rate_rad_s = 0.0;               // > 0: reject when |omega| larger
    double accel_gate_chi2 = 16.27;                  // 3 dof, 0.999; <= 0 disables
    // Vibration robustness (S9), both >= 0, 0 disables:
    //  * the scatter of the measured gravity direction about its own running
    //    mean (exponential, this time constant) is added to the measurement
    //    noise, so vibration is not gated selectively (a sinusoid dwells near
    //    its peaks, and a too-small sigma makes the gate lock onto one side);
    //  * the rotation gate uses the body rate low-passed with this time
    //    constant, so a zero-mean angular vibration does not stop all updates.
    double accel_scatter_time_constant_s = 0.0;
    double accel_rate_filter_time_constant_s = 0.0;

    // Magnetometer (heading) aiding.
    bool use_magnetometer = true;
    HeadingReference heading_reference = HeadingReference::InitialHeading;
    double initial_yaw_rad = 0.0;                    // InitialHeading mode
    Vector3 magnetic_reference_world;                // FixedMagneticReference mode (any units)
    double mag_direction_sigma_rad = 0.0;            // > 0
    double mag_magnitude_tolerance_fraction = 0.0;   // > 0, relative to the initial magnitude
    double mag_dip_tolerance_rad = 0.0;              // > 0, relative to the initial dip angle
    double mag_min_horizontal_fraction = 0.2;        // |horizontal| / |field| lower limit
    double mag_gate_chi2 = 10.83;                    // 1 dof, 0.999; <= 0 disables
    std::uint64_t mag_max_time_offset_us = 0;        // |t_mag - t_state| limit

    // Timing.
    std::uint64_t max_gyro_interval_us = 0;          // > 0: longer gaps re-initialize

    // Initialization.
    std::uint64_t init_duration_us = 0;              // > 0
    std::uint32_t init_min_imu_samples = 20;
    std::uint32_t init_min_mag_samples = 5;
    double init_max_gyro_std_rad_s = 0.0;            // > 0
    double init_max_accel_std_m_s2 = 0.0;            // > 0
    double init_max_gravity_error_m_s2 = 0.0;        // > 0
    double init_tilt_sigma_rad = 0.0;                // > 0
    double init_heading_sigma_rad = 0.0;             // > 0
    double init_bias_sigma_rad_s = 0.0;              // > 0

    // Output validity.
    double max_attitude_sigma_rad = 0.0;             // > 0
};

struct EstimatorDiagnostics {
    std::uint32_t imu_rejected = 0;          // bad metadata / representation / order / source
    std::uint32_t mag_rejected_input = 0;    // bad metadata / representation / source
    std::uint32_t propagations = 0;
    std::uint32_t accel_updates = 0;
    std::uint32_t accel_rejected_magnitude = 0;
    std::uint32_t accel_rejected_rate = 0;
    std::uint32_t accel_rejected_gate = 0;
    std::uint32_t mag_updates = 0;
    std::uint32_t mag_rejected_time = 0;
    std::uint32_t mag_rejected_magnitude = 0;
    std::uint32_t mag_rejected_dip = 0;
    std::uint32_t mag_rejected_horizontal = 0;
    std::uint32_t mag_rejected_gate = 0;
    std::uint32_t direction_updates = 0;
    std::uint32_t direction_rejected = 0;
    std::uint32_t init_restarts = 0;         // stationary window not accepted
    std::uint32_t reinitializations = 0;     // gyro gap or numerical fault while running
};

[[nodiscard]] inline bool estimator_config_ok(const AttitudeEstimatorConfig& c) noexcept {
    auto pos = [](double v) { return v > 0.0 && std::isfinite(v); };
    bool ok = is_declared(c.clock_domain) && pos(c.gyro_noise_std_rad_s) &&
              c.gyro_bias_walk_rad_s_per_sqrt_s >= 0.0 && std::isfinite(c.gyro_bias_walk_rad_s_per_sqrt_s) &&
              c.gyro_scale_error_fraction >= 0.0 && std::isfinite(c.gyro_scale_error_fraction) &&
              pos(c.gravity_m_s2) && pos(c.accel_direction_sigma_rad) && pos(c.accel_magnitude_tolerance_m_s2) &&
              pos(c.accel_max_rate_rad_s) && std::isfinite(c.accel_gate_chi2) &&
              c.accel_scatter_time_constant_s >= 0.0 && std::isfinite(c.accel_scatter_time_constant_s) &&
              c.accel_rate_filter_time_constant_s >= 0.0 && std::isfinite(c.accel_rate_filter_time_constant_s) &&
              c.max_gyro_interval_us > 0 &&
              c.init_duration_us > 0 && c.init_min_imu_samples >= 2 && pos(c.init_max_gyro_std_rad_s) &&
              pos(c.init_max_accel_std_m_s2) && pos(c.init_max_gravity_error_m_s2) && pos(c.init_tilt_sigma_rad) &&
              pos(c.init_heading_sigma_rad) && pos(c.init_bias_sigma_rad_s) && pos(c.max_attitude_sigma_rad) &&
              std::isfinite(c.initial_yaw_rad);
    if (c.use_magnetometer) {
        ok = ok && pos(c.mag_direction_sigma_rad) && pos(c.mag_magnitude_tolerance_fraction) &&
             pos(c.mag_dip_tolerance_rad) && c.mag_min_horizontal_fraction > 0.0 &&
             c.mag_min_horizontal_fraction < 1.0 && std::isfinite(c.mag_gate_chi2) && c.mag_max_time_offset_us > 0 &&
             c.init_min_mag_samples >= 1;
        if (c.heading_reference == HeadingReference::FixedMagneticReference) {
            Vector3 u;
            ok = ok && try_normalize(c.magnetic_reference_world, u) &&
                 std::sqrt(u.x * u.x + u.y * u.y) >= c.mag_min_horizontal_fraction;
        } else {
            ok = ok && c.heading_reference == HeadingReference::InitialHeading;
        }
    } else {
        // Without a magnetometer the heading is defined at initialization only.
        ok = ok && c.heading_reference == HeadingReference::InitialHeading;
    }
    return ok;
}

// Starting configuration for an MPU-6050 (+-250 deg/s, +-2 g, about 44 Hz
// bandwidth, 200 Hz) and an LIS3MDL (+-4 gauss, 80 Hz) AFTER static
// calibration. Tuned only in SIMULATION with the S2 datasheet-noise profiles
// (Docs/firmware/S3_CALIBRATION_AND_ESTIMATION.md lists every value and why).
// It is a starting point: retune with recordings from the real cube.
[[nodiscard]] inline AttitudeEstimatorConfig mpu6050_lis3mdl_starting_config(ClockDomain domain,
                                                                            std::uint32_t epoch) noexcept {
    AttitudeEstimatorConfig c;
    c.clock_domain = domain;
    c.epoch = epoch;
    c.gyro_noise_std_rad_s = 1.0e-3;  // datasheet 5.8e-4 at 44 Hz, with margin
    c.gyro_bias_walk_rad_s_per_sqrt_s = 5.0e-5;
    c.gyro_scale_error_fraction = 0.3;  // simulation-tuned: covers +-2 % cross-axis during slews
    c.gravity_m_s2 = 9.80665;
    c.accel_direction_sigma_rad = 0.03;
    c.accel_magnitude_tolerance_m_s2 = 0.3;
    c.accel_max_rate_rad_s = 0.5;
    c.accel_gate_chi2 = 16.27;
    c.accel_scatter_time_constant_s = 1.0;      // S9 vibration sweeps (hypothetical amplitudes)
    c.accel_rate_filter_time_constant_s = 0.1;
    c.use_magnetometer = true;
    c.heading_reference = HeadingReference::InitialHeading;
    c.initial_yaw_rad = 0.0;
    c.mag_direction_sigma_rad = 0.03;
    c.mag_magnitude_tolerance_fraction = 0.1;
    c.mag_dip_tolerance_rad = 5.0 * kPi / 180.0;
    c.mag_min_horizontal_fraction = 0.2;
    c.mag_gate_chi2 = 10.83;
    c.mag_max_time_offset_us = 20000;
    c.max_gyro_interval_us = 50000;
    c.init_duration_us = 2000000;
    c.init_min_imu_samples = 100;
    c.init_min_mag_samples = 20;
    c.init_max_gyro_std_rad_s = 0.01;
    c.init_max_accel_std_m_s2 = 0.2;
    c.init_max_gravity_error_m_s2 = 0.5;
    c.init_tilt_sigma_rad = 0.02;
    c.init_heading_sigma_rad = 0.02;
    c.init_bias_sigma_rad_s = 0.002;
    c.max_attitude_sigma_rad = 0.1;
    return c;
}

namespace estimator_detail {

using Mat6 = Mat<6, 6>;

inline const Vector3 kWorldUp{0.0, 0.0, 1.0};

// Heading (rad) of the horizontal projection of a world vector.
[[nodiscard]] inline double heading_of(const Vector3& w) noexcept { return std::atan2(w.y, w.x); }

[[nodiscard]] inline double horizontal_norm(const Vector3& w) noexcept { return std::sqrt(w.x * w.x + w.y * w.y); }

// Dip (inclination) angle, positive when the field points below the horizon.
[[nodiscard]] inline double dip_of(const Vector3& w) noexcept { return std::atan2(-w.z, horizontal_norm(w)); }

// Innovation and Jacobian of the heading pseudo-measurement:
//   nu = wrap(heading(m_ref) - heading(R_hat m_b)) ~= H dtheta,
//   H  = ( R_hat^T (m_ref x g) )^T,  g = (e_z x m_ref) / |m_ref,horizontal|^2.
// Exposed for the finite-difference test of the linearization.
struct HeadingLinearization {
    double innovation = 0.0;
    Vector3 h_theta;  // row of H for dtheta (body axes)
};

[[nodiscard]] inline HeadingLinearization heading_linearization(const Quaternion& q_hat, const Vector3& m_body,
                                                               const Vector3& m_ref_world) noexcept {
    HeadingLinearization out;
    const Vector3 m_world = rotate(q_hat, m_body);
    out.innovation = wrap_angle(heading_of(m_ref_world) - heading_of(m_world));
    const double h2 = m_ref_world.x * m_ref_world.x + m_ref_world.y * m_ref_world.y;
    const Vector3 g = scale(cross(kWorldUp, m_ref_world), 1.0 / h2);
    out.h_theta = rotate_inverse(q_hat, cross(m_ref_world, g));
    return out;
}

// Joseph-form covariance update P' = (I - K H) P (I - K H)^T + K R K^T for an
// M-dimensional measurement. Equal to (I - K H) P for the optimal gain, but
// stays symmetric positive semi-definite with rounding or a sub-optimal gain.
template <std::size_t M>
[[nodiscard]] inline Mat6 joseph_update(const Mat6& p, const Mat<6, M>& k, const Mat<M, 6>& h,
                                        const Mat<M, M>& r) noexcept {
    const Mat6 ikh = Mat6::identity() - k * h;
    Mat6 out = ikh * p * transpose(ikh) + k * r * transpose(k);
    symmetrize(out);
    return out;
}

}  // namespace estimator_detail

class AttitudeEstimator {
public:
    explicit AttitudeEstimator(const AttitudeEstimatorConfig& config) noexcept
        : cfg_(config), config_ok_(estimator_config_ok(config)) {
        reset(config.epoch);
    }

    [[nodiscard]] bool config_valid() const noexcept { return config_ok_; }

    // Starts a new epoch: forgets the state, the source and the counters.
    void reset(std::uint32_t epoch) noexcept {
        cfg_.epoch = epoch;
        state_ = EstimatorState::WaitingForData;
        diag_ = {};
        has_source_ = false;
        restart_initialization();
    }

    // Gyro propagation followed by the accelerometer update. The sample must be
    // Valid, finite, in the configured clock domain and epoch, newer than the
    // previous one and from the same source as the run.
    void process_imu(const ImuSample& s) noexcept {
        if (!input_ok(s.meta, check_imu(s, input_context(s.meta)))) {
            ++diag_.imu_rejected;
            return;
        }
        if (has_last_imu_ && s.meta.timestamp_us <= last_imu_us_) {
            ++diag_.imu_rejected;
            return;
        }
        if (state_ == EstimatorState::Running) {
            const std::uint64_t dt_us = s.meta.timestamp_us - t_state_us_;
            if (dt_us > cfg_.max_gyro_interval_us) {
                ++diag_.reinitializations;
                restart_initialization();
                accumulate_initialization(s);
                return;
            }
            propagate(dt_us, last_gyro_, s.gyro_rad_s);
            t_state_us_ = s.meta.timestamp_us;
            last_gyro_ = s.gyro_rad_s;
            last_imu_us_ = s.meta.timestamp_us;
            const double dt = static_cast<double>(dt_us) * 1e-6;
            rate_lp_ = low_pass(rate_lp_, sub(last_gyro_, bias_), dt, cfg_.accel_rate_filter_time_constant_s);
            accelerometer_update(s.specific_force_m_s2, dt);
            check_health();
            return;
        }
        accumulate_initialization(s);
    }

    void process_mag(const MagnetometerSample& s) noexcept {
        if (!cfg_.use_magnetometer) {
            return;
        }
        if (!input_ok(s.meta, check_magnetometer(s, input_context(s.meta)))) {
            ++diag_.mag_rejected_input;
            return;
        }
        if (state_ == EstimatorState::Initializing) {
            if (s.meta.timestamp_us >= init_start_us_) {
                (void)init_mag_.add(s.field_T);
            }
            return;
        }
        if (state_ != EstimatorState::Running) {
            return;
        }
        const std::uint64_t t = s.meta.timestamp_us;
        const std::uint64_t offset = t > t_state_us_ ? t - t_state_us_ : t_state_us_ - t;
        if (offset > cfg_.mag_max_time_offset_us) {
            ++diag_.mag_rejected_time;
            return;
        }
        magnetometer_update(s.field_T);
        check_health();
    }

    // Generic direction observation for later aiding (S8): `measured_body` and
    // `reference_world` are directions of the same physical vector. The caller
    // is responsible for time alignment (|timestamp - state time| within the
    // magnetometer offset limit is enforced). Returns true when applied.
    bool update_direction(const Vector3& measured_body, const Vector3& reference_world, double sigma_rad,
                          std::uint64_t timestamp_us, double gate_chi2 = 16.27) noexcept {
        if (state_ != EstimatorState::Running || !(sigma_rad > 0.0) || !std::isfinite(sigma_rad)) {
            ++diag_.direction_rejected;
            return false;
        }
        const std::uint64_t offset =
            timestamp_us > t_state_us_ ? timestamp_us - t_state_us_ : t_state_us_ - timestamp_us;
        Vector3 y;
        Vector3 r;
        if (offset > cfg_.mag_max_time_offset_us || !try_normalize(measured_body, y) ||
            !try_normalize(reference_world, r)) {
            ++diag_.direction_rejected;
            return false;
        }
        if (!vector_update(y, r, sigma_rad, gate_chi2)) {
            ++diag_.direction_rejected;
            return false;
        }
        ++diag_.direction_updates;
        check_health();
        return true;
    }

    [[nodiscard]] Attitude3DEstimate estimate() const noexcept {
        Attitude3DEstimate a;
        a.meta.clock_domain = cfg_.clock_domain;
        a.meta.epoch = cfg_.epoch;
        a.meta.source = has_source_ ? source_ : DataSource::Fixture;
        a.meta.timestamp_us = state_ == EstimatorState::Running ? t_state_us_ : 0;
        if (!config_ok_ || state_ != EstimatorState::Running) {
            a.meta.validity = SampleValidity::Unavailable;
            return a;
        }
        a.meta.validity = attitude_sigma_rad() <= cfg_.max_attitude_sigma_rad ? SampleValidity::Valid
                                                                                : SampleValidity::Invalid;
        a.body_to_world = q_;
        a.body_rate_rad_s = sub(last_gyro_, bias_);
        if (a.meta.validity != SampleValidity::Valid) {
            a.body_to_world = {};
            a.body_rate_rad_s = {};
        }
        return a;
    }

    [[nodiscard]] EstimatorState state() const noexcept { return state_; }
    [[nodiscard]] const EstimatorDiagnostics& diagnostics() const noexcept { return diag_; }
    [[nodiscard]] const AttitudeEstimatorConfig& config() const noexcept { return cfg_; }
    // Internal values for evaluation and telemetry diagnostics (meaningful only while Running).
    [[nodiscard]] Quaternion attitude() const noexcept { return q_; }
    [[nodiscard]] Vector3 gyro_bias_rad_s() const noexcept { return bias_; }
    [[nodiscard]] Vector3 magnetic_reference_world() const noexcept { return mag_ref_world_; }
    // Accelerometer direction sigma used by the last update (configured value
    // plus the observed scatter): a vibration indicator.
    [[nodiscard]] double accel_sigma_rad() const noexcept { return accel_sigma_used_; }
    [[nodiscard]] const Mat<6, 6>& covariance() const noexcept { return p_; }

    // 1-sigma attitude uncertainty: sqrt of the largest eigenvalue of the
    // attitude covariance block (rad).
    [[nodiscard]] double attitude_sigma_rad() const noexcept {
        Matrix3 pa;
        for (std::size_t i = 0; i < 3; ++i) {
            for (std::size_t j = 0; j < 3; ++j) {
                pa.m[i][j] = p_.m[i][j];
            }
        }
        SymmetricEigen3 e;
        if (!symmetric_eigen3(pa, e) || !(e.values.z >= 0.0)) {
            return std::numeric_limits<double>::infinity();
        }
        return std::sqrt(e.values.z);
    }

    // 1-sigma uncertainty of the rotation about world up (heading), rad.
    [[nodiscard]] double heading_sigma_rad() const noexcept {
        const Vector3 u = rotate_inverse(q_, estimator_detail::kWorldUp);
        const Vec<3> uv{u.x, u.y, u.z};
        double s = 0.0;
        for (std::size_t i = 0; i < 3; ++i) {
            for (std::size_t j = 0; j < 3; ++j) {
                s += uv[i] * p_.m[i][j] * uv[j];
            }
        }
        return s >= 0.0 ? std::sqrt(s) : std::numeric_limits<double>::infinity();
    }

private:
    using Mat6 = estimator_detail::Mat6;

    [[nodiscard]] TimeContext input_context(const SampleMeta& m) const noexcept {
        // Freshness is not judged here (now = sample time); domain/epoch and
        // representation are, through the shared S1 classification.
        return {m.timestamp_us, cfg_.clock_domain, cfg_.epoch, 0};
    }

    [[nodiscard]] bool input_ok(const SampleMeta& m, DataCheck check) noexcept {
        if (!config_ok_ || check != DataCheck::Usable) {
            return false;
        }
        if (m.source == DataSource::Fixture) {
            return false;  // fixtures never drive the estimator
        }
        if (!has_source_) {
            has_source_ = true;
            source_ = m.source;
            return true;
        }
        return m.source == source_;
    }

    void restart_initialization() noexcept {
        init_gyro_.reset();
        init_accel_.reset();
        init_mag_.reset();
        init_started_ = false;
        init_start_us_ = 0;
        has_last_imu_ = false;
        last_imu_us_ = 0;
        if (state_ == EstimatorState::Running) {
            state_ = EstimatorState::Initializing;
        }
    }

    void accumulate_initialization(const ImuSample& s) noexcept {
        if (!init_started_) {
            init_started_ = true;
            init_start_us_ = s.meta.timestamp_us;
            state_ = EstimatorState::Initializing;
        }
        (void)init_gyro_.add(s.gyro_rad_s);
        (void)init_accel_.add(s.specific_force_m_s2);
        has_last_imu_ = true;
        last_imu_us_ = s.meta.timestamp_us;
        last_gyro_ = s.gyro_rad_s;
        if (s.meta.timestamp_us - init_start_us_ >= cfg_.init_duration_us) {
            try_initialize(s.meta.timestamp_us);
        }
    }

    void try_initialize(std::uint64_t t_us) noexcept {
        StationarityLimits limits;
        limits.min_samples = cfg_.init_min_imu_samples;
        limits.max_gyro_std_rad_s = cfg_.init_max_gyro_std_rad_s;
        limits.max_accel_std_m_s2 = cfg_.init_max_accel_std_m_s2;
        limits.gravity_m_s2 = cfg_.gravity_m_s2;
        limits.max_gravity_error_m_s2 = cfg_.init_max_gravity_error_m_s2;
        bool ok = check_stationary(init_gyro_, init_accel_, limits) == StationarityResult::Stationary;
        Quaternion q;
        if (ok && cfg_.use_magnetometer) {
            ok = init_mag_.count() >= cfg_.init_min_mag_samples;
        }
        if (ok) {
            const Vector3 up_body = init_accel_.mean();
            if (cfg_.use_magnetometer && cfg_.heading_reference == HeadingReference::FixedMagneticReference) {
                ok = triad(up_body, init_mag_.mean(), estimator_detail::kWorldUp, cfg_.magnetic_reference_world, q);
            } else {
                ok = attitude_from_gravity(up_body, cfg_.initial_yaw_rad, q);
            }
        }
        if (ok && cfg_.use_magnetometer) {
            const Vector3 m_world = rotate(q, init_mag_.mean());
            const double magnitude = norm(m_world);
            ok = magnitude > 0.0 && estimator_detail::horizontal_norm(m_world) >= cfg_.mag_min_horizontal_fraction * magnitude;
            if (ok) {
                mag_magnitude_ = magnitude;
                mag_dip_ = estimator_detail::dip_of(m_world);
                mag_ref_world_ = cfg_.heading_reference == HeadingReference::FixedMagneticReference
                                     ? cfg_.magnetic_reference_world
                                     : m_world;
            }
        }
        if (!ok) {
            ++diag_.init_restarts;
            restart_initialization();
            state_ = EstimatorState::Initializing;
            return;
        }
        q_ = q;
        bias_ = init_gyro_.mean();
        // Attitude covariance: tilt about world X/Y, heading about world Z,
        // expressed in body axes: P = R^T diag(st^2, st^2, sh^2) R.
        const Matrix3 r = to_rotation_matrix(q_);
        const Matrix3 d = Matrix3::diagonal({cfg_.init_tilt_sigma_rad * cfg_.init_tilt_sigma_rad,
                                             cfg_.init_tilt_sigma_rad * cfg_.init_tilt_sigma_rad,
                                             cfg_.init_heading_sigma_rad * cfg_.init_heading_sigma_rad});
        const Matrix3 pa = mul(transpose(r), mul(d, r));
        const double se = max_component(init_gyro_.standard_deviation()) /
                          std::sqrt(static_cast<double>(init_gyro_.count()));
        const double sb = std::fmax(cfg_.init_bias_sigma_rad_s, se);
        p_ = Mat6{};
        for (std::size_t i = 0; i < 3; ++i) {
            for (std::size_t j = 0; j < 3; ++j) {
                p_.m[i][j] = pa.m[i][j];
            }
            p_.m[i + 3][i + 3] = sb * sb;
        }
        symmetrize(p_);
        t_state_us_ = t_us;
        last_imu_us_ = t_us;
        has_last_imu_ = true;
        rate_lp_ = {};
        scatter_started_ = false;
        scatter_var_ = 0.0;
        accel_sigma_used_ = cfg_.accel_direction_sigma_rad;
        state_ = EstimatorState::Running;
    }

    void propagate(std::uint64_t dt_us, const Vector3& w_prev, const Vector3& w_now) noexcept {
        const double dt = static_cast<double>(dt_us) * 1e-6;
        const Vector3 w = sub(scale(add(w_prev, w_now), 0.5), bias_);
        const Quaternion dq = quaternion_from_rotation_vector(scale(w, dt));
        Quaternion qn;
        if (try_normalize(multiply(q_, dq), qn)) {
            q_ = qn;
        }
        // Error transition: dtheta' = R(w dt)^T dtheta - dt db;  db' = db.
        const Matrix3 a = transpose(to_rotation_matrix(dq));
        Mat6 phi = Mat6::identity();
        for (std::size_t i = 0; i < 3; ++i) {
            for (std::size_t j = 0; j < 3; ++j) {
                phi.m[i][j] = a.m[i][j];
            }
            phi.m[i][i + 3] = -dt;
        }
        const double scale_sigma = cfg_.gyro_scale_error_fraction * norm(w) * dt;
        const double sg2 = cfg_.gyro_noise_std_rad_s * cfg_.gyro_noise_std_rad_s;
        const double sb2 = cfg_.gyro_bias_walk_rad_s_per_sqrt_s * cfg_.gyro_bias_walk_rad_s_per_sqrt_s;
        Mat6 q;
        for (std::size_t i = 0; i < 3; ++i) {
            q.m[i][i] = sg2 * dt * dt + sb2 * dt * dt * dt / 3.0 + scale_sigma * scale_sigma;
            q.m[i][i + 3] = -sb2 * dt * dt / 2.0;
            q.m[i + 3][i] = -sb2 * dt * dt / 2.0;
            q.m[i + 3][i + 3] = sb2 * dt;
        }
        p_ = phi * p_ * transpose(phi) + q;
        symmetrize(p_);
        ++diag_.propagations;
    }

    // First-order low-pass step; tau = 0 returns the input.
    [[nodiscard]] static Vector3 low_pass(const Vector3& y, const Vector3& x, double dt, double tau) noexcept {
        if (!(tau > 0.0)) {
            return x;
        }
        const double a = dt >= tau ? 1.0 : dt / tau;
        return add(y, scale(sub(x, y), a));
    }

    void accelerometer_update(const Vector3& f, double dt) noexcept {
        const double magnitude = norm(f);
        double sigma = cfg_.accel_direction_sigma_rad;
        if (cfg_.accel_scatter_time_constant_s > 0.0 && magnitude > 0.0) {
            // Scatter of the measured "up" direction (world axes) about its
            // running mean: vibration, not the slow estimator error.
            const Vector3 u = rotate(q_, scale(f, 1.0 / magnitude));
            if (!scatter_started_) {
                up_mean_ = u;
                scatter_var_ = 0.0;
                scatter_started_ = true;
            } else {
                const double a = dt >= cfg_.accel_scatter_time_constant_s ? 1.0 : dt / cfg_.accel_scatter_time_constant_s;
                const Vector3 d = sub(u, up_mean_);
                up_mean_ = add(up_mean_, scale(d, a));
                scatter_var_ += a * (dot(d, d) - scatter_var_);
            }
            // The deviation is two-dimensional: per-axis variance is half.
            sigma = std::sqrt(sigma * sigma + 0.5 * scatter_var_);
        }
        accel_sigma_used_ = sigma;
        if (std::fabs(magnitude - cfg_.gravity_m_s2) > cfg_.accel_magnitude_tolerance_m_s2) {
            ++diag_.accel_rejected_magnitude;
            return;
        }
        if (norm(rate_lp_) > cfg_.accel_max_rate_rad_s) {
            ++diag_.accel_rejected_rate;
            return;
        }
        if (!vector_update(scale(f, 1.0 / magnitude), estimator_detail::kWorldUp, sigma, cfg_.accel_gate_chi2)) {
            ++diag_.accel_rejected_gate;
            return;
        }
        ++diag_.accel_updates;
    }

    void magnetometer_update(const Vector3& m_body) noexcept {
        const double magnitude = norm(m_body);
        if (!(magnitude > 0.0) ||
            std::fabs(magnitude - mag_magnitude_) > cfg_.mag_magnitude_tolerance_fraction * mag_magnitude_) {
            ++diag_.mag_rejected_magnitude;
            return;
        }
        const Vector3 m_world = rotate(q_, m_body);
        if (std::fabs(estimator_detail::dip_of(m_world) - mag_dip_) > cfg_.mag_dip_tolerance_rad) {
            ++diag_.mag_rejected_dip;
            return;
        }
        if (estimator_detail::horizontal_norm(m_world) < cfg_.mag_min_horizontal_fraction * magnitude) {
            ++diag_.mag_rejected_horizontal;
            return;
        }
        const estimator_detail::HeadingLinearization lin =
            estimator_detail::heading_linearization(q_, m_body, mag_ref_world_);
        // Heading noise grows as the horizontal part shrinks.
        const double sigma = cfg_.mag_direction_sigma_rad * norm(mag_ref_world_) /
                             estimator_detail::horizontal_norm(mag_ref_world_);
        Vec<6> h{lin.h_theta.x, lin.h_theta.y, lin.h_theta.z, 0.0, 0.0, 0.0};
        if (!scalar_update(h, lin.innovation, sigma * sigma, cfg_.mag_gate_chi2)) {
            ++diag_.mag_rejected_gate;
            return;
        }
        ++diag_.mag_updates;
    }

    // Unit-vector update: y = R^T r, linearized y ~ y_hat + [y_hat x] dtheta.
    bool vector_update(const Vector3& y, const Vector3& r_world, double sigma, double gate_chi2) noexcept {
        const Vector3 y_hat = rotate_inverse(q_, r_world);
        const Vector3 z = sub(y, y_hat);
        const Matrix3 hs = skew(y_hat);
        Mat<3, 6> h;
        for (std::size_t i = 0; i < 3; ++i) {
            for (std::size_t j = 0; j < 3; ++j) {
                h.m[i][j] = hs.m[i][j];
            }
        }
        const Mat<6, 3> pht = p_ * transpose(h);
        Mat<3, 3> s = h * pht;
        for (std::size_t i = 0; i < 3; ++i) {
            s.m[i][i] += sigma * sigma;
        }
        symmetrize(s);
        Mat<3, 3> s_inv;
        if (!spd_inverse(s, s_inv)) {
            return false;
        }
        const Vec<3> zv{z.x, z.y, z.z};
        const Vec<3> sz = s_inv * zv;
        const double d2 = zv[0] * sz[0] + zv[1] * sz[1] + zv[2] * sz[2];
        if (gate_chi2 > 0.0 && d2 > gate_chi2) {
            return false;
        }
        const Mat<6, 3> k = pht * s_inv;
        const Vec<6> dx = k * zv;
        Mat<3, 3> rm;
        for (std::size_t i = 0; i < 3; ++i) {
            rm.m[i][i] = sigma * sigma;
        }
        p_ = estimator_detail::joseph_update<3>(p_, k, h, rm);
        apply_correction(dx);
        return true;
    }

    bool scalar_update(const Vec<6>& h, double innovation, double variance, double gate_chi2) noexcept {
        Vec<6> ph{};
        for (std::size_t i = 0; i < 6; ++i) {
            for (std::size_t j = 0; j < 6; ++j) {
                ph[i] += p_.m[i][j] * h[j];
            }
        }
        double s = variance;
        for (std::size_t i = 0; i < 6; ++i) {
            s += h[i] * ph[i];
        }
        if (!(s > 0.0) || !std::isfinite(s)) {
            return false;
        }
        if (gate_chi2 > 0.0 && innovation * innovation / s > gate_chi2) {
            return false;
        }
        Mat<6, 1> k;
        Mat<1, 6> hm;
        Vec<6> dx{};
        for (std::size_t i = 0; i < 6; ++i) {
            k.m[i][0] = ph[i] / s;
            hm.m[0][i] = h[i];
            dx[i] = k.m[i][0] * innovation;
        }
        Mat<1, 1> rm;
        rm.m[0][0] = variance;
        p_ = estimator_detail::joseph_update<1>(p_, k, hm, rm);
        apply_correction(dx);
        return true;
    }

    void apply_correction(const Vec<6>& dx) noexcept {
        Quaternion qn;
        if (try_normalize(multiply(q_, quaternion_from_rotation_vector({dx[0], dx[1], dx[2]})), qn)) {
            q_ = qn;
        }
        bias_ = add(bias_, {dx[3], dx[4], dx[5]});
    }

    // A non-finite state or covariance (numerical fault) restarts initialization.
    void check_health() noexcept {
        bool ok = is_unit_quaternion(q_) && is_finite(bias_) && is_finite(p_);
        for (std::size_t i = 0; ok && i < 6; ++i) {
            ok = p_.m[i][i] >= 0.0;
        }
        if (!ok) {
            ++diag_.reinitializations;
            restart_initialization();
            state_ = EstimatorState::Initializing;
        }
    }

    AttitudeEstimatorConfig cfg_;
    bool config_ok_ = false;
    EstimatorState state_ = EstimatorState::WaitingForData;
    EstimatorDiagnostics diag_{};

    bool has_source_ = false;
    DataSource source_ = DataSource::Fixture;

    // Running state.
    Quaternion q_ = Quaternion::identity();
    Vector3 bias_{};
    Mat<6, 6> p_{};
    std::uint64_t t_state_us_ = 0;
    Vector3 last_gyro_{};
    Vector3 mag_ref_world_{};
    double mag_magnitude_ = 0.0;
    double mag_dip_ = 0.0;
    // Vibration robustness (accelerometer scatter and low-passed rate).
    Vector3 rate_lp_{};
    Vector3 up_mean_{};
    double scatter_var_ = 0.0;
    bool scatter_started_ = false;
    double accel_sigma_used_ = 0.0;

    // Initialization window.
    VectorStatistics init_gyro_{};
    VectorStatistics init_accel_{};
    VectorStatistics init_mag_{};
    bool init_started_ = false;
    std::uint64_t init_start_us_ = 0;
    bool has_last_imu_ = false;
    std::uint64_t last_imu_us_ = 0;
};

}  // namespace adcs
