#pragma once

// Simulated IMU and magnetometer (S2, Sensing-owned). SIMULATION ONLY.
//
// The models turn independent simulation truth (attitude, body rate, angular
// acceleration) into RAW readings in the SENSOR axes, with declared errors:
//     y = clamp(quantize(M * x_sensor + b_constant + b_walk(t) + n))
// where M is the scale/misalignment (soft-iron for the magnetometer) matrix,
// b_walk is a bias random walk and n is white noise. The readings then go
// through the SAME acquisition stage as the physical drivers
// (sensor_acquisition.hpp). Truth is an input of the sensor MODEL only; it is
// never handed to an estimator (contract v0.2: plant truth is evaluation evidence).
//
// SampleSchedule produces the reproducible sampling instants: nominal period,
// bounded jitter, random drops, bus errors, duplicates and declared outages.
//
// Randomness comes from DeterministicRandom (fixed algorithms, explicit seeds).
// Pure C++17, no allocation, clocks or I/O.

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>

#include "adcs/data_types.hpp"
#include "adcs/deterministic_random.hpp"
#include "adcs/rotation_math.hpp"
#include "adcs/sample_validation.hpp"
#include "adcs/sensor_acquisition.hpp"

namespace adcs {

// Standard gravity (CGPM 1901), m/s^2. World +Z is up, so gravity is -Z.
inline constexpr double kStandardGravity = 9.80665;

// One instant of independent truth supplied by the simulation harness.
struct SensorTruth {
    std::uint64_t timestamp_us = 0;
    Quaternion body_to_world = Quaternion::identity();  // q_WB, unit
    Vector3 body_rate_rad_s;                             // omega, body axes
    Vector3 body_angular_accel_rad_s2;                   // d(omega)/dt, body axes (lever-arm terms)
    Vector3 pivot_accel_world_m_s2;  // linear acceleration of the rotation centre; zero for a fixed gimbal
};

// Error model of one triaxial sensor, in SENSOR axes and sensor SI units.
struct SimulatedVectorErrors {
    Vector3 constant_bias;                // turn-on bias
    Vector3 bias_random_walk_per_sqrt_s;  // bias random-walk intensity, units / sqrt(s)
    Vector3 white_noise_std;              // per-sample standard deviation, units
    Matrix3 scale_misalignment = Matrix3::identity();  // y = M x + ...
    Vector3 full_scale{kNoSaturation, kNoSaturation, kNoSaturation};  // output clamps to +-full_scale
    double resolution = 0.0;  // quantization step (LSB), 0 = none
};

struct SimulatedImuConfig {
    SimulatedVectorErrors gyro;   // rad/s
    SimulatedVectorErrors accel;  // m/s^2
    // TRUE mounting used to generate readings (q_BS). The acquisition stage has
    // its own, separately declared mounting, so a mounting error can be simulated.
    Quaternion sensor_to_body = Quaternion::identity();
    Vector3 lever_arm_body_m;  // IMU position relative to the rotation centre, body axes
    Vector3 gravity_world_m_s2{0.0, 0.0, -kStandardGravity};
};

struct SimulatedMagConfig {
    SimulatedVectorErrors field;  // tesla; constant_bias = hard iron, M = soft iron
    Quaternion sensor_to_body = Quaternion::identity();
    Vector3 field_world_T;  // reference field in world axes (scenario input)
};

// White-noise standard deviation for a sensor with noise density `density`
// (units/sqrt(Hz)) observed through an effective noise bandwidth `bandwidth_hz`:
// sigma = density * sqrt(bandwidth). This matches the MPU-6050 datasheet pair
// "0.005 deg/s/sqrt(Hz)" and "0.05 deg/s rms at 100 Hz".
[[nodiscard]] inline double noise_std_from_density(double density, double bandwidth_hz) noexcept {
    return density * std::sqrt(bandwidth_hz);
}

namespace simulation_detail {

[[nodiscard]] inline bool errors_ok(const SimulatedVectorErrors& e) noexcept {
    const bool positive_fs = e.full_scale.x > 0.0 && e.full_scale.y > 0.0 && e.full_scale.z > 0.0;
    const bool nonnegative = e.bias_random_walk_per_sqrt_s.x >= 0.0 && e.bias_random_walk_per_sqrt_s.y >= 0.0 &&
                             e.bias_random_walk_per_sqrt_s.z >= 0.0 && e.white_noise_std.x >= 0.0 &&
                             e.white_noise_std.y >= 0.0 && e.white_noise_std.z >= 0.0 && e.resolution >= 0.0;
    return is_finite(e.constant_bias) && is_finite(e.bias_random_walk_per_sqrt_s) && is_finite(e.white_noise_std) &&
           is_finite(e.scale_misalignment) && std::isfinite(e.resolution) && positive_fs && nonnegative;
}

[[nodiscard]] inline double finish_axis(double v, double full_scale, double resolution) noexcept {
    if (resolution > 0.0) {
        v = std::round(v / resolution) * resolution;
    }
    if (v > full_scale) {
        v = full_scale;
    } else if (v < -full_scale) {
        v = -full_scale;
    }
    return v;
}

// Stateful part of one triaxial sensor: the random-walk bias.
class VectorErrorState {
public:
    void reset() noexcept {
        walk_ = {};
        has_last_ = false;
        last_us_ = 0;
    }

    // Applies the error model to the true sensor-axes value x at time t_us.
    // Random draws happen in a fixed order: walk x,y,z then noise x,y,z.
    Vector3 apply(const SimulatedVectorErrors& e, const Vector3& x, std::uint64_t t_us,
                  DeterministicRandom& rng) noexcept {
        if (has_last_ && t_us > last_us_) {
            const double sqrt_dt = std::sqrt(static_cast<double>(t_us - last_us_) * 1e-6);
            walk_.x += e.bias_random_walk_per_sqrt_s.x * sqrt_dt * rng.standard_normal();
            walk_.y += e.bias_random_walk_per_sqrt_s.y * sqrt_dt * rng.standard_normal();
            walk_.z += e.bias_random_walk_per_sqrt_s.z * sqrt_dt * rng.standard_normal();
        }
        if (!has_last_ || t_us > last_us_) {
            has_last_ = true;
            last_us_ = t_us;
        }
        const Vector3 noise{e.white_noise_std.x * rng.standard_normal(), e.white_noise_std.y * rng.standard_normal(),
                            e.white_noise_std.z * rng.standard_normal()};
        const Vector3 y = add(add(mul(e.scale_misalignment, x), add(e.constant_bias, walk_)), noise);
        return {finish_axis(y.x, e.full_scale.x, e.resolution), finish_axis(y.y, e.full_scale.y, e.resolution),
                finish_axis(y.z, e.full_scale.z, e.resolution)};
    }

    // Total bias currently applied (constant + walk). Evaluation only.
    [[nodiscard]] Vector3 bias(const SimulatedVectorErrors& e) const noexcept { return add(e.constant_bias, walk_); }

private:
    Vector3 walk_{};
    bool has_last_ = false;
    std::uint64_t last_us_ = 0;
};

}  // namespace simulation_detail

// Ideal (error-free) quantities, useful for tests and for evaluation.
// Angular rate in sensor axes.
[[nodiscard]] inline Vector3 ideal_gyro_sensor(const SensorTruth& t, const Quaternion& sensor_to_body) noexcept {
    return rotate_inverse(sensor_to_body, t.body_rate_rad_s);
}

// Specific force f = a - g at the IMU location, in sensor axes:
//   f_B = R^T (a_pivot - g_W) + alpha x r + omega x (omega x r)
[[nodiscard]] inline Vector3 ideal_specific_force_sensor(const SensorTruth& t, const SimulatedImuConfig& c) noexcept {
    const Vector3 gravity_term = rotate_inverse(t.body_to_world, sub(t.pivot_accel_world_m_s2, c.gravity_world_m_s2));
    const Vector3 tangential = cross(t.body_angular_accel_rad_s2, c.lever_arm_body_m);
    const Vector3 centripetal = cross(t.body_rate_rad_s, cross(t.body_rate_rad_s, c.lever_arm_body_m));
    return rotate_inverse(c.sensor_to_body, add(gravity_term, add(tangential, centripetal)));
}

[[nodiscard]] inline Vector3 ideal_field_sensor(const SensorTruth& t, const SimulatedMagConfig& c) noexcept {
    return rotate_inverse(c.sensor_to_body, rotate_inverse(t.body_to_world, c.field_world_T));
}

[[nodiscard]] inline bool truth_ok(const SensorTruth& t) noexcept {
    return is_unit_quaternion(t.body_to_world) && is_finite(t.body_rate_rad_s) &&
           is_finite(t.body_angular_accel_rad_s2) && is_finite(t.pivot_accel_world_m_s2);
}

class SimulatedImu {
public:
    SimulatedImu(const SimulatedImuConfig& config, std::uint64_t seed) noexcept : cfg_(config), rng_(seed) {
        valid_ = simulation_detail::errors_ok(cfg_.gyro) && simulation_detail::errors_ok(cfg_.accel) &&
                 is_unit_quaternion(cfg_.sensor_to_body) && is_finite(cfg_.lever_arm_body_m) &&
                 is_finite(cfg_.gravity_world_m_s2);
    }

    // False when the configuration is unusable; every reading is then a BusError.
    [[nodiscard]] bool config_valid() const noexcept { return valid_; }

    void reset(std::uint64_t seed) noexcept {
        rng_.reseed(seed);
        gyro_state_.reset();
        accel_state_.reset();
    }

    // One reading at truth.timestamp_us. Invalid truth or configuration gives a
    // BusError reading (the model refuses rather than inventing values).
    RawImuReading measure(const SensorTruth& truth) noexcept {
        RawImuReading r;
        r.timestamp_us = truth.timestamp_us;
        if (!valid_ || !truth_ok(truth)) {
            r.status = RawReadStatus::BusError;
            return r;
        }
        r.gyro_rad_s = gyro_state_.apply(cfg_.gyro, ideal_gyro_sensor(truth, cfg_.sensor_to_body),
                                         truth.timestamp_us, rng_);
        r.specific_force_m_s2 =
            accel_state_.apply(cfg_.accel, ideal_specific_force_sensor(truth, cfg_), truth.timestamp_us, rng_);
        r.status = RawReadStatus::Ok;
        return r;
    }

    [[nodiscard]] const SimulatedImuConfig& config() const noexcept { return cfg_; }
    // Current total biases in sensor axes. EVALUATION ONLY, never an estimator input.
    [[nodiscard]] Vector3 true_gyro_bias() const noexcept { return gyro_state_.bias(cfg_.gyro); }
    [[nodiscard]] Vector3 true_accel_bias() const noexcept { return accel_state_.bias(cfg_.accel); }

private:
    SimulatedImuConfig cfg_;
    DeterministicRandom rng_;
    simulation_detail::VectorErrorState gyro_state_{};
    simulation_detail::VectorErrorState accel_state_{};
    bool valid_ = false;
};

class SimulatedMagnetometer {
public:
    SimulatedMagnetometer(const SimulatedMagConfig& config, std::uint64_t seed) noexcept : cfg_(config), rng_(seed) {
        valid_ = simulation_detail::errors_ok(cfg_.field) && is_unit_quaternion(cfg_.sensor_to_body) &&
                 is_finite(cfg_.field_world_T);
    }

    [[nodiscard]] bool config_valid() const noexcept { return valid_; }

    void reset(std::uint64_t seed) noexcept {
        rng_.reseed(seed);
        state_.reset();
    }

    // `disturbance_body_T` is an additional field at the sensor, body axes (for
    // example motor or wheel magnets); zero when not modelled.
    RawMagReading measure(const SensorTruth& truth, const Vector3& disturbance_body_T = {}) noexcept {
        RawMagReading r;
        r.timestamp_us = truth.timestamp_us;
        if (!valid_ || !truth_ok(truth) || !is_finite(disturbance_body_T)) {
            r.status = RawReadStatus::BusError;
            return r;
        }
        const Vector3 x = add(ideal_field_sensor(truth, cfg_), rotate_inverse(cfg_.sensor_to_body, disturbance_body_T));
        r.field_T = state_.apply(cfg_.field, x, truth.timestamp_us, rng_);
        r.status = RawReadStatus::Ok;
        return r;
    }

    [[nodiscard]] const SimulatedMagConfig& config() const noexcept { return cfg_; }
    [[nodiscard]] Vector3 true_hard_iron() const noexcept { return state_.bias(cfg_.field); }

private:
    SimulatedMagConfig cfg_;
    DeterministicRandom rng_;
    simulation_detail::VectorErrorState state_{};
    bool valid_ = false;
};

// ---------------------------------------------------------------------------
// Reproducible sampling instants
// ---------------------------------------------------------------------------

enum class ScheduledAction : std::uint8_t {
    Measure,    // take a reading at timestamp_us
    Drop,       // the sample is silently missing (nothing is delivered)
    BusError,   // deliver a BusError reading stamped timestamp_us
    Duplicate,  // deliver the previous reading again (same timestamp and values)
    End         // schedule exhausted
};

struct ScheduledEvent {
    std::uint64_t timestamp_us = 0;
    ScheduledAction action = ScheduledAction::End;
};

// Declared outage: no events with nominal time in [begin_us, end_us).
struct OutageWindow {
    std::uint64_t begin_us = 0;
    std::uint64_t end_us = 0;
};

inline constexpr std::size_t kMaxOutageWindows = 4;

struct SampleScheduleConfig {
    std::uint64_t start_us = 0;    // first nominal instant
    std::uint64_t period_us = 0;   // > 0
    std::uint64_t end_us = 0;      // exclusive; 0 = no end
    std::uint64_t jitter_us = 0;   // timestamp = nominal + uniform integer in [-j, +j]; 2j < period
    double drop_probability = 0.0;
    double bus_error_probability = 0.0;
    double duplicate_probability = 0.0;  // probability that a Measure is followed by a Duplicate
    std::array<OutageWindow, kMaxOutageWindows> outages{};  // unused windows have begin == end
};

[[nodiscard]] inline bool schedule_config_ok(const SampleScheduleConfig& c) noexcept {
    auto probability_ok = [](double p) { return p >= 0.0 && p <= 1.0; };
    if (c.period_us == 0 || 2 * c.jitter_us >= c.period_us || c.jitter_us > c.start_us ||
        !probability_ok(c.drop_probability) || !probability_ok(c.bus_error_probability) ||
        !probability_ok(c.duplicate_probability) || c.drop_probability + c.bus_error_probability > 1.0) {
        return false;
    }
    for (const OutageWindow& w : c.outages) {
        if (w.end_us < w.begin_us) {
            return false;
        }
    }
    return true;
}

class SampleSchedule {
public:
    SampleSchedule(const SampleScheduleConfig& config, std::uint64_t seed) noexcept
        : cfg_(config), rng_(seed), valid_(schedule_config_ok(config)), nominal_us_(config.start_us) {}

    [[nodiscard]] bool config_valid() const noexcept { return valid_; }

    // Next event. Draw order per nominal instant: jitter, drop/bus-error choice,
    // duplicate choice. Returns End once the schedule is exhausted or invalid.
    ScheduledEvent next() noexcept {
        if (!valid_) {
            return {};
        }
        if (pending_duplicate_) {
            pending_duplicate_ = false;
            return {last_timestamp_us_, ScheduledAction::Duplicate};
        }
        while (in_outage(nominal_us_)) {
            if (!advance()) {
                return {};
            }
        }
        if (exhausted_ || (cfg_.end_us != 0 && nominal_us_ >= cfg_.end_us)) {
            exhausted_ = true;
            return {};
        }
        std::uint64_t t = nominal_us_;
        if (cfg_.jitter_us != 0) {
            const std::uint64_t span = 2 * cfg_.jitter_us + 1;
            std::uint64_t k = static_cast<std::uint64_t>(rng_.uniform01() * static_cast<double>(span));
            if (k >= span) {
                k = span - 1;
            }
            t = nominal_us_ - cfg_.jitter_us + k;  // jitter <= start and 2*jitter < period: never wraps
        }
        const double u = rng_.uniform01();
        ScheduledAction action = ScheduledAction::Measure;
        if (u < cfg_.drop_probability) {
            action = ScheduledAction::Drop;
        } else if (u < cfg_.drop_probability + cfg_.bus_error_probability) {
            action = ScheduledAction::BusError;
        } else if (rng_.bernoulli(cfg_.duplicate_probability)) {
            pending_duplicate_ = true;
        }
        last_timestamp_us_ = t;
        (void)advance();
        return {t, action};
    }

private:
    [[nodiscard]] bool in_outage(std::uint64_t t) const noexcept {
        for (const OutageWindow& w : cfg_.outages) {
            if (w.begin_us < w.end_us && t >= w.begin_us && t < w.end_us) {
                return true;
            }
        }
        return false;
    }

    bool advance() noexcept {
        if (nominal_us_ > UINT64_MAX - cfg_.period_us) {
            exhausted_ = true;
            return false;
        }
        nominal_us_ += cfg_.period_us;
        return true;
    }

    SampleScheduleConfig cfg_;
    DeterministicRandom rng_;
    bool valid_ = false;
    bool exhausted_ = false;
    bool pending_duplicate_ = false;
    std::uint64_t nominal_us_ = 0;
    std::uint64_t last_timestamp_us_ = 0;
};

// ---------------------------------------------------------------------------
// Parameter profiles
// ---------------------------------------------------------------------------

inline constexpr double kDegToRad = kPi / 180.0;
inline constexpr double kGaussToTesla = 1e-4;

// Error-free IMU / magnetometer (unit tests, algorithm checks).
[[nodiscard]] inline SimulatedImuConfig ideal_imu_config() noexcept { return {}; }

[[nodiscard]] inline SimulatedMagConfig ideal_mag_config(const Vector3& field_world_T) noexcept {
    SimulatedMagConfig c;
    c.field_world_T = field_world_T;
    return c;
}

// MPU-6050 at FS_SEL=0 (+-250 deg/s) and AFS_SEL=0 (+-2 g). Values from the
// MPU-6000/MPU-6050 Product Specification Rev 3.4 (25 C):
//   gyro: 131 LSB/(deg/s); initial ZRO tolerance +-20 deg/s; rate noise density
//         0.005 deg/s/sqrt(Hz); cross-axis sensitivity +-2 %
//   accel: 16384 LSB/g; zero-g tolerance +-50 mg (X, Y), +-80 mg (Z); sensitivity
//         tolerance +-3 %; cross-axis +-2 %; noise density 400 ug/sqrt(Hz)
// Turn-on biases, scale and cross-axis errors are DRAWN uniformly inside those
// tolerances from `rng` (a tolerance is not a distribution; uniform is an
// explicit simulation assumption). The bias random-walk intensities are NOT in
// the datasheet: they are hypothetical placeholders until an Allan-variance
// recording of the real sensor exists. Saturation is modelled at the exact full
// scale; quantization at one LSB.
[[nodiscard]] inline SimulatedImuConfig mpu6050_datasheet_imu_config(DeterministicRandom& rng,
                                                                     double gyro_bandwidth_hz,
                                                                     double accel_bandwidth_hz) noexcept {
    SimulatedImuConfig c;
    const double gyro_fs = 250.0 * kDegToRad;
    const double gyro_lsb = kDegToRad / 131.0;
    const double gyro_zro = 20.0 * kDegToRad;
    const double gyro_sigma = noise_std_from_density(0.005 * kDegToRad, gyro_bandwidth_hz);
    c.gyro.constant_bias = {rng.uniform(-gyro_zro, gyro_zro), rng.uniform(-gyro_zro, gyro_zro),
                            rng.uniform(-gyro_zro, gyro_zro)};
    c.gyro.white_noise_std = {gyro_sigma, gyro_sigma, gyro_sigma};
    c.gyro.bias_random_walk_per_sqrt_s = {2e-5, 2e-5, 2e-5};  // HYPOTHETICAL
    c.gyro.scale_misalignment = Matrix3::identity();
    for (std::size_t i = 0; i < 3; ++i) {
        for (std::size_t j = 0; j < 3; ++j) {
            if (i != j) {
                c.gyro.scale_misalignment.m[i][j] = rng.uniform(-0.02, 0.02);
            }
        }
    }
    c.gyro.full_scale = {gyro_fs, gyro_fs, gyro_fs};
    c.gyro.resolution = gyro_lsb;

    const double g = kStandardGravity;
    const double accel_sigma = noise_std_from_density(400e-6 * g, accel_bandwidth_hz);
    c.accel.constant_bias = {rng.uniform(-0.050 * g, 0.050 * g), rng.uniform(-0.050 * g, 0.050 * g),
                             rng.uniform(-0.080 * g, 0.080 * g)};
    c.accel.white_noise_std = {accel_sigma, accel_sigma, accel_sigma};
    c.accel.bias_random_walk_per_sqrt_s = {1e-4, 1e-4, 1e-4};  // HYPOTHETICAL
    c.accel.scale_misalignment = Matrix3::identity();
    for (std::size_t i = 0; i < 3; ++i) {
        for (std::size_t j = 0; j < 3; ++j) {
            c.accel.scale_misalignment.m[i][j] = (i == j) ? 1.0 + rng.uniform(-0.03, 0.03) : rng.uniform(-0.02, 0.02);
        }
    }
    c.accel.full_scale = {2.0 * g, 2.0 * g, 2.0 * g};
    c.accel.resolution = g / 16384.0;
    return c;
}

// LIS3MDL at FS = +-4 gauss in ultra-high-performance mode. Datasheet values
// (ST LIS3MDL, DocID024204): sensitivity 6842 LSB/gauss; RMS noise 3.2 mgauss
// (X, Y) and 4.1 mgauss (Z), as listed for ultra-high-performance mode;
// zero-gauss level +-1 gauss TYPICAL. The hard iron is DRAWN uniformly inside
// +-1 gauss (typical, not a guaranteed bound); the soft-iron matrix (+-5 %
// scale, +-3 % cross-coupling) is HYPOTHETICAL: it depends on the assembled cube,
// not on the chip, and must be calibrated (S3).
[[nodiscard]] inline SimulatedMagConfig lis3mdl_datasheet_mag_config(DeterministicRandom& rng,
                                                                     const Vector3& field_world_T) noexcept {
    SimulatedMagConfig c;
    c.field_world_T = field_world_T;
    const double offset = 1.0 * kGaussToTesla;
    c.field.constant_bias = {rng.uniform(-offset, offset), rng.uniform(-offset, offset),
                             rng.uniform(-offset, offset)};
    c.field.white_noise_std = {3.2e-3 * kGaussToTesla, 3.2e-3 * kGaussToTesla, 4.1e-3 * kGaussToTesla};
    c.field.bias_random_walk_per_sqrt_s = {};
    c.field.scale_misalignment = Matrix3::identity();
    for (std::size_t i = 0; i < 3; ++i) {
        for (std::size_t j = 0; j < 3; ++j) {
            c.field.scale_misalignment.m[i][j] = (i == j) ? 1.0 + rng.uniform(-0.05, 0.05) : rng.uniform(-0.03, 0.03);
        }
    }
    // Symmetrize the cross terms: a physical soft-iron matrix is symmetric up to
    // a rotation, and the S3 ellipsoid fit recovers the symmetric part.
    for (std::size_t i = 0; i < 3; ++i) {
        for (std::size_t j = i + 1; j < 3; ++j) {
            c.field.scale_misalignment.m[j][i] = c.field.scale_misalignment.m[i][j];
        }
    }
    const double fs = 4.0 * kGaussToTesla;
    c.field.full_scale = {fs, fs, fs};
    c.field.resolution = kGaussToTesla / 6842.0;
    return c;
}

// Example reference field for SIMULATION scenarios: magnitude 45 uT, inclination
// 55 degrees below the horizontal, horizontal part along world +X. A plausible
// mid-latitude magnitude, NOT a measured value for the laboratory (motors, steel
// and the gimbal change the local field; measure it).
[[nodiscard]] inline Vector3 example_field_world_T() noexcept {
    const double magnitude = 45e-6;
    const double inclination = 55.0 * kDegToRad;
    return {magnitude * std::cos(inclination), 0.0, -magnitude * std::sin(inclination)};
}

}  // namespace adcs
