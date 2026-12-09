#pragma once

// Static sensor calibration (S3, Sensing-owned).
//
// Where calibration sits (applied exactly ONCE):
//   acquisition (S2, body axes) -> apply_*_calibration (this file) -> estimator
// The estimator additionally tracks a small RESIDUAL gyro bias online; it never
// re-applies these static corrections.
//
// All parameters are expressed in BODY axes, i.e. for the mounting declared in
// the acquisition stage. If the mounting changes, calibrate again.
//
// Correction model for every triaxial sensor:   x = C (y - b)
//   gyro:          b = bias (rad/s),   C = scale correction (identity unless measured)
//   accelerometer: b = bias (m/s^2),   C = scale/cross-axis correction
//   magnetometer:  b = hard iron (T),  C = soft-iron correction (symmetric)
//
// Estimation helpers (pure, no allocation; the caller owns sample arrays):
//   VectorStatistics           streaming mean / variance (Welford)
//   estimate_gyro_bias         stationary-window gyro bias with stationarity checks
//   calibrate_accel_six_position  six static faces -> bias + full 3x3 correction
//   fit_ellipsoid              hard/soft iron (or accelerometer) from many vectors
//
// A default-constructed calibration is NOT valid: unfilled storage cannot
// masquerade as "no correction needed". Use the explicit identity() values.

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>

#include "adcs/data_types.hpp"
#include "adcs/rotation_math.hpp"
#include "adcs/sample_validation.hpp"
#include "adcs/small_linear_algebra.hpp"

namespace adcs {

// ---------------------------------------------------------------------------
// Calibration parameters and their application
// ---------------------------------------------------------------------------

struct ImuCalibration {
    bool valid = false;
    Vector3 gyro_bias_rad_s;
    Matrix3 gyro_correction;  // zero by default (invalid); identity() sets I
    Vector3 accel_bias_m_s2;
    Matrix3 accel_correction;

    [[nodiscard]] static constexpr ImuCalibration identity() noexcept {
        ImuCalibration c;
        c.valid = true;
        c.gyro_correction = Matrix3::identity();
        c.accel_correction = Matrix3::identity();
        return c;
    }
};

struct MagCalibration {
    bool valid = false;
    Vector3 hard_iron_T;
    Matrix3 soft_iron_correction;

    [[nodiscard]] static constexpr MagCalibration identity() noexcept {
        MagCalibration c;
        c.valid = true;
        c.soft_iron_correction = Matrix3::identity();
        return c;
    }
};

[[nodiscard]] inline bool is_usable(const ImuCalibration& c) noexcept {
    return c.valid && is_finite(c.gyro_bias_rad_s) && is_finite(c.gyro_correction) && is_finite(c.accel_bias_m_s2) &&
           is_finite(c.accel_correction);
}

[[nodiscard]] inline bool is_usable(const MagCalibration& c) noexcept {
    return c.valid && is_finite(c.hard_iron_T) && is_finite(c.soft_iron_correction);
}

// Returns the corrected sample with the SAME metadata. A non-Valid input is
// returned unchanged; an unusable calibration turns a Valid input into Invalid
// (the values are then zero storage, never a measurement).
[[nodiscard]] inline ImuSample apply_imu_calibration(const ImuCalibration& c, const ImuSample& in) noexcept {
    ImuSample out = in;
    if (in.meta.validity != SampleValidity::Valid) {
        return out;
    }
    if (!is_usable(c)) {
        out.meta.validity = SampleValidity::Invalid;
        out.gyro_rad_s = {};
        out.specific_force_m_s2 = {};
        return out;
    }
    out.gyro_rad_s = mul(c.gyro_correction, sub(in.gyro_rad_s, c.gyro_bias_rad_s));
    out.specific_force_m_s2 = mul(c.accel_correction, sub(in.specific_force_m_s2, c.accel_bias_m_s2));
    return out;
}

[[nodiscard]] inline MagnetometerSample apply_mag_calibration(const MagCalibration& c,
                                                            const MagnetometerSample& in) noexcept {
    MagnetometerSample out = in;
    if (in.meta.validity != SampleValidity::Valid) {
        return out;
    }
    if (!is_usable(c)) {
        out.meta.validity = SampleValidity::Invalid;
        out.field_T = {};
        return out;
    }
    out.field_T = mul(c.soft_iron_correction, sub(in.field_T, c.hard_iron_T));
    return out;
}

// ---------------------------------------------------------------------------
// Streaming statistics
// ---------------------------------------------------------------------------

// Welford's numerically stable running mean and (sample) variance per axis.
// Non-finite inputs are refused and counted, never folded into the mean.
class VectorStatistics {
public:
    void reset() noexcept { *this = VectorStatistics{}; }

    bool add(const Vector3& v) noexcept {
        if (!is_finite(v)) {
            ++rejected_;
            return false;
        }
        ++count_;
        const double n = static_cast<double>(count_);
        const Vector3 delta = sub(v, mean_);
        mean_ = add_v(mean_, scale(delta, 1.0 / n));
        const Vector3 delta2 = sub(v, mean_);
        m2_ = {m2_.x + delta.x * delta2.x, m2_.y + delta.y * delta2.y, m2_.z + delta.z * delta2.z};
        return true;
    }

    [[nodiscard]] std::uint32_t count() const noexcept { return count_; }
    [[nodiscard]] std::uint32_t rejected() const noexcept { return rejected_; }
    [[nodiscard]] Vector3 mean() const noexcept { return mean_; }
    // Sample variance (n - 1); zero for fewer than two samples.
    [[nodiscard]] Vector3 variance() const noexcept {
        if (count_ < 2) {
            return {};
        }
        return scale(m2_, 1.0 / static_cast<double>(count_ - 1));
    }
    [[nodiscard]] Vector3 standard_deviation() const noexcept {
        const Vector3 v = variance();
        return {std::sqrt(v.x), std::sqrt(v.y), std::sqrt(v.z)};
    }

private:
    static constexpr Vector3 add_v(const Vector3& a, const Vector3& b) noexcept { return adcs::add(a, b); }

    std::uint32_t count_ = 0;
    std::uint32_t rejected_ = 0;
    Vector3 mean_{};
    Vector3 m2_{};
};

[[nodiscard]] inline double max_component(const Vector3& v) noexcept { return std::fmax(v.x, std::fmax(v.y, v.z)); }

// ---------------------------------------------------------------------------
// Gyro bias from a stationary window
// ---------------------------------------------------------------------------

struct StationarityLimits {
    std::uint32_t min_samples = 0;          // > 0
    double max_gyro_std_rad_s = 0.0;        // per axis, > 0
    double max_accel_std_m_s2 = 0.0;        // per axis, > 0
    double gravity_m_s2 = 9.80665;          // > 0
    double max_gravity_error_m_s2 = 0.0;    // | |mean f| - g | limit, > 0
};

enum class StationarityResult : std::uint8_t {
    Stationary,
    InvalidLimits,
    TooFewSamples,
    GyroNotSteady,
    AccelNotSteady,
    GravityMismatch
};

[[nodiscard]] inline bool limits_ok(const StationarityLimits& l) noexcept {
    return l.min_samples > 1 && l.max_gyro_std_rad_s > 0.0 && l.max_accel_std_m_s2 > 0.0 && l.gravity_m_s2 > 0.0 &&
           l.max_gravity_error_m_s2 > 0.0 && std::isfinite(l.max_gyro_std_rad_s) &&
           std::isfinite(l.max_accel_std_m_s2) && std::isfinite(l.gravity_m_s2) && std::isfinite(l.max_gravity_error_m_s2);
}

// Decides whether a window of gyro/accel statistics was taken at rest.
// The accelerometer is judged on its spread and on |mean| ~ g; a large gyro
// BIAS is allowed (only the spread matters), because removing it is the point.
[[nodiscard]] inline StationarityResult check_stationary(const VectorStatistics& gyro, const VectorStatistics& accel,
                                                       const StationarityLimits& l) noexcept {
    if (!limits_ok(l)) {
        return StationarityResult::InvalidLimits;
    }
    if (gyro.count() < l.min_samples || accel.count() < l.min_samples) {
        return StationarityResult::TooFewSamples;
    }
    if (max_component(gyro.standard_deviation()) > l.max_gyro_std_rad_s) {
        return StationarityResult::GyroNotSteady;
    }
    if (max_component(accel.standard_deviation()) > l.max_accel_std_m_s2) {
        return StationarityResult::AccelNotSteady;
    }
    if (std::fabs(norm(accel.mean()) - l.gravity_m_s2) > l.max_gravity_error_m_s2) {
        return StationarityResult::GravityMismatch;
    }
    return StationarityResult::Stationary;
}

struct GyroBiasResult {
    StationarityResult status = StationarityResult::TooFewSamples;
    Vector3 bias_rad_s;             // mean gyro over the window (valid only when Stationary)
    Vector3 standard_deviation_rad_s;
    Vector3 bias_standard_error_rad_s;  // std / sqrt(n): statistical accuracy of the mean
    std::uint32_t samples = 0;
};

[[nodiscard]] inline GyroBiasResult estimate_gyro_bias(const VectorStatistics& gyro, const VectorStatistics& accel,
                                                      const StationarityLimits& l) noexcept {
    GyroBiasResult r;
    r.status = check_stationary(gyro, accel, l);
    r.samples = gyro.count();
    r.standard_deviation_rad_s = gyro.standard_deviation();
    if (r.status == StationarityResult::Stationary) {
        r.bias_rad_s = gyro.mean();
        r.bias_standard_error_rad_s = scale(r.standard_deviation_rad_s, 1.0 / std::sqrt(static_cast<double>(r.samples)));
    }
    return r;
}

// ---------------------------------------------------------------------------
// Accelerometer six-position calibration
// ---------------------------------------------------------------------------

// The cube rests on each face in turn; "XUp" means body +X points up (against
// gravity), so the true specific force is (+g, 0, 0).
enum class AccelFace : std::uint8_t { XUp, XDown, YUp, YDown, ZUp, ZDown };

struct SixPositionInput {
    // Mean measured specific force (body axes, after acquisition) per face,
    // indexed by AccelFace. Average many stationary samples per face.
    std::array<Vector3, 6> mean_m_s2{};
    std::array<bool, 6> present{};
};

struct SixPositionReport {
    bool valid = false;
    // Largest disagreement between the three bias estimates (one per axis pair),
    // m/s^2. A large value means faces were not level or the model is wrong.
    double bias_consistency_m_s2 = 0.0;
    // Largest | |C (y - b)| - g | over the six faces after correction, m/s^2.
    double max_gravity_error_m_s2 = 0.0;
};

// Model y = M f + b with a full 3x3 M (scale and cross-axis). With f = +-g e_j:
//   column j of M = (y(j up) - y(j down)) / (2 g),   b = mean of the six faces.
// The correction is C = M^-1. Refuses incomplete input, non-finite values, a
// singular M or a scale outside [0.5, 2] (wrong face labels).
[[nodiscard]] inline bool calibrate_accel_six_position(const SixPositionInput& in, double gravity_m_s2,
                                                       ImuCalibration& calibration, SixPositionReport& report) noexcept {
    report = SixPositionReport{};
    if (!(gravity_m_s2 > 0.0) || !std::isfinite(gravity_m_s2)) {
        return false;
    }
    for (std::size_t i = 0; i < 6; ++i) {
        if (!in.present[i] || !is_finite(in.mean_m_s2[i])) {
            return false;
        }
    }
    Matrix3 m;
    Vector3 pair_bias[3];
    for (std::size_t j = 0; j < 3; ++j) {
        const Vector3& up = in.mean_m_s2[2 * j];
        const Vector3& down = in.mean_m_s2[2 * j + 1];
        const Vector3 column = scale(sub(up, down), 1.0 / (2.0 * gravity_m_s2));
        m.m[0][j] = column.x;
        m.m[1][j] = column.y;
        m.m[2][j] = column.z;
        pair_bias[j] = scale(add(up, down), 0.5);
        const double diagonal = component(column, static_cast<int>(j));
        if (!(diagonal > 0.5 && diagonal < 2.0)) {
            return false;
        }
    }
    Matrix3 correction;
    if (!inverse3(m, correction)) {
        return false;
    }
    const Vector3 bias = scale(add(add(pair_bias[0], pair_bias[1]), pair_bias[2]), 1.0 / 3.0);
    double consistency = 0.0;
    for (std::size_t a = 0; a < 3; ++a) {
        for (std::size_t b = a + 1; b < 3; ++b) {
            consistency = std::fmax(consistency, norm(sub(pair_bias[a], pair_bias[b])));
        }
    }
    double max_error = 0.0;
    for (const Vector3& y : in.mean_m_s2) {
        max_error = std::fmax(max_error, std::fabs(norm(mul(correction, sub(y, bias))) - gravity_m_s2));
    }
    calibration.accel_bias_m_s2 = bias;
    calibration.accel_correction = correction;
    report.valid = true;
    report.bias_consistency_m_s2 = consistency;
    report.max_gravity_error_m_s2 = max_error;
    return true;
}

// ---------------------------------------------------------------------------
// Ellipsoid fit (magnetometer hard/soft iron, or accelerometer)
// ---------------------------------------------------------------------------

struct EllipsoidFitConfig {
    // Radius of the corrected sphere. <= 0 keeps the volume-equivalent radius of
    // the fitted ellipsoid (units are preserved approximately).
    double target_radius = 0.0;
    std::uint32_t min_samples = 30;
    // Minimum of the smallest eigenvalue of mean(u u^T), u = unit direction of
    // each corrected sample. A uniform sphere gives 1/3; a single plane gives 0.
    double min_coverage = 0.05;
    // Outlier passes: samples whose relative radius error exceeds
    // max(outlier_sigma * rms, outlier_floor) are excluded and the fit repeated.
    std::uint32_t outlier_passes = 1;
    double outlier_sigma = 3.0;
    double outlier_floor = 0.01;
};

enum class EllipsoidFitStatus : std::uint8_t {
    Ok,
    InvalidConfig,
    TooFewSamples,
    NonFiniteSample,
    Degenerate,       // normal equations not solvable (e.g. coplanar data)
    NotAnEllipsoid,   // fitted quadric is not a closed ellipsoid
    PoorCoverage      // directions do not span the sphere well enough
};

struct EllipsoidFitResult {
    EllipsoidFitStatus status = EllipsoidFitStatus::TooFewSamples;
    Vector3 center;     // hard iron / bias, input units
    Matrix3 correction; // symmetric: corrected = correction * (y - center)
    double radius = 0.0;
    double residual_rms_relative = 0.0;  // rms of (|corrected| / radius - 1)
    double coverage = 0.0;               // smallest eigenvalue of mean(u u^T)
    std::uint32_t samples_used = 0;
    std::uint32_t outliers_excluded = 0;
};

namespace calibration_detail {

struct FitCore {
    bool ok = false;
    EllipsoidFitStatus status = EllipsoidFitStatus::Degenerate;
    Vector3 center;
    Matrix3 shape;  // Q_y: (y - c)^T Q_y (y - c) = 1
    std::uint32_t used = 0;
};

// One least-squares fit over the samples accepted by `keep(i)`.
template <typename Keep>
[[nodiscard]] FitCore fit_once(const Vector3* samples, std::size_t count, Keep keep, std::uint32_t min_samples) noexcept {
    FitCore out;
    // Pass 1: mean and RMS radius for normalization (conditioning).
    Vector3 mean{};
    std::uint32_t n = 0;
    for (std::size_t i = 0; i < count; ++i) {
        if (keep(i)) {
            ++n;
            mean = add(mean, scale(sub(samples[i], mean), 1.0 / static_cast<double>(n)));
        }
    }
    out.used = n;
    if (n < min_samples || n < 9) {
        out.status = EllipsoidFitStatus::TooFewSamples;
        return out;
    }
    double ms = 0.0;
    for (std::size_t i = 0; i < count; ++i) {
        if (keep(i)) {
            const Vector3 d = sub(samples[i], mean);
            ms += dot(d, d);
        }
    }
    const double s = std::sqrt(ms / static_cast<double>(n));
    if (!(s > 0.0) || !std::isfinite(s)) {
        out.status = EllipsoidFitStatus::Degenerate;
        return out;
    }
    // Pass 2: normal equations for p in  phi(v) . p = 1,
    //   phi = [x^2, y^2, z^2, 2xy, 2xz, 2yz, 2x, 2y, 2z],  v = (y - mean) / s.
    Mat<9, 9> ata;
    Vec<9> atb{};
    for (std::size_t i = 0; i < count; ++i) {
        if (!keep(i)) {
            continue;
        }
        const Vector3 v = scale(sub(samples[i], mean), 1.0 / s);
        const Vec<9> phi = {v.x * v.x, v.y * v.y, v.z * v.z, 2.0 * v.x * v.y, 2.0 * v.x * v.z,
                            2.0 * v.y * v.z, 2.0 * v.x, 2.0 * v.y, 2.0 * v.z};
        for (std::size_t r = 0; r < 9; ++r) {
            atb[r] += phi[r];
            for (std::size_t c = 0; c < 9; ++c) {
                ata.m[r][c] += phi[r] * phi[c];
            }
        }
    }
    Vec<9> p{};
    if (!cholesky_solve(ata, atb, p, 1e-12)) {
        out.status = EllipsoidFitStatus::Degenerate;
        return out;
    }
    Matrix3 a;
    a.m[0][0] = p[0];
    a.m[1][1] = p[1];
    a.m[2][2] = p[2];
    a.m[0][1] = a.m[1][0] = p[3];
    a.m[0][2] = a.m[2][0] = p[4];
    a.m[1][2] = a.m[2][1] = p[5];
    const Vector3 b{p[6], p[7], p[8]};
    SymmetricEigen3 eig;
    if (!symmetric_eigen3(a, eig) || !(eig.values.x > 0.0)) {
        out.status = EllipsoidFitStatus::NotAnEllipsoid;
        return out;
    }
    Matrix3 a_inv;
    if (!inverse3(a, a_inv)) {
        out.status = EllipsoidFitStatus::NotAnEllipsoid;
        return out;
    }
    const Vector3 c = scale(mul(a_inv, b), -1.0);
    const double k = 1.0 + dot(c, mul(a, c));
    if (!(k > 0.0) || !std::isfinite(k)) {
        out.status = EllipsoidFitStatus::NotAnEllipsoid;
        return out;
    }
    // Back to input units: center = mean + s c, Q_y = A / (k s^2).
    Matrix3 q;
    for (std::size_t r = 0; r < 3; ++r) {
        for (std::size_t col = 0; col < 3; ++col) {
            q.m[r][col] = a.m[r][col] / (k * s * s);
        }
    }
    out.center = add(mean, scale(c, s));
    out.shape = q;
    out.ok = is_finite(out.center) && is_finite(q);
    out.status = out.ok ? EllipsoidFitStatus::Ok : EllipsoidFitStatus::NotAnEllipsoid;
    return out;
}

}  // namespace calibration_detail

// Fits y = M x + center with |x| constant; returns the symmetric correction
// W = radius * sqrt(Q) so that |W (y - center)| = radius. For a symmetric soft
// iron M this recovers W = M^-1 (scaled) exactly; a rotational part of M is not
// observable from magnitudes and stays as a small mounting rotation.
[[nodiscard]] inline bool fit_ellipsoid(const Vector3* samples, std::size_t count, const EllipsoidFitConfig& cfg,
                                        EllipsoidFitResult& result) noexcept {
    result = EllipsoidFitResult{};
    if (samples == nullptr || !(cfg.min_coverage >= 0.0) || !(cfg.outlier_sigma > 0.0) ||
        !(cfg.outlier_floor >= 0.0) || !std::isfinite(cfg.target_radius)) {
        result.status = EllipsoidFitStatus::InvalidConfig;
        return false;
    }
    for (std::size_t i = 0; i < count; ++i) {
        if (!is_finite(samples[i])) {
            result.status = EllipsoidFitStatus::NonFiniteSample;
            return false;
        }
    }
    calibration_detail::FitCore core =
        calibration_detail::fit_once(samples, count, [](std::size_t) { return true; }, cfg.min_samples);
    if (!core.ok) {
        result.status = core.status;
        result.samples_used = core.used;
        return false;
    }

    auto make_correction = [&](const calibration_detail::FitCore& f, Matrix3& w, double& radius) {
        Matrix3 root;
        if (!symmetric_sqrt3(f.shape, root)) {
            return false;
        }
        const double det_q = determinant(f.shape);
        if (!(det_q > 0.0)) {
            return false;
        }
        radius = cfg.target_radius > 0.0 ? cfg.target_radius : std::pow(det_q, -1.0 / 6.0);
        for (std::size_t r = 0; r < 3; ++r) {
            for (std::size_t c = 0; c < 3; ++c) {
                w.m[r][c] = radius * root.m[r][c];
            }
        }
        return is_finite(w) && std::isfinite(radius);
    };

    Matrix3 w;
    double radius = 0.0;
    if (!make_correction(core, w, radius)) {
        result.status = EllipsoidFitStatus::NotAnEllipsoid;
        return false;
    }
    auto relative_error = [&](const Matrix3& wm, const Vector3& center, double rad, const Vector3& y) {
        return norm(mul(wm, sub(y, center))) / rad - 1.0;
    };
    auto rms_of = [&](const Matrix3& wm, const Vector3& center, double rad, auto keep) {
        double sum = 0.0;
        std::uint32_t n = 0;
        for (std::size_t i = 0; i < count; ++i) {
            if (keep(i)) {
                const double e = relative_error(wm, center, rad, samples[i]);
                sum += e * e;
                ++n;
            }
        }
        return n > 0 ? std::sqrt(sum / static_cast<double>(n)) : 0.0;
    };

    double rms = rms_of(w, core.center, radius, [](std::size_t) { return true; });
    std::uint32_t excluded = 0;
    for (std::uint32_t pass = 0; pass < cfg.outlier_passes; ++pass) {
        const double limit = std::fmax(cfg.outlier_sigma * rms, cfg.outlier_floor);
        const Matrix3 w_prev = w;
        const Vector3 c_prev = core.center;
        const double r_prev = radius;
        auto keep = [&](std::size_t i) {
            return std::fabs(relative_error(w_prev, c_prev, r_prev, samples[i])) <= limit;
        };
        std::uint32_t kept = 0;
        for (std::size_t i = 0; i < count; ++i) {
            kept += keep(i) ? 1u : 0u;
        }
        if (kept == count) {
            break;  // nothing to exclude
        }
        const calibration_detail::FitCore refit = calibration_detail::fit_once(samples, count, keep, cfg.min_samples);
        Matrix3 w_new;
        double r_new = 0.0;
        if (!refit.ok || !make_correction(refit, w_new, r_new)) {
            break;  // keep the previous (all-sample) solution
        }
        core = refit;
        w = w_new;
        radius = r_new;
        excluded = static_cast<std::uint32_t>(count) - kept;
        rms = rms_of(w, core.center, radius, keep);
    }

    // Coverage of the directions actually used.
    Matrix3 scatter;
    std::uint32_t n_dir = 0;
    const double final_limit = std::fmax(cfg.outlier_sigma * rms, cfg.outlier_floor);
    for (std::size_t i = 0; i < count; ++i) {
        if (excluded > 0 && std::fabs(relative_error(w, core.center, radius, samples[i])) > final_limit) {
            continue;
        }
        Vector3 u;
        if (!try_normalize(mul(w, sub(samples[i], core.center)), u)) {
            continue;
        }
        ++n_dir;
        const double uv[3] = {u.x, u.y, u.z};
        for (std::size_t r = 0; r < 3; ++r) {
            for (std::size_t c = 0; c < 3; ++c) {
                scatter.m[r][c] += uv[r] * uv[c];
            }
        }
    }
    SymmetricEigen3 se;
    double coverage = 0.0;
    if (n_dir > 0) {
        for (auto& row : scatter.m) {
            for (double& v : row) {
                v /= static_cast<double>(n_dir);
            }
        }
        if (symmetric_eigen3(scatter, se)) {
            coverage = se.values.x;
        }
    }
    result.center = core.center;
    result.correction = w;
    result.radius = radius;
    result.residual_rms_relative = rms;
    result.coverage = coverage;
    result.samples_used = core.used;
    result.outliers_excluded = excluded;
    if (coverage < cfg.min_coverage) {
        result.status = EllipsoidFitStatus::PoorCoverage;
        return false;
    }
    result.status = EllipsoidFitStatus::Ok;
    return true;
}

// Convenience: an ellipsoid fit as a magnetometer calibration.
[[nodiscard]] inline MagCalibration mag_calibration_from_fit(const EllipsoidFitResult& fit) noexcept {
    MagCalibration c;
    if (fit.status != EllipsoidFitStatus::Ok) {
        return c;  // invalid
    }
    c.valid = true;
    c.hard_iron_T = fit.center;
    c.soft_iron_correction = fit.correction;
    return c;
}

}  // namespace adcs
