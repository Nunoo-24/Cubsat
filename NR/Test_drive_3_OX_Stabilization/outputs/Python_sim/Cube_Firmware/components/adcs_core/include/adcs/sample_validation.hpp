#pragma once

// Pure boundary checks for the shared data types (S1, Sensing-owned).
//
// No clocks, allocation, device access or mutation. Time, clock domain, epoch
// and the age limit are supplied by the caller. The helpers CLASSIFY a sample;
// they never normalize, correct, filter or choose a timeout.
//
// Deterministic check order (v0.1 section 5, extended by v0.2 with the epoch):
//   1. validity Unavailable                               -> Unavailable
//      (wins even when every other field is invalid)
//   2. validity Invalid or not a declared SampleValidity,
//      bad representation,
//      DataSource not a declared value,
//      sample or context ClockDomain not a declared value -> InvalidData
//   3. valid clock domains that differ, or epochs differ  -> ClockMismatch
//   4. timestamp_us > now_us (checked BEFORE subtracting) -> FutureTimestamp
//   5. now_us - timestamp_us > max_age_us                 -> Stale
//   6. otherwise                                          -> Usable
// An age exactly equal to max_age_us is Usable. Undeclared enumerator values can
// only come from corrupted storage or a bad cast; two equal undeclared values
// never count as a match, and nothing is normalized or repaired.
//
// Fixture and Simulated sources can be Usable in their identified context.
// Authorizing Hardware use is an application decision, not made by these
// numerical checks.

#include <cmath>
#include <cstdint>

#include "adcs/data_types.hpp"

namespace adcs {

inline constexpr double kPi = 3.14159265358979323846;

// Unit-quaternion tolerance, from TMTC ICD 0.3: | norm - 1 | <= 1e-6.
// Declared once here so producers, estimator and consumers do not each pick a
// tolerance. A quaternion that fails the check is reported, never re-normalized.
inline constexpr double kQuaternionNormTolerance = 1e-6;

enum class DataCheck : std::uint8_t {
    Unavailable,
    InvalidData,
    ClockMismatch,
    FutureTimestamp,
    Stale,
    Usable
};

// The consumer's notion of "now". Supplied per call, never read from a clock.
struct TimeContext {
    std::uint64_t now_us = 0;
    ClockDomain clock_domain = ClockDomain::Monotonic;
    std::uint32_t epoch = 0;
    std::uint64_t max_age_us = 0;
};

// --- representation predicates ---------------------------------------------

[[nodiscard]] inline bool is_finite(const Vector3& v) noexcept {
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

[[nodiscard]] inline bool is_finite(const Quaternion& q) noexcept {
    return std::isfinite(q.w) && std::isfinite(q.x) && std::isfinite(q.y) && std::isfinite(q.z);
}

// Finite and | norm - 1 | <= kQuaternionNormTolerance. The zero quaternion fails.
[[nodiscard]] inline bool is_unit_quaternion(const Quaternion& q) noexcept {
    if (!is_finite(q)) {
        return false;
    }
    const double norm = std::sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
    return std::isfinite(norm) && std::fabs(norm - 1.0) <= kQuaternionNormTolerance;
}

// --- metadata predicates ------------------------------------------------------

// True only for the declared enumerators. The switches deliberately have no
// `default:` so that adding an enumerator to data_types.hpp triggers -Wswitch
// (an error under the project's -Werror policy) until it is handled here; the
// final `return false` covers values outside the declared set.
[[nodiscard]] inline bool is_declared(DataSource source) noexcept {
    switch (source) {
        case DataSource::Fixture:
        case DataSource::Simulated:
        case DataSource::Hardware:
            return true;
    }
    return false;
}

[[nodiscard]] inline bool is_declared(ClockDomain domain) noexcept {
    switch (domain) {
        case ClockDomain::Simulation:
        case ClockDomain::Monotonic:
            return true;
    }
    return false;
}

// --- shared classification --------------------------------------------------

// Applies the ordered checks given an already evaluated representation result.
// Step 1 wins, so evaluating the representation before it is harmless. The
// source, sample domain and context domain are validated here, once, for every
// sample type.
[[nodiscard]] inline DataCheck classify_sample(const SampleMeta& meta, bool representation_ok,
                                               const TimeContext& ctx) noexcept {
    switch (meta.validity) {
        case SampleValidity::Unavailable:
            return DataCheck::Unavailable;
        case SampleValidity::Valid:
            break;
        case SampleValidity::Invalid:
        default:  // a corrupted enumerator is never usable
            return DataCheck::InvalidData;
    }
    if (!representation_ok || !is_declared(meta.source) || !is_declared(meta.clock_domain) ||
        !is_declared(ctx.clock_domain)) {
        return DataCheck::InvalidData;  // before any domain/epoch or timestamp comparison
    }
    if (meta.clock_domain != ctx.clock_domain || meta.epoch != ctx.epoch) {
        return DataCheck::ClockMismatch;
    }
    if (meta.timestamp_us > ctx.now_us) {  // before the unsigned subtraction
        return DataCheck::FutureTimestamp;
    }
    if (ctx.now_us - meta.timestamp_us > ctx.max_age_us) {
        return DataCheck::Stale;
    }
    return DataCheck::Usable;
}

// --- per-type checks ---------------------------------------------------------

// Legacy scalar Yaw projection: finite yaw/rate and yaw in [-pi, pi).
[[nodiscard]] inline DataCheck check_attitude(const AttitudeEstimate& a, const TimeContext& ctx) noexcept {
    const bool ok = std::isfinite(a.yaw_rad) && std::isfinite(a.body_yaw_rate_rad_s) && a.yaw_rad >= -kPi &&
                    a.yaw_rad < kPi;
    return classify_sample(a.meta, ok, ctx);
}

// Full attitude: unit quaternion and finite body rate.
[[nodiscard]] inline DataCheck check_attitude_3d(const Attitude3DEstimate& a, const TimeContext& ctx) noexcept {
    const bool ok = is_unit_quaternion(a.body_to_world) && is_finite(a.body_rate_rad_s);
    return classify_sample(a.meta, ok, ctx);
}

// Wheel speeds: three finite values.
[[nodiscard]] inline DataCheck check_wheel_speeds(const WheelSpeedSample& w, const TimeContext& ctx) noexcept {
    bool ok = true;
    for (const double rate : w.relative_rad_s) {
        ok = ok && std::isfinite(rate);
    }
    return classify_sample(w.meta, ok, ctx);
}

// Motor diagnostic values carry per-wheel validity bits. Missing optional
// fields are allowed, but any value marked valid must be finite and masks may
// not contain unknown bits. Mode/fault are bounded protocol values.
[[nodiscard]] inline DataCheck check_motor_diagnostics(const MotorDiagnosticSample& sample,
                                                       const TimeContext& ctx) noexcept {
    bool ok = true;
    for (std::size_t i = 0; i < kWheelCount; ++i) {
        const auto mask = sample.valid_fields[i];
        ok = ok && (mask & static_cast<std::uint8_t>(~kMotorDiagKnownMask)) == 0 &&
             sample.mode[i] <= 127 && sample.fault[i] <= 127;
        if (mask & kMotorDiagTorqueValid) ok = ok && std::isfinite(sample.output_torque_nm[i]);
        if (mask & kMotorDiagQCurrentValid) ok = ok && std::isfinite(sample.measured_q_current_a[i]);
        if (mask & kMotorDiagVoltageValid) ok = ok && std::isfinite(sample.input_voltage_v[i]);
        if (mask & kMotorDiagBoardTemperatureValid) ok = ok && std::isfinite(sample.board_temperature_c[i]);
        if (mask & kMotorDiagMotorTemperatureValid) ok = ok && std::isfinite(sample.motor_temperature_c[i]);
    }
    return classify_sample(sample.meta, ok, ctx);
}

// IMU / magnetometer: finite vectors only (no range or calibration judgement).
[[nodiscard]] inline DataCheck check_imu(const ImuSample& s, const TimeContext& ctx) noexcept {
    return classify_sample(s.meta, is_finite(s.gyro_rad_s) && is_finite(s.specific_force_m_s2), ctx);
}

[[nodiscard]] inline DataCheck check_magnetometer(const MagnetometerSample& s, const TimeContext& ctx) noexcept {
    return classify_sample(s.meta, is_finite(s.field_T), ctx);
}

}  // namespace adcs
