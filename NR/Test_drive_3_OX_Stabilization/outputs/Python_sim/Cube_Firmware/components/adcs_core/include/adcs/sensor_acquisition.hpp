#pragma once

// Sensor acquisition stage (S2, Sensing-owned).
//
// One acquisition path for every producer: the simulated sensors (S2) and the
// physical MPU-6050 / LIS3MDL adapters (S4) both hand over RAW readings in SI
// units and in the SENSOR's own axes. This stage
//   1. rejects readings that are not measurements (not ready, bus error,
//      non-finite, saturated, duplicate or out-of-order timestamps),
//   2. detects gaps against the nominal sample period and counts them,
//   3. maps the sensor axes into the body frame with the declared mounting
//      rotation q_BS (the ONLY place where mounting is applied), and
//   4. stamps the S1 metadata (clock domain, epoch, source, validity).
// It does NOT calibrate (bias/scale/soft-iron removal is the S3 calibration
// stage), filter, resample or estimate. A rejected reading is never turned into
// a valid-looking zero: its sample keeps validity Unavailable or Invalid.
//
// Pure, deterministic, no allocation, no clocks, no device access.

#include <cmath>
#include <cstdint>
#include <limits>

#include "adcs/data_types.hpp"
#include "adcs/rotation_math.hpp"
#include "adcs/sample_validation.hpp"

namespace adcs {

// What the producer (driver or simulated sensor) reports for one read attempt.
enum class RawReadStatus : std::uint8_t {
    Ok,        // values hold a new measurement
    NotReady,  // no new data was available (not an error)
    BusError   // the read failed; values are meaningless
};

// Raw IMU reading: SENSOR axes, SI units, timestamp in the configured clock.
struct RawImuReading {
    std::uint64_t timestamp_us = 0;
    RawReadStatus status = RawReadStatus::NotReady;
    Vector3 gyro_rad_s;           // angular rate, sensor axes
    Vector3 specific_force_m_s2;  // accelerometer specific force, sensor axes
};

// Raw magnetometer reading: SENSOR axes, tesla.
struct RawMagReading {
    std::uint64_t timestamp_us = 0;
    RawReadStatus status = RawReadStatus::NotReady;
    Vector3 field_T;
};

// Outcome of one processed reading, in evaluation order.
enum class AcquisitionEvent : std::uint8_t {
    Accepted,        // valid sample produced
    NotConfigured,   // configuration rejected or missing -> Invalid sample
    NotReady,        // no new data -> Unavailable sample (not an error)
    BusError,        // -> Invalid
    NonFinite,       // NaN/inf in the reading -> Invalid
    Saturated,       // |component| >= declared saturation level -> Invalid
    Duplicate,       // same timestamp as the last accepted sample -> Invalid
    OutOfOrder       // older than the last accepted sample -> Invalid
};

struct AcquisitionCounters {
    std::uint32_t accepted = 0;
    std::uint32_t not_configured = 0;
    std::uint32_t not_ready = 0;
    std::uint32_t bus_errors = 0;
    std::uint32_t non_finite = 0;
    std::uint32_t saturated = 0;
    std::uint32_t duplicates = 0;
    std::uint32_t out_of_order = 0;
    std::uint32_t gaps = 0;              // accepted samples that followed a gap
    std::uint32_t missing_estimate = 0;  // sum of estimated missing samples in gaps
};

// Timing and identity shared by every channel.
struct ChannelTimingConfig {
    DataSource source = DataSource::Fixture;  // must be set to Simulated or Hardware
    ClockDomain clock_domain = ClockDomain::Monotonic;
    std::uint32_t epoch = 0;
    // Nominal sample period. 0 disables gap detection.
    std::uint64_t nominal_period_us = 0;
    // An interval strictly greater than this is a gap. 0 selects 1.5 periods.
    std::uint64_t gap_threshold_us = 0;
};

inline constexpr double kNoSaturation = std::numeric_limits<double>::infinity();

struct ImuAcquisitionConfig {
    ChannelTimingConfig timing;
    Quaternion sensor_to_body = Quaternion::identity();  // q_BS: v_B = q_BS (0,v_S) q_BS*
    // Positive per-axis levels in SENSOR axes; a reading with |value| >= level is
    // saturated. kNoSaturation disables the check for that axis.
    Vector3 gyro_saturation_rad_s{kNoSaturation, kNoSaturation, kNoSaturation};
    Vector3 accel_saturation_m_s2{kNoSaturation, kNoSaturation, kNoSaturation};
};

struct MagAcquisitionConfig {
    ChannelTimingConfig timing;
    Quaternion sensor_to_body = Quaternion::identity();
    Vector3 field_saturation_T{kNoSaturation, kNoSaturation, kNoSaturation};
};

struct ImuAcquisitionResult {
    ImuSample sample;  // body frame; validity Valid only when event == Accepted
    AcquisitionEvent event = AcquisitionEvent::NotConfigured;
    std::uint32_t missing_before = 0;  // estimated missing samples before this one
};

struct MagAcquisitionResult {
    MagnetometerSample sample;
    AcquisitionEvent event = AcquisitionEvent::NotConfigured;
    std::uint32_t missing_before = 0;
};

namespace acquisition_detail {

[[nodiscard]] inline bool saturation_levels_ok(const Vector3& levels) noexcept {
    // Each level is positive (infinity allowed); NaN or <= 0 is a configuration error.
    return levels.x > 0.0 && levels.y > 0.0 && levels.z > 0.0;
}

[[nodiscard]] inline bool is_saturated(const Vector3& v, const Vector3& levels) noexcept {
    return std::fabs(v.x) >= levels.x || std::fabs(v.y) >= levels.y || std::fabs(v.z) >= levels.z;
}

[[nodiscard]] inline bool timing_ok(const ChannelTimingConfig& t) noexcept {
    // Simulated and Hardware are the only producers this stage serves. Fixture
    // data does not need an acquisition stage.
    const bool source_ok = t.source == DataSource::Simulated || t.source == DataSource::Hardware;
    const bool gap_ok = t.nominal_period_us == 0 || t.gap_threshold_us == 0 || t.gap_threshold_us >= t.nominal_period_us;
    return source_ok && is_declared(t.clock_domain) && gap_ok;
}

[[nodiscard]] inline std::uint64_t effective_gap_threshold(const ChannelTimingConfig& t) noexcept {
    if (t.nominal_period_us == 0) {
        return 0;
    }
    if (t.gap_threshold_us != 0) {
        return t.gap_threshold_us;
    }
    return t.nominal_period_us + t.nominal_period_us / 2;
}

// Duplicate / ordering / gap bookkeeping for one channel.
class TimingTracker {
public:
    void reset() noexcept {
        has_last_ = false;
        last_us_ = 0;
    }

    // Classifies a candidate timestamp without accepting it.
    [[nodiscard]] AcquisitionEvent classify(std::uint64_t t_us) const noexcept {
        if (!has_last_) {
            return AcquisitionEvent::Accepted;
        }
        if (t_us == last_us_) {
            return AcquisitionEvent::Duplicate;
        }
        if (t_us < last_us_) {
            return AcquisitionEvent::OutOfOrder;
        }
        return AcquisitionEvent::Accepted;
    }

    // Accepts the timestamp and returns the estimated number of missing samples
    // before it (0 when no gap or no period configured).
    std::uint32_t accept(std::uint64_t t_us, const ChannelTimingConfig& cfg, AcquisitionCounters& counters) noexcept {
        std::uint32_t missing = 0;
        const std::uint64_t threshold = effective_gap_threshold(cfg);
        if (has_last_ && threshold != 0) {
            const std::uint64_t dt = t_us - last_us_;  // t_us > last_us_ here
            if (dt > threshold) {
                // Round dt / period to the nearest integer number of periods
                // (half up) without the overflow of (dt + period / 2).
                const std::uint64_t p = cfg.nominal_period_us;
                const std::uint64_t rem = dt % p;
                const std::uint64_t periods = dt / p + (rem >= p - rem ? 1u : 0u);
                const std::uint64_t m = periods > 1 ? periods - 1 : 1;
                missing = m > 0xFFFFFFFFull ? 0xFFFFFFFFu : static_cast<std::uint32_t>(m);
                ++counters.gaps;
                const std::uint64_t total = static_cast<std::uint64_t>(counters.missing_estimate) + missing;
                counters.missing_estimate = total > 0xFFFFFFFFull ? 0xFFFFFFFFu : static_cast<std::uint32_t>(total);
            }
        }
        has_last_ = true;
        last_us_ = t_us;
        return missing;
    }

private:
    bool has_last_ = false;
    std::uint64_t last_us_ = 0;
};

[[nodiscard]] inline SampleMeta make_meta(const ChannelTimingConfig& cfg, std::uint64_t t_us,
                                          SampleValidity validity) noexcept {
    SampleMeta m;
    m.timestamp_us = t_us;
    m.clock_domain = cfg.clock_domain;
    m.source = cfg.source;
    m.validity = validity;
    m.epoch = cfg.epoch;
    return m;
}

inline void count(AcquisitionEvent e, AcquisitionCounters& c) noexcept {
    switch (e) {
        case AcquisitionEvent::Accepted:
            ++c.accepted;
            break;
        case AcquisitionEvent::NotConfigured:
            ++c.not_configured;
            break;
        case AcquisitionEvent::NotReady:
            ++c.not_ready;
            break;
        case AcquisitionEvent::BusError:
            ++c.bus_errors;
            break;
        case AcquisitionEvent::NonFinite:
            ++c.non_finite;
            break;
        case AcquisitionEvent::Saturated:
            ++c.saturated;
            break;
        case AcquisitionEvent::Duplicate:
            ++c.duplicates;
            break;
        case AcquisitionEvent::OutOfOrder:
            ++c.out_of_order;
            break;
    }
}

[[nodiscard]] constexpr SampleValidity validity_for(AcquisitionEvent e) noexcept {
    return e == AcquisitionEvent::Accepted ? SampleValidity::Valid
                                           : (e == AcquisitionEvent::NotReady ? SampleValidity::Unavailable
                                                                               : SampleValidity::Invalid);
}

}  // namespace acquisition_detail

// IMU channel: gyro + accelerometer read together (one timestamp).
class ImuAcquisition {
public:
    ImuAcquisition() = default;
    explicit ImuAcquisition(const ImuAcquisitionConfig& cfg) noexcept { (void)configure(cfg); }

    // Returns false (and refuses every reading as NotConfigured) for an invalid
    // configuration: undeclared clock domain, Fixture source, non-unit mounting
    // quaternion, gap threshold below the period or non-positive saturation level.
    bool configure(const ImuAcquisitionConfig& cfg) noexcept {
        cfg_ = cfg;
        configured_ = acquisition_detail::timing_ok(cfg.timing) && is_unit_quaternion(cfg.sensor_to_body) &&
                      acquisition_detail::saturation_levels_ok(cfg.gyro_saturation_rad_s) &&
                      acquisition_detail::saturation_levels_ok(cfg.accel_saturation_m_s2);
        reset(cfg.timing.epoch);
        return configured_;
    }

    // Starts a new run/epoch: clears timing history and counters.
    void reset(std::uint32_t epoch) noexcept {
        cfg_.timing.epoch = epoch;
        tracker_.reset();
        counters_ = {};
    }

    [[nodiscard]] bool configured() const noexcept { return configured_; }
    [[nodiscard]] const ImuAcquisitionConfig& config() const noexcept { return cfg_; }
    [[nodiscard]] const AcquisitionCounters& counters() const noexcept { return counters_; }

    ImuAcquisitionResult process(const RawImuReading& raw) noexcept {
        ImuAcquisitionResult r;
        r.event = classify(raw);
        if (r.event == AcquisitionEvent::Accepted) {
            r.missing_before = tracker_.accept(raw.timestamp_us, cfg_.timing, counters_);
            r.sample.gyro_rad_s = rotate(cfg_.sensor_to_body, raw.gyro_rad_s);
            r.sample.specific_force_m_s2 = rotate(cfg_.sensor_to_body, raw.specific_force_m_s2);
        }
        r.sample.meta = acquisition_detail::make_meta(cfg_.timing, raw.timestamp_us,
                                                      acquisition_detail::validity_for(r.event));
        acquisition_detail::count(r.event, counters_);
        return r;
    }

private:
    [[nodiscard]] AcquisitionEvent classify(const RawImuReading& raw) const noexcept {
        if (!configured_) {
            return AcquisitionEvent::NotConfigured;
        }
        switch (raw.status) {
            case RawReadStatus::Ok:
                break;
            case RawReadStatus::NotReady:
                return AcquisitionEvent::NotReady;
            case RawReadStatus::BusError:
            default:  // a corrupted status is never a measurement
                return AcquisitionEvent::BusError;
        }
        if (!is_finite(raw.gyro_rad_s) || !is_finite(raw.specific_force_m_s2)) {
            return AcquisitionEvent::NonFinite;
        }
        if (acquisition_detail::is_saturated(raw.gyro_rad_s, cfg_.gyro_saturation_rad_s) ||
            acquisition_detail::is_saturated(raw.specific_force_m_s2, cfg_.accel_saturation_m_s2)) {
            return AcquisitionEvent::Saturated;
        }
        return tracker_.classify(raw.timestamp_us);
    }

    ImuAcquisitionConfig cfg_{};
    bool configured_ = false;
    acquisition_detail::TimingTracker tracker_{};
    AcquisitionCounters counters_{};
};

// Magnetometer channel.
class MagAcquisition {
public:
    MagAcquisition() = default;
    explicit MagAcquisition(const MagAcquisitionConfig& cfg) noexcept { (void)configure(cfg); }

    bool configure(const MagAcquisitionConfig& cfg) noexcept {
        cfg_ = cfg;
        configured_ = acquisition_detail::timing_ok(cfg.timing) && is_unit_quaternion(cfg.sensor_to_body) &&
                      acquisition_detail::saturation_levels_ok(cfg.field_saturation_T);
        reset(cfg.timing.epoch);
        return configured_;
    }

    void reset(std::uint32_t epoch) noexcept {
        cfg_.timing.epoch = epoch;
        tracker_.reset();
        counters_ = {};
    }

    [[nodiscard]] bool configured() const noexcept { return configured_; }
    [[nodiscard]] const MagAcquisitionConfig& config() const noexcept { return cfg_; }
    [[nodiscard]] const AcquisitionCounters& counters() const noexcept { return counters_; }

    MagAcquisitionResult process(const RawMagReading& raw) noexcept {
        MagAcquisitionResult r;
        r.event = classify(raw);
        if (r.event == AcquisitionEvent::Accepted) {
            r.missing_before = tracker_.accept(raw.timestamp_us, cfg_.timing, counters_);
            r.sample.field_T = rotate(cfg_.sensor_to_body, raw.field_T);
        }
        r.sample.meta = acquisition_detail::make_meta(cfg_.timing, raw.timestamp_us,
                                                      acquisition_detail::validity_for(r.event));
        acquisition_detail::count(r.event, counters_);
        return r;
    }

private:
    [[nodiscard]] AcquisitionEvent classify(const RawMagReading& raw) const noexcept {
        if (!configured_) {
            return AcquisitionEvent::NotConfigured;
        }
        switch (raw.status) {
            case RawReadStatus::Ok:
                break;
            case RawReadStatus::NotReady:
                return AcquisitionEvent::NotReady;
            case RawReadStatus::BusError:
            default:
                return AcquisitionEvent::BusError;
        }
        if (!is_finite(raw.field_T)) {
            return AcquisitionEvent::NonFinite;
        }
        if (acquisition_detail::is_saturated(raw.field_T, cfg_.field_saturation_T)) {
            return AcquisitionEvent::Saturated;
        }
        return tracker_.classify(raw.timestamp_us);
    }

    MagAcquisitionConfig cfg_{};
    bool configured_ = false;
    acquisition_detail::TimingTracker tracker_{};
    AcquisitionCounters counters_{};
};

}  // namespace adcs
