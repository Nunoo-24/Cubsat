#pragma once

// Battery voltage acquisition (S5, Sensing-owned). Portable part only.
//
// Hardware (lecturer pinout): pack -> 100 kOhm -> D0 (GPIO1, ADC1_CH0) -> 13 kOhm
// -> GND, so V_pin = V_pack * 13 / 113. The ESP-IDF adapter (S5 hardware step)
// reads the pin with adc_oneshot + curve-fitting calibration and hands over the
// calibrated PIN voltage in millivolts; everything else happens here:
//   1. reading status and pin range (the top of the ADC range is not linear)
//   2. divider ratio and an optional two-point calibration against a meter
//   3. plausibility (sanity bounds, not operating thresholds)
//   4. median-of-3 + first-order low-pass filtering, reset after a gap
//
// Output BatteryStatus contains measured voltage, timestamp and validity. The
// battery warning and critical thresholds below are pack-average operational
// policy; this portable monitor does not implement a hardware power cut.
//
// RANGE WARNING (to be confirmed on the delivered board): Espressif gives an
// ESP32-S3 SAR ADC effective range of 0-2900 mV, with non-linearity from about
// 2750 mV. With 100k/13k a full 6S pack (25.2 V) gives 2.90 V at the pin, and
// 2750 mV corresponds to 23.9 V. Readings above `pin_max_reliable_mV` are
// therefore reported Invalid (AboveRange) instead of a wrong number.

#include <cmath>
#include <cstdint>

#include "adcs/data_types.hpp"
#include "adcs/sample_validation.hpp"

namespace adcs {

struct BatteryReading {
    std::uint64_t timestamp_us = 0;
    bool ok = false;      // false: the driver could not read (bus/driver error)
    double pin_mV = 0.0;  // calibrated voltage at the ADC pin, millivolts
};

struct BatteryConfig {
    ClockDomain clock_domain = ClockDomain::Monotonic;
    DataSource source = DataSource::Fixture;  // set Hardware (or Simulated)
    std::uint32_t epoch = 0;
    double r_top_ohm = 100e3;     // pack side
    double r_bottom_ohm = 13e3;   // ground side
    double gain = 1.0;            // two-point calibration: V = gain * V_divider + offset
    double offset_V = 0.0;
    double pin_min_mV = 0.0;            // at/below: invalid (disconnected/zero ADC input)
    double pin_max_reliable_mV = 2750;  // above: invalid (non-linear top of the ADC range)
    double plausible_max_V = 30.0;      // sanity bound above any 6S voltage (not a threshold)
    double filter_time_constant_s = 1.0;  // first-order low-pass on the median-of-3
    std::uint64_t max_gap_us = 2000000;   // longer gaps restart the filter
};

enum class BatteryEvent : std::uint8_t {
    Accepted,
    NotConfigured,
    ReadError,
    BelowRange,
    AboveRange,
    Implausible,
    OutOfOrder
};

struct BatteryStatus {
    SampleMeta meta;              // time of the last accepted reading; validity
    double voltage_V = 0.0;       // filtered pack voltage (Valid only)
    double raw_voltage_V = 0.0;   // pack voltage of this reading, unfiltered (Valid only)
    BatteryEvent event = BatteryEvent::NotConfigured;
};

// Pack-only measurement means both per-cell thresholds are average estimates.
inline constexpr std::uint8_t kBatteryCellCount = 6;
inline constexpr double kLowBatteryWarningPerCell_V = 3.80;
inline constexpr double kLowBatteryWarningPack_V = 22.8;
inline constexpr double kLowBatteryWarningClearPack_V = 23.40;
inline constexpr double kLowBatteryCriticalPerCell_V = 3.50;
inline constexpr double kLowBatteryCriticalPack_V = 21.0;
inline constexpr std::uint64_t kLowBatteryWarningAssertUs = 1'000'000;
inline constexpr std::uint64_t kLowBatteryWarningClearUs = 3'000'000;
// After a critical STOP, require a full second of fresh readings above 21 V
// before clearing the battery inhibit. The battery task samples at 10 Hz.
inline constexpr std::uint64_t kLowBatteryCriticalRecoveryUs = 1'000'000;
// Battery acquisition runs at 10 Hz. A gap longer than 2.5 periods breaks
// continuous qualification instead of letting missing samples count as time.
inline constexpr std::uint64_t kBatteryWarningMaxSampleGapUs = 250'000;

// Local, transport-independent low-voltage state machine. 3.8 V/cell-equivalent
// and below is a recoverable warning; 3.5 V/cell-equivalent requests a critical
// stop. Critical inhibit clears after one continuous second above 21 V.
// Invalid samples cannot assert or clear a warning. They also break a pending
// assert/recovery dwell because continuous voltage state was not observed.
class LowBatteryWarning {
public:
    bool update(const BatteryStatus& status) noexcept {
        if (status.event != BatteryEvent::Accepted ||
            status.meta.validity != SampleValidity::Valid ||
            !std::isfinite(status.voltage_V) || status.meta.timestamp_us == 0) {
            low_since_us_ = clear_since_us_ = last_sample_us_ = 0;
            return false;
        }
        const auto now = status.meta.timestamp_us;
        if (last_sample_us_ && now <= last_sample_us_) {
            low_since_us_ = clear_since_us_ = 0;
            return false;
        }
        if (last_sample_us_ && now - last_sample_us_ > kBatteryWarningMaxSampleGapUs)
            low_since_us_ = clear_since_us_ = 0;
        last_sample_us_ = now;
        if (!warning_) {
            clear_since_us_ = 0;
            // The threshold itself is in warning: the user requirement is
            // "at 3.8 V/cell", not only after crossing below it.
            if (status.voltage_V > kLowBatteryWarningPack_V) {
                low_since_us_ = 0;
                return false;
            }
            if (!low_since_us_ || now < low_since_us_) low_since_us_ = now;
            if (now - low_since_us_ < kLowBatteryWarningAssertUs) return false;
            warning_ = true;
            low_since_us_ = 0;
            return true;
        }
        low_since_us_ = 0;
        if (status.voltage_V < kLowBatteryWarningClearPack_V) {
            clear_since_us_ = 0;
            return false;
        }
        if (!clear_since_us_ || now < clear_since_us_) clear_since_us_ = now;
        if (now - clear_since_us_ >= kLowBatteryWarningClearUs) {
            warning_ = false;
            clear_since_us_ = 0;
        }
        return false;
    }

    [[nodiscard]] bool warning() const noexcept { return warning_; }
    [[nodiscard]] bool assert_pending() const noexcept { return !warning_ && low_since_us_ != 0; }
    [[nodiscard]] std::uint32_t assert_elapsed_ms(std::uint64_t now_us) const noexcept {
        if (!assert_pending() || now_us < low_since_us_) return 0;
        const auto elapsed = (now_us - low_since_us_) / 1000;
        return elapsed > UINT32_MAX ? UINT32_MAX : static_cast<std::uint32_t>(elapsed);
    }
    void reset() noexcept {
        warning_ = false;
        low_since_us_ = clear_since_us_ = last_sample_us_ = 0;
    }

private:
    bool warning_ = false;
    std::uint64_t low_since_us_ = 0, last_sample_us_ = 0;
    std::uint64_t clear_since_us_ = 0;
};

// Critical undervoltage is independent from the recoverable warning. A single
// valid accepted sample at or below 21.0 V requests an output stop. It remains
// active until fresh, continuous samples stay above 21.0 V for one second.
// Invalid, out-of-order, or widely spaced samples reset the recovery dwell.
class LowBatteryCritical {
public:
    bool update(const BatteryStatus& status) noexcept {
        const bool valid = status.event == BatteryEvent::Accepted &&
            status.meta.validity == SampleValidity::Valid &&
            std::isfinite(status.voltage_V) && status.meta.timestamp_us != 0;
        if (!valid) {
            recovery_since_us_ = last_sample_us_ = 0;
            return false;
        }

        const auto now = status.meta.timestamp_us;
        if (last_sample_us_ && (now <= last_sample_us_ ||
            now - last_sample_us_ > kBatteryWarningMaxSampleGapUs)) {
            recovery_since_us_ = 0;
        }
        last_sample_us_ = now;

        if (!critical_) {
            if (status.voltage_V > kLowBatteryCriticalPack_V) return false;
            critical_ = true;
            recovery_since_us_ = 0;
            return true;
        }

        if (status.voltage_V <= kLowBatteryCriticalPack_V) {
            recovery_since_us_ = 0;
            return false;
        }
        if (!recovery_since_us_) recovery_since_us_ = now;
        if (now >= recovery_since_us_ &&
            now - recovery_since_us_ >= kLowBatteryCriticalRecoveryUs) {
            critical_ = false;
            recovery_since_us_ = 0;
        }
        return false;
    }
    [[nodiscard]] bool critical() const noexcept { return critical_; }
private:
    bool critical_ = false;
    std::uint64_t recovery_since_us_ = 0;
    std::uint64_t last_sample_us_ = 0;
};

[[nodiscard]] inline bool battery_config_ok(const BatteryConfig& c) noexcept {
    return is_declared(c.clock_domain) && (c.source == DataSource::Hardware || c.source == DataSource::Simulated) &&
           c.r_top_ohm > 0.0 && c.r_bottom_ohm > 0.0 && std::isfinite(c.r_top_ohm) && std::isfinite(c.r_bottom_ohm) &&
           c.gain > 0.5 && c.gain < 2.0 && std::isfinite(c.offset_V) && std::fabs(c.offset_V) < 5.0 &&
           c.pin_min_mV >= 0.0 && c.pin_max_reliable_mV > c.pin_min_mV && std::isfinite(c.pin_max_reliable_mV) &&
           c.plausible_max_V > 0.0 && std::isfinite(c.plausible_max_V) && c.filter_time_constant_s >= 0.0 &&
           std::isfinite(c.filter_time_constant_s) && c.max_gap_us > 0;
}

// Pack voltage for a pin voltage, before calibration (V).
[[nodiscard]] inline double divider_pack_voltage(const BatteryConfig& c, double pin_mV) noexcept {
    return pin_mV * 1e-3 * (c.r_top_ohm + c.r_bottom_ohm) / c.r_bottom_ohm;
}

// Two-point calibration against a reference meter: given the uncalibrated
// divider voltages a1, a2 and the meter readings m1, m2 at two pack voltages,
// returns gain/offset with m = gain * a + offset. False when the points are too
// close (< 1 V apart) or not finite.
[[nodiscard]] inline bool battery_two_point_calibration(double a1, double m1, double a2, double m2, double& gain,
                                                        double& offset) noexcept {
    if (!std::isfinite(a1) || !std::isfinite(a2) || !std::isfinite(m1) || !std::isfinite(m2) ||
        std::fabs(a2 - a1) < 1.0) {
        return false;
    }
    gain = (m2 - m1) / (a2 - a1);
    offset = m1 - gain * a1;
    return std::isfinite(gain) && std::isfinite(offset);
}

class BatteryMonitor {
public:
    explicit BatteryMonitor(const BatteryConfig& config) noexcept : cfg_(config), ok_(battery_config_ok(config)) {}

    [[nodiscard]] bool config_valid() const noexcept { return ok_; }

    void reset(std::uint32_t epoch) noexcept {
        cfg_.epoch = epoch;
        count_ = 0;
        has_filter_ = false;
        has_last_ = false;
        status_ = BatteryStatus{};
    }

    // Processes one reading and returns the current status. A rejected reading
    // does not change the filter; the returned status then carries the event and
    // validity of THIS reading (Invalid) with no voltage.
    BatteryStatus process(const BatteryReading& r) noexcept {
        BatteryStatus out;
        out.meta.timestamp_us = r.timestamp_us;
        out.meta.clock_domain = cfg_.clock_domain;
        out.meta.source = cfg_.source;
        out.meta.epoch = cfg_.epoch;
        out.meta.validity = SampleValidity::Invalid;
        if (!ok_) {
            out.event = BatteryEvent::NotConfigured;
            return out;
        }
        if (!r.ok || !std::isfinite(r.pin_mV)) {
            out.event = BatteryEvent::ReadError;
            return out;
        }
        if (has_last_ && r.timestamp_us <= last_us_) {
            out.event = BatteryEvent::OutOfOrder;
            return out;
        }
        if (r.pin_mV <= cfg_.pin_min_mV) {
            out.event = BatteryEvent::BelowRange;
            return out;
        }
        if (r.pin_mV > cfg_.pin_max_reliable_mV) {
            out.event = BatteryEvent::AboveRange;
            return out;
        }
        const double v = cfg_.gain * divider_pack_voltage(cfg_, r.pin_mV) + cfg_.offset_V;
        if (!(v >= 0.0) || v > cfg_.plausible_max_V) {
            out.event = BatteryEvent::Implausible;
            return out;
        }
        // Gap: restart the median window and the low-pass state.
        if (has_last_ && r.timestamp_us - last_us_ > cfg_.max_gap_us) {
            count_ = 0;
            has_filter_ = false;
        }
        const double dt = has_last_ ? static_cast<double>(r.timestamp_us - last_us_) * 1e-6 : 0.0;
        has_last_ = true;
        last_us_ = r.timestamp_us;
        window_[count_ % 3] = v;
        ++count_;
        const double median = count_ >= 3 ? median3(window_[0], window_[1], window_[2]) : v;
        if (!has_filter_ || cfg_.filter_time_constant_s <= 0.0) {
            filtered_ = median;
            has_filter_ = true;
        } else {
            const double alpha = 1.0 - std::exp(-dt / cfg_.filter_time_constant_s);
            filtered_ += alpha * (median - filtered_);
        }
        out.meta.validity = SampleValidity::Valid;
        out.voltage_V = filtered_;
        out.raw_voltage_V = v;
        out.event = BatteryEvent::Accepted;
        status_ = out;
        return out;
    }

    // Last ACCEPTED status (Unavailable before the first one). Its timestamp ages,
    // so consumers judge freshness with check_battery.
    [[nodiscard]] const BatteryStatus& last_accepted() const noexcept { return status_; }

private:
    static double median3(double a, double b, double c) noexcept {
        if (a > b) {
            const double t = a;
            a = b;
            b = t;
        }
        if (b > c) {
            b = c;
        }
        return a > b ? a : b;
    }

    BatteryConfig cfg_;
    bool ok_ = false;
    double window_[3] = {0.0, 0.0, 0.0};
    std::uint32_t count_ = 0;
    bool has_filter_ = false;
    double filtered_ = 0.0;
    bool has_last_ = false;
    std::uint64_t last_us_ = 0;
    BatteryStatus status_{};
};

[[nodiscard]] inline DataCheck check_battery(const BatteryStatus& s, const TimeContext& ctx) noexcept {
    const bool ok = std::isfinite(s.voltage_V) && s.voltage_V >= 0.0;
    return classify_sample(s.meta, ok, ctx);
}

}  // namespace adcs
