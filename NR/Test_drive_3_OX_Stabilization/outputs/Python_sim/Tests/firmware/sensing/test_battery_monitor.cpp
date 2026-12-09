// S5 battery acquisition (portable part): divider and calibration arithmetic,
// rejection order, the ADC top-of-range rule, filtering (median + low-pass),
// gap handling, freshness through the S1 checks, configuration refusals.
#include <cmath>
#include <cstdint>
#include <limits>

#include "adcs/battery_monitor.hpp"
#include "adcs/sample_validation.hpp"
#include "check.hpp"

using namespace adcs;

namespace {
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

BatteryConfig config() {
    BatteryConfig c;
    c.source = DataSource::Hardware;
    c.clock_domain = ClockDomain::Monotonic;
    return c;
}

// Pin millivolts for a pack voltage with the nominal 100k/13k divider.
double pin_for(double pack_V) { return pack_V * 13.0 / 113.0 * 1000.0; }

BatteryReading reading(std::uint64_t t, double pin_mV, bool ok = true) { return {t, ok, pin_mV}; }

BatteryStatus battery_status(std::uint64_t t, double voltage, bool valid = true) {
    BatteryStatus status;
    status.meta.timestamp_us = t;
    status.meta.clock_domain = ClockDomain::Monotonic;
    status.meta.source = DataSource::Hardware;
    status.meta.validity = valid ? SampleValidity::Valid : SampleValidity::Invalid;
    status.event = valid ? BatteryEvent::Accepted : BatteryEvent::ReadError;
    status.voltage_V = voltage;
    return status;
}

void test_divider_and_range() {
    const BatteryConfig c = config();
    CHECK(std::fabs(divider_pack_voltage(c, 2899.115) - 25.2) < 1e-3);
    CHECK(std::fabs(divider_pack_voltage(c, pin_for(22.2)) - 22.2) < 1e-12);
    // The documented range finding: a full 6S pack (25.2 V) is above the reliable
    // ADC range (2750 mV at the pin = 23.9 V) and is refused, not misreported.
    CHECK(std::fabs(divider_pack_voltage(c, 2750.0) - 23.904) < 1e-3);
    BatteryMonitor m(c);
    CHECK(m.config_valid());
    CHECK(m.process(reading(1000, pin_for(25.2))).event == BatteryEvent::AboveRange);
    const BatteryStatus s = m.process(reading(2000, pin_for(23.0)));
    CHECK(s.event == BatteryEvent::Accepted && s.meta.validity == SampleValidity::Valid);
    CHECK(std::fabs(s.voltage_V - 23.0) < 1e-12 && std::fabs(s.raw_voltage_V - 23.0) < 1e-12);
}

void test_rejection_order_and_validity() {
    BatteryConfig c = config();
    c.offset_V = -4.9;
    BatteryMonitor m(c);
    CHECK(m.last_accepted().meta.validity == SampleValidity::Unavailable);
    CHECK(m.process(reading(1000, 0.0, false)).event == BatteryEvent::ReadError);
    CHECK(m.process(reading(1000, 0.0)).event == BatteryEvent::BelowRange);
    CHECK(m.process(reading(1000, kNaN)).event == BatteryEvent::ReadError);
    CHECK(m.process(reading(1000, -5.0)).event == BatteryEvent::BelowRange);
    CHECK(m.process(reading(1000, 2751.0)).event == BatteryEvent::AboveRange);
    CHECK(m.process(reading(1000, 100.0)).event == BatteryEvent::Implausible);  // 0.87 V - 4.9 V < 0
    const BatteryStatus ok = m.process(reading(2000, pin_for(20.0)));
    CHECK(ok.event == BatteryEvent::Accepted && std::fabs(ok.voltage_V - 15.1) < 1e-9);
    const BatteryStatus dup = m.process(reading(2000, pin_for(20.0)));
    CHECK(dup.event == BatteryEvent::OutOfOrder && dup.meta.validity == SampleValidity::Invalid);
    CHECK(m.process(reading(1500, pin_for(20.0))).event == BatteryEvent::OutOfOrder);
    // A rejected reading carries no voltage and leaves the last accepted status alone.
    const BatteryStatus bad = m.process(reading(3000, 0.0, false));
    CHECK(bad.meta.validity == SampleValidity::Invalid && bad.voltage_V == 0.0);
    CHECK(m.last_accepted().meta.timestamp_us == 2000 && std::fabs(m.last_accepted().voltage_V - 15.1) < 1e-9);
}

void test_filtering() {
    BatteryConfig c = config();
    c.filter_time_constant_s = 1.0;
    BatteryMonitor m(c);
    std::uint64_t t = 0;
    for (int i = 0; i < 20; ++i) {
        t += 100000;  // 10 Hz
        CHECK(std::fabs(m.process(reading(t, pin_for(22.0))).voltage_V - 22.0) < 1e-12);
    }
    // A single spike is removed by the median of three.
    t += 100000;
    CHECK(std::fabs(m.process(reading(t, pin_for(23.5))).voltage_V - 22.0) < 1e-12);
    t += 100000;
    CHECK(std::fabs(m.process(reading(t, pin_for(22.0))).voltage_V - 22.0) < 1e-12);
    // Step 22 -> 21 V: first-order response with tau = 1 s after the median delay.
    double v = 0.0;
    for (int i = 0; i < 12; ++i) {
        t += 100000;
        v = m.process(reading(t, pin_for(21.0))).voltage_V;
    }
    // 12 samples, the first one held by the median: 11 low-pass steps of 0.1 s.
    const double expected = 21.0 + 1.0 * std::exp(-1.1);
    CHECK(std::fabs(v - expected) < 1e-9);
    // A gap longer than max_gap_us restarts the filter: the new level appears at once.
    t += 3000000;
    CHECK(std::fabs(m.process(reading(t, pin_for(19.0))).voltage_V - 19.0) < 1e-12);
    // filter_time_constant_s = 0 disables the low-pass (median only).
    BatteryConfig nc = config();
    nc.filter_time_constant_s = 0.0;
    BatteryMonitor n(nc);
    (void)n.process(reading(100000, pin_for(20.0)));
    (void)n.process(reading(200000, pin_for(21.0)));
    CHECK(std::fabs(n.process(reading(300000, pin_for(21.0))).voltage_V - 21.0) < 1e-12);
}

void test_freshness_and_reset() {
    BatteryMonitor m(config());
    (void)m.process(reading(1000000, pin_for(22.0)));
    const BatteryStatus& s = m.last_accepted();
    CHECK(check_battery(s, {1000000, ClockDomain::Monotonic, 0, 500000}) == DataCheck::Usable);
    CHECK(check_battery(s, {1600000, ClockDomain::Monotonic, 0, 500000}) == DataCheck::Stale);
    CHECK(check_battery(s, {1000000, ClockDomain::Simulation, 0, 500000}) == DataCheck::ClockMismatch);
    m.reset(5);
    CHECK(check_battery(m.last_accepted(), {1000000, ClockDomain::Monotonic, 5, 500000}) == DataCheck::Unavailable);
    const BatteryStatus after = m.process(reading(900000, pin_for(22.0)));  // older time is fine after reset
    CHECK(after.event == BatteryEvent::Accepted && after.meta.epoch == 5);
}

void test_two_point_calibration_and_config() {
    double gain = 0.0;
    double offset = 0.0;
    // Meter reads 2 % high plus 0.1 V.
    CHECK(battery_two_point_calibration(20.0, 20.5, 24.0, 24.58, gain, offset));
    CHECK(std::fabs(gain - 1.02) < 1e-12 && std::fabs(offset - 0.1) < 1e-12);
    CHECK(!battery_two_point_calibration(20.0, 20.5, 20.5, 21.0, gain, offset));  // too close
    CHECK(!battery_two_point_calibration(kNaN, 20.5, 24.0, 24.5, gain, offset));
    BatteryConfig c = config();
    c.gain = gain;
    c.offset_V = offset;
    BatteryMonitor m(c);
    CHECK(std::fabs(m.process(reading(1000, pin_for(22.0))).voltage_V - (1.02 * 22.0 + 0.1)) < 1e-12);

    BatteryConfig measured = config();
    measured.gain = 1.8459822; // 25.20 V pack / nominal 13.6513 V from 1570.5 mV D0
    BatteryMonitor board(measured);
    CHECK(std::fabs(board.process(reading(1000, 1570.5)).voltage_V - 25.2) < 1e-5);

    BatteryConfig bad = config();
    bad.source = DataSource::Fixture;
    CHECK(!battery_config_ok(bad));
    BatteryMonitor nm(bad);
    CHECK(nm.process(reading(1000, 2000.0)).event == BatteryEvent::NotConfigured);
    bad = config();
    bad.r_bottom_ohm = 0.0;
    CHECK(!battery_config_ok(bad));
    bad = config();
    bad.gain = 3.0;
    CHECK(!battery_config_ok(bad));
    bad = config();
    bad.pin_max_reliable_mV = 0.0;
    CHECK(!battery_config_ok(bad));
    bad = config();
    bad.clock_domain = static_cast<ClockDomain>(4);
    CHECK(!battery_config_ok(bad));
    bad = config();
    bad.max_gap_us = 0;
    CHECK(!battery_config_ok(bad));
}

void test_low_battery_warning_hysteresis_and_recovery() {
    CHECK(kBatteryCellCount == 6);
    CHECK(kLowBatteryWarningPerCell_V == 3.8);
    CHECK(kLowBatteryWarningPack_V == 22.8);
    CHECK(kLowBatteryCriticalPerCell_V == 3.5);
    CHECK(kLowBatteryCriticalPack_V == 21.0);
    LowBatteryWarning warning;
    CHECK(!warning.update(battery_status(100000, 20.0, false)));
    CHECK(!warning.warning()); // invalid readings cannot trigger the beeper
    CHECK(!warning.update(battery_status(200000, 22.81)));
    CHECK(!warning.update(battery_status(300000, 22.8))); // exact trip voltage starts debounce
    CHECK(warning.assert_pending());
    CHECK(warning.assert_elapsed_ms(1299999) == 999); // not asserted before 1 s
    for (std::uint64_t t = 400000; t <= 1200000; t += 100000)
        CHECK(!warning.update(battery_status(t, 22.8)));
    CHECK(warning.update(battery_status(1300000, 22.8))); // exact 22.8 V is warning
    CHECK(warning.warning());
    CHECK(!warning.update(battery_status(1400000, 22.79))); // one SOS event per low transition
    CHECK(!warning.update(battery_status(1500000, 23.39)));
    CHECK(warning.warning()); // hysteresis has not crossed recovery voltage
    for (std::uint64_t t = 1600000; t <= 4500000; t += 100000)
        CHECK(!warning.update(battery_status(t, 23.4)));
    CHECK(warning.warning());
    CHECK(!warning.update(battery_status(4600000, 23.4)));
    CHECK(!warning.warning());
    CHECK(!warning.update(battery_status(4700000, 22.8)));
    CHECK(warning.assert_pending());
    for (std::uint64_t t = 4800000; t <= 5600000; t += 100000)
        CHECK(!warning.update(battery_status(t, 22.8)));
    CHECK(warning.update(battery_status(5700000, 22.8))); // rearmed at exact threshold
    CHECK(warning.warning());

    LowBatteryWarning interrupted;
    CHECK(!interrupted.update(battery_status(100000, 22.8)));
    CHECK(interrupted.assert_pending());
    CHECK(!interrupted.update(battery_status(200000, 22.8, false)));
    CHECK(!interrupted.assert_pending()); // a failed ADC sample breaks continuity
    CHECK(!interrupted.update(battery_status(300000, 22.8)));
    CHECK(!interrupted.update(battery_status(600000, 22.8))); // gap > 250 ms restarts dwell
    for (std::uint64_t t = 700000; t <= 1500000; t += 100000)
        CHECK(!interrupted.update(battery_status(t, 22.8)));
    CHECK(interrupted.update(battery_status(1600000, 22.8)));
    CHECK(interrupted.warning());

    LowBatteryCritical critical;
    CHECK(!critical.update(battery_status(100000, 21.01)));
    CHECK(!critical.critical());
    CHECK(!critical.update(battery_status(200000, 20.99, false)));
    CHECK(critical.update(battery_status(300000, 21.0)));
    CHECK(critical.critical());
    CHECK(!critical.update(battery_status(400000, 24.0, false)));
    CHECK(critical.critical());
    CHECK(!critical.update(battery_status(500000, 24.0))); // recovery dwell begins
    for (std::uint64_t t = 600000; t <= 1400000; t += 100000) {
        CHECK(!critical.update(battery_status(t, 24.0)));
        CHECK(critical.critical());
    }
    CHECK(!critical.update(battery_status(1500000, 24.0)));
    CHECK(!critical.critical()); // full second of fresh >21 V samples clears it
    CHECK(!critical.update(battery_status(1600000, 21.01)));
    CHECK(!critical.critical()); // exactly/above threshold does not re-trigger
    CHECK(critical.update(battery_status(1700000, 21.0)));
    CHECK(critical.critical());
    CHECK(!critical.update(battery_status(1800000, 24.0)));
    CHECK(!critical.update(battery_status(2100001, 24.0))); // >250 ms gap restarts dwell
    CHECK(critical.critical());
    for (std::uint64_t t = 2200001; t <= 3100001; t += 100000)
        CHECK(!critical.update(battery_status(t, 24.0)));
    CHECK(!critical.update(battery_status(3200001, 24.0)));
    CHECK(!critical.critical());
}
}  // namespace

int main() {
    test_divider_and_range();
    test_rejection_order_and_validity();
    test_filtering();
    test_freshness_and_reset();
    test_two_point_calibration_and_config();
    test_low_battery_warning_hysteresis_and_recovery();
    return finish("sensing.battery_monitor");
}
