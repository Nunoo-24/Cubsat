// S2 acquisition stage: rejection order, validity, gaps, mounting, counters,
// epoch reset and configuration validation.
#include <cmath>
#include <cstdint>
#include <limits>

#include "adcs/rotation_math.hpp"
#include "adcs/sample_validation.hpp"
#include "adcs/sensor_acquisition.hpp"
#include "check.hpp"

using namespace adcs;

namespace {
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
constexpr double kInf = std::numeric_limits<double>::infinity();

ImuAcquisitionConfig imu_config(std::uint64_t period_us = 5000) {
    ImuAcquisitionConfig c;
    c.timing.source = DataSource::Simulated;
    c.timing.clock_domain = ClockDomain::Simulation;
    c.timing.epoch = 3;
    c.timing.nominal_period_us = period_us;
    c.gyro_saturation_rad_s = {4.0, 4.0, 4.0};
    c.accel_saturation_m_s2 = {19.0, 19.0, 19.0};
    return c;
}

RawImuReading imu_raw(std::uint64_t t, Vector3 gyro = {0.1, -0.2, 0.3}, Vector3 accel = {0.0, 0.0, 9.8}) {
    return {t, RawReadStatus::Ok, gyro, accel};
}

TimeContext ctx_at(std::uint64_t now) { return {now, ClockDomain::Simulation, 3, 1000000}; }

void test_accepted_sample_metadata() {
    ImuAcquisition acq(imu_config());
    CHECK(acq.configured());
    const ImuAcquisitionResult r = acq.process(imu_raw(1000));
    CHECK(r.event == AcquisitionEvent::Accepted);
    CHECK(r.missing_before == 0);
    CHECK(r.sample.meta.validity == SampleValidity::Valid);
    CHECK(r.sample.meta.source == DataSource::Simulated);
    CHECK(r.sample.meta.clock_domain == ClockDomain::Simulation);
    CHECK(r.sample.meta.epoch == 3);
    CHECK(r.sample.meta.timestamp_us == 1000);
    CHECK(check_imu(r.sample, ctx_at(1000)) == DataCheck::Usable);
    CHECK(r.sample.gyro_rad_s.y == -0.2 && r.sample.specific_force_m_s2.z == 9.8);
    // Time zero is a valid instant.
    ImuAcquisition acq0(imu_config());
    CHECK(acq0.process(imu_raw(0)).event == AcquisitionEvent::Accepted);
}

void test_rejections_are_never_valid_zeros() {
    ImuAcquisition acq(imu_config());
    struct Case {
        RawImuReading raw;
        AcquisitionEvent event;
        SampleValidity validity;
    };
    const Case cases[] = {
        {{10, RawReadStatus::NotReady, {}, {}}, AcquisitionEvent::NotReady, SampleValidity::Unavailable},
        {{20, RawReadStatus::BusError, {}, {}}, AcquisitionEvent::BusError, SampleValidity::Invalid},
        {{30, static_cast<RawReadStatus>(77), {}, {}}, AcquisitionEvent::BusError, SampleValidity::Invalid},
        {imu_raw(40, {kNaN, 0, 0}), AcquisitionEvent::NonFinite, SampleValidity::Invalid},
        {imu_raw(50, {0, 0, 0}, {0, kInf, 0}), AcquisitionEvent::NonFinite, SampleValidity::Invalid},
        {imu_raw(60, {4.0, 0, 0}), AcquisitionEvent::Saturated, SampleValidity::Invalid},
        {imu_raw(70, {0, -4.0, 0}), AcquisitionEvent::Saturated, SampleValidity::Invalid},
        {imu_raw(80, {0, 0, 0}, {0, 0, -19.0}), AcquisitionEvent::Saturated, SampleValidity::Invalid},
    };
    for (const Case& c : cases) {
        const ImuAcquisitionResult r = acq.process(c.raw);
        CHECK(r.event == c.event);
        CHECK(r.sample.meta.validity == c.validity);
        CHECK(check_imu(r.sample, ctx_at(c.raw.timestamp_us)) != DataCheck::Usable);
        CHECK(r.sample.gyro_rad_s.x == 0.0 && r.sample.specific_force_m_s2.z == 0.0);  // storage only
    }
    // Just below saturation is accepted.
    CHECK(acq.process(imu_raw(90, {3.999, 0, 0})).event == AcquisitionEvent::Accepted);
    const AcquisitionCounters& c = acq.counters();
    CHECK(c.not_ready == 1 && c.bus_errors == 2 && c.non_finite == 2 && c.saturated == 3 && c.accepted == 1);
}

void test_order_of_checks() {
    ImuAcquisition acq(imu_config());
    CHECK(acq.process(imu_raw(1000)).event == AcquisitionEvent::Accepted);
    // Bus error wins over a duplicate timestamp; non-finite wins over saturation
    // and ordering; saturation wins over ordering.
    CHECK(acq.process({1000, RawReadStatus::BusError, {}, {}}).event == AcquisitionEvent::BusError);
    CHECK(acq.process(imu_raw(500, {kNaN, 10.0, 0})).event == AcquisitionEvent::NonFinite);
    CHECK(acq.process(imu_raw(500, {10.0, 0, 0})).event == AcquisitionEvent::Saturated);
    CHECK(acq.process(imu_raw(1000)).event == AcquisitionEvent::Duplicate);
    CHECK(acq.process(imu_raw(999)).event == AcquisitionEvent::OutOfOrder);
    // Rejected readings do not move the reference timestamp.
    CHECK(acq.process(imu_raw(6000)).event == AcquisitionEvent::Accepted);
    CHECK(acq.counters().duplicates == 1 && acq.counters().out_of_order == 1);
}

void test_gap_detection() {
    ImuAcquisition acq(imu_config(5000));
    CHECK(acq.process(imu_raw(0)).missing_before == 0);
    CHECK(acq.process(imu_raw(5000)).missing_before == 0);
    CHECK(acq.process(imu_raw(12500)).missing_before == 0);  // exactly 1.5 periods: not a gap
    const ImuAcquisitionResult g1 = acq.process(imu_raw(20001));  // 7501 us > 7500 us
    CHECK(g1.event == AcquisitionEvent::Accepted && g1.missing_before == 1);
    const ImuAcquisitionResult g2 = acq.process(imu_raw(45001));  // 5 periods later
    CHECK(g2.missing_before == 4);
    CHECK(acq.counters().gaps == 2 && acq.counters().missing_estimate == 5);
    // Exactly 2.5 periods rounds half up to 3 periods: 2 missing samples.
    ImuAcquisition half(imu_config(5000));
    (void)half.process(imu_raw(0));
    CHECK(half.process(imu_raw(12500)).missing_before == 2);
    // Explicit threshold and disabled detection.
    ImuAcquisitionConfig cfg = imu_config(5000);
    cfg.timing.gap_threshold_us = 20000;
    ImuAcquisition wide(cfg);
    (void)wide.process(imu_raw(0));
    CHECK(wide.process(imu_raw(20000)).missing_before == 0);
    CHECK(wide.process(imu_raw(40001)).missing_before == 3);
    ImuAcquisition off(imu_config(0));
    (void)off.process(imu_raw(0));
    CHECK(off.process(imu_raw(10000000)).missing_before == 0);
    CHECK(off.counters().gaps == 0);
}

void test_mounting_rotation() {
    ImuAcquisitionConfig cfg = imu_config();
    // Sensor rotated +90 deg about body Z: sensor +X points along body +Y.
    cfg.sensor_to_body = quaternion_from_rotation_vector({0.0, 0.0, kPi / 2.0});
    ImuAcquisition acq(cfg);
    const ImuAcquisitionResult r = acq.process(imu_raw(0, {1.0, 0.0, 0.0}, {0.0, 2.0, 9.8}));
    CHECK(norm(sub(r.sample.gyro_rad_s, {0.0, 1.0, 0.0})) <= 1e-12);
    CHECK(norm(sub(r.sample.specific_force_m_s2, {-2.0, 0.0, 9.8})) <= 1e-12);
    // Saturation is judged in SENSOR axes, before the mapping.
    cfg.gyro_saturation_rad_s = {kInf, 1.0, kInf};
    ImuAcquisition acq2(cfg);
    CHECK(acq2.process(imu_raw(0, {2.0, 0.0, 0.0})).event == AcquisitionEvent::Accepted);
    CHECK(acq2.process(imu_raw(10, {0.0, 1.0, 0.0})).event == AcquisitionEvent::Saturated);
}

void test_reset_starts_new_epoch() {
    ImuAcquisition acq(imu_config());
    (void)acq.process(imu_raw(5000));
    CHECK(acq.process(imu_raw(1000)).event == AcquisitionEvent::OutOfOrder);
    acq.reset(4);
    CHECK(acq.counters().accepted == 0 && acq.counters().out_of_order == 0);
    const ImuAcquisitionResult r = acq.process(imu_raw(1000));
    CHECK(r.event == AcquisitionEvent::Accepted);
    CHECK(r.sample.meta.epoch == 4);
    // A consumer still on the old epoch sees a clock mismatch, never a usable sample.
    CHECK(check_imu(r.sample, ctx_at(1000)) == DataCheck::ClockMismatch);
}

void test_configuration_validation() {
    ImuAcquisitionConfig cfg = imu_config();
    cfg.timing.source = DataSource::Fixture;
    ImuAcquisition a(cfg);
    CHECK(!a.configured());
    const ImuAcquisitionResult r = a.process(imu_raw(0));
    CHECK(r.event == AcquisitionEvent::NotConfigured && r.sample.meta.validity == SampleValidity::Invalid);
    CHECK(a.counters().not_configured == 1);

    cfg = imu_config();
    cfg.timing.source = static_cast<DataSource>(9);
    CHECK(!ImuAcquisition(cfg).configured());
    cfg = imu_config();
    cfg.timing.clock_domain = static_cast<ClockDomain>(9);
    CHECK(!ImuAcquisition(cfg).configured());
    cfg = imu_config();
    cfg.sensor_to_body = Quaternion{};  // zero: not a rotation
    CHECK(!ImuAcquisition(cfg).configured());
    cfg = imu_config();
    cfg.sensor_to_body = {1.0, 0.1, 0.0, 0.0};  // not unit: not silently normalized
    CHECK(!ImuAcquisition(cfg).configured());
    cfg = imu_config();
    cfg.gyro_saturation_rad_s = {1.0, 0.0, 1.0};
    CHECK(!ImuAcquisition(cfg).configured());
    cfg = imu_config();
    cfg.accel_saturation_m_s2 = {kNaN, 1.0, 1.0};
    CHECK(!ImuAcquisition(cfg).configured());
    cfg = imu_config(5000);
    cfg.timing.gap_threshold_us = 4000;  // below one period
    CHECK(!ImuAcquisition(cfg).configured());
    cfg = imu_config();
    cfg.timing.source = DataSource::Hardware;
    cfg.timing.clock_domain = ClockDomain::Monotonic;
    CHECK(ImuAcquisition(cfg).configured());
    // Default-constructed acquisition refuses everything.
    ImuAcquisition unconfigured;
    CHECK(unconfigured.process(imu_raw(0)).event == AcquisitionEvent::NotConfigured);
}

void test_magnetometer_channel() {
    MagAcquisitionConfig cfg;
    cfg.timing = {DataSource::Hardware, ClockDomain::Monotonic, 0, 12500, 0};
    cfg.sensor_to_body = quaternion_from_rotation_vector({kPi, 0.0, 0.0});  // flipped about X
    cfg.field_saturation_T = {4e-4, 4e-4, 4e-4};
    MagAcquisition acq(cfg);
    CHECK(acq.configured());
    const MagAcquisitionResult r = acq.process({100, RawReadStatus::Ok, {20e-6, 5e-6, -30e-6}});
    CHECK(r.event == AcquisitionEvent::Accepted);
    CHECK(norm(sub(r.sample.field_T, {20e-6, -5e-6, 30e-6})) <= 1e-18);
    CHECK(check_magnetometer(r.sample, {100, ClockDomain::Monotonic, 0, 0}) == DataCheck::Usable);
    CHECK(acq.process({200, RawReadStatus::Ok, {4e-4, 0, 0}}).event == AcquisitionEvent::Saturated);
    CHECK(acq.process({300, RawReadStatus::Ok, {0, kNaN, 0}}).event == AcquisitionEvent::NonFinite);
    CHECK(acq.process({100, RawReadStatus::Ok, {0, 0, 0}}).event == AcquisitionEvent::Duplicate);
    CHECK(acq.process({50, RawReadStatus::Ok, {0, 0, 0}}).event == AcquisitionEvent::OutOfOrder);
    CHECK(acq.process({400, RawReadStatus::NotReady, {}}).sample.meta.validity == SampleValidity::Unavailable);
    CHECK(acq.process({500, RawReadStatus::BusError, {}}).event == AcquisitionEvent::BusError);
    const MagAcquisitionResult gap = acq.process({100 + 4 * 12500, RawReadStatus::Ok, {1e-6, 0, 0}});
    CHECK(gap.missing_before == 3);
    MagAcquisitionConfig bad = cfg;
    bad.field_saturation_T = {-1.0, 1.0, 1.0};
    CHECK(!MagAcquisition(bad).configured());
}

void test_counter_saturation_arithmetic() {
    // A gap of ~2^40 periods saturates the 32-bit missing estimate instead of wrapping.
    ImuAcquisition acq(imu_config(1));
    (void)acq.process(imu_raw(0));
    const ImuAcquisitionResult r = acq.process(imu_raw(std::uint64_t{1} << 40));
    CHECK(r.missing_before == 0xFFFFFFFFu);
    const ImuAcquisitionResult r2 = acq.process(imu_raw((std::uint64_t{1} << 40) + 100));
    CHECK(r2.missing_before == 99u);
    CHECK(acq.counters().missing_estimate == 0xFFFFFFFFu);
    // Largest timestamp is handled without overflow.
    ImuAcquisition top(imu_config());
    (void)top.process(imu_raw(0));
    CHECK(top.process(imu_raw(UINT64_MAX)).event == AcquisitionEvent::Accepted);
}
}  // namespace

int main() {
    test_accepted_sample_metadata();
    test_rejections_are_never_valid_zeros();
    test_order_of_checks();
    test_gap_detection();
    test_mounting_rotation();
    test_reset_starts_new_epoch();
    test_configuration_validation();
    test_magnetometer_channel();
    test_counter_saturation_arithmetic();
    return finish("sensing.sensor_acquisition");
}
