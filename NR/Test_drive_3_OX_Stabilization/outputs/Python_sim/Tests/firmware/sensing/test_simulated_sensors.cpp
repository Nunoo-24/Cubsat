// S2 simulated sensors and sampling schedule: physics/frames of the ideal model,
// each declared error term, statistics, reproducibility, refusal of invalid
// inputs, datasheet profiles and an end-to-end run through the acquisition stage.
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <vector>

#include "adcs/rotation_math.hpp"
#include "adcs/sample_validation.hpp"
#include "adcs/sensor_acquisition.hpp"
#include "adcs/simulated_sensors.hpp"
#include "check.hpp"
#include "support/kinematic_trajectory.hpp"
#include "support/sensor_simulation.hpp"

using namespace adcs;

namespace {
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
const double g = kStandardGravity;

bool near(const Vector3& a, const Vector3& b, double tol) { return norm(sub(a, b)) <= tol; }

SensorTruth truth_at(std::uint64_t t, const Quaternion& q, const Vector3& w = {}, const Vector3& alpha = {}) {
    SensorTruth s;
    s.timestamp_us = t;
    s.body_to_world = q;
    s.body_rate_rad_s = w;
    s.body_angular_accel_rad_s2 = alpha;
    return s;
}

void test_ideal_at_rest() {
    SimulatedImu imu(ideal_imu_config(), 1);
    CHECK(imu.config_valid());
    const RawImuReading r = imu.measure(truth_at(0, Quaternion::identity()));
    CHECK(r.status == RawReadStatus::Ok);
    CHECK(near(r.gyro_rad_s, {0, 0, 0}, 0.0));
    CHECK(near(r.specific_force_m_s2, {0, 0, g}, 1e-15));  // specific force points UP at rest
    const Vector3 field = example_field_world_T();
    SimulatedMagnetometer mag(ideal_mag_config(field), 2);
    const RawMagReading m = mag.measure(truth_at(0, Quaternion::identity()));
    CHECK(m.status == RawReadStatus::Ok && near(m.field_T, field, 0.0));
}

void test_ideal_frames_with_attitude_and_mounting() {
    SimulatedImuConfig cfg = ideal_imu_config();
    cfg.sensor_to_body = quaternion_from_euler(0.1, -0.4, 2.0);
    SimulatedImu imu(cfg, 1);
    const Quaternion q = quaternion_from_euler(0.3, 0.2, -1.0);
    const Vector3 w{0.2, -0.1, 0.5};
    const RawImuReading raw = imu.measure(truth_at(1000, q, w));
    // The acquisition stage with the SAME mounting recovers body-frame truth.
    ImuAcquisitionConfig acfg;
    acfg.timing = {DataSource::Simulated, ClockDomain::Simulation, 0, 5000, 0};
    acfg.sensor_to_body = cfg.sensor_to_body;
    ImuAcquisition acq(acfg);
    const ImuAcquisitionResult r = acq.process(raw);
    CHECK(r.event == AcquisitionEvent::Accepted);
    CHECK(near(r.sample.gyro_rad_s, w, 1e-15));
    CHECK(near(r.sample.specific_force_m_s2, rotate_inverse(q, {0, 0, g}), 1e-14));
    // Sensor-axis value differs from the body value when mounted rotated.
    CHECK(!near(raw.gyro_rad_s, w, 1e-3));

    SimulatedMagConfig mcfg = ideal_mag_config(example_field_world_T());
    mcfg.sensor_to_body = quaternion_from_euler(kPi, 0.0, 0.0);
    SimulatedMagnetometer mag(mcfg, 1);
    MagAcquisitionConfig macfg;
    macfg.timing = {DataSource::Simulated, ClockDomain::Simulation, 0, 0, 0};
    macfg.sensor_to_body = mcfg.sensor_to_body;
    MagAcquisition macq(macfg);
    const MagAcquisitionResult mr = macq.process(mag.measure(truth_at(1000, q)));
    CHECK(near(mr.sample.field_T, rotate_inverse(q, example_field_world_T()), 1e-20));
    // A disturbance field is added in body axes.
    SimulatedMagnetometer mag2(mcfg, 1);
    const MagAcquisitionResult md = macq.process(mag2.measure(truth_at(2000, q), {1e-6, 0, 0}));
    CHECK(near(md.sample.field_T, add(rotate_inverse(q, example_field_world_T()), {1e-6, 0, 0}), 1e-20));
}

void test_lever_arm_and_pivot_acceleration() {
    SimulatedImuConfig cfg = ideal_imu_config();
    cfg.lever_arm_body_m = {0.1, 0.0, 0.0};
    SimulatedImu imu(cfg, 1);
    // omega x (omega x r) = (-0.4, 0, 0); alpha x r = (0, 0.3, 0)
    const RawImuReading r = imu.measure(truth_at(0, Quaternion::identity(), {0, 0, 2.0}, {0, 0, 3.0}));
    CHECK(near(r.specific_force_m_s2, {-0.4, 0.3, g}, 1e-14));
    // Free fall of the pivot: zero specific force.
    SimulatedImu imu2(ideal_imu_config(), 1);
    SensorTruth t = truth_at(0, quaternion_from_euler(0.5, 0.2, 0.1));
    t.pivot_accel_world_m_s2 = {0.0, 0.0, -g};
    CHECK(near(imu2.measure(t).specific_force_m_s2, {0, 0, 0}, 1e-14));
}

void test_deterministic_error_terms() {
    SimulatedImuConfig cfg = ideal_imu_config();
    cfg.gyro.constant_bias = {0.01, -0.02, 0.03};
    cfg.gyro.scale_misalignment = Matrix3::diagonal({1.1, 0.9, 1.0});
    cfg.gyro.scale_misalignment.m[0][1] = 0.05;
    SimulatedImu imu(cfg, 1);
    const RawImuReading r = imu.measure(truth_at(0, Quaternion::identity(), {1.0, 2.0, 3.0}));
    CHECK(near(r.gyro_rad_s, {1.1 + 0.1 + 0.01, 1.8 - 0.02, 3.0 + 0.03}, 1e-14));
    CHECK(near(imu.true_gyro_bias(), cfg.gyro.constant_bias, 0.0));

    SimulatedImuConfig q = ideal_imu_config();
    q.gyro.resolution = 0.1;
    q.gyro.full_scale = {1.0, 1.0, 1.0};
    SimulatedImu quant(q, 1);
    const RawImuReading rq = quant.measure(truth_at(0, Quaternion::identity(), {0.234, -5.0, 0.96}));
    CHECK(std::fabs(rq.gyro_rad_s.x - 0.2) <= 1e-15);
    CHECK(rq.gyro_rad_s.y == -1.0);  // clamped at -full scale
    CHECK(rq.gyro_rad_s.z == 1.0);   // 0.96 -> 1.0 by rounding, then within scale
}

void test_white_noise_statistics() {
    SimulatedImuConfig cfg = ideal_imu_config();
    cfg.gyro.white_noise_std = {0.01, 0.02, 0.0};
    SimulatedImu imu(cfg, 11);
    const int n = 40000;
    double s1 = 0, s2 = 0, sy = 0, zmax = 0;
    for (int i = 0; i < n; ++i) {
        const RawImuReading r = imu.measure(truth_at(static_cast<std::uint64_t>(i) * 1000, Quaternion::identity()));
        s1 += r.gyro_rad_s.x * r.gyro_rad_s.x;
        s2 += r.gyro_rad_s.x;
        sy += r.gyro_rad_s.y * r.gyro_rad_s.y;
        zmax = std::fmax(zmax, std::fabs(r.gyro_rad_s.z));
    }
    CHECK(std::fabs(std::sqrt(s1 / n) - 0.01) < 0.0003);
    CHECK(std::fabs(s2 / n) < 0.0002);
    CHECK(std::fabs(std::sqrt(sy / n) - 0.02) < 0.0006);
    CHECK(zmax == 0.0);
}

void test_bias_random_walk_statistics() {
    // Var(walk(t)) = sigma^2 * t. 400 independent runs over 1 s.
    SimulatedImuConfig cfg = ideal_imu_config();
    cfg.gyro.bias_random_walk_per_sqrt_s = {0.01, 0.0, 0.0};
    double sum2 = 0.0;
    const int runs = 400;
    for (int k = 0; k < runs; ++k) {
        SimulatedImu imu(cfg, 1000 + static_cast<std::uint64_t>(k));
        for (int i = 0; i <= 100; ++i) {
            (void)imu.measure(truth_at(static_cast<std::uint64_t>(i) * 10000, Quaternion::identity()));
        }
        const double b = imu.true_gyro_bias().x;
        sum2 += b * b;
        CHECK(imu.true_gyro_bias().y == 0.0);
    }
    const double var = sum2 / runs;
    CHECK(var > 0.8e-4 && var < 1.2e-4);
    // A repeated timestamp does not advance the walk.
    SimulatedImu imu(cfg, 5);
    (void)imu.measure(truth_at(1000, Quaternion::identity()));
    (void)imu.measure(truth_at(2000, Quaternion::identity()));
    const Vector3 before = imu.true_gyro_bias();
    (void)imu.measure(truth_at(2000, Quaternion::identity()));
    CHECK(near(imu.true_gyro_bias(), before, 0.0));
}

void test_reproducibility() {
    DeterministicRandom draw_a(77);
    DeterministicRandom draw_b(77);
    const SimulatedImuConfig ca = mpu6050_datasheet_imu_config(draw_a, 44.0, 44.0);
    const SimulatedImuConfig cb = mpu6050_datasheet_imu_config(draw_b, 44.0, 44.0);
    SimulatedImu a(ca, 9);
    SimulatedImu b(cb, 9);
    SimulatedImu c(ca, 10);
    bool same = true;
    bool differs = false;
    for (int i = 0; i < 200; ++i) {
        const SensorTruth t = truth_at(static_cast<std::uint64_t>(i) * 5000, quaternion_from_euler(0.1 * i, 0, 0),
                                       {0.1, 0.2, 0.3});
        const RawImuReading ra = a.measure(t);
        const RawImuReading rb = b.measure(t);
        const RawImuReading rc = c.measure(t);
        same = same && ra.gyro_rad_s.x == rb.gyro_rad_s.x && ra.specific_force_m_s2.z == rb.specific_force_m_s2.z;
        differs = differs || ra.gyro_rad_s.x != rc.gyro_rad_s.x;
    }
    CHECK(same);
    CHECK(differs);
    // reset(seed) replays the same sequence.
    a.reset(9);
    SimulatedImu fresh(ca, 9);
    const SensorTruth t0 = truth_at(0, Quaternion::identity());
    CHECK(a.measure(t0).gyro_rad_s.y == fresh.measure(t0).gyro_rad_s.y);
}

void test_refuses_invalid_inputs() {
    SimulatedImu imu(ideal_imu_config(), 1);
    CHECK(imu.measure(truth_at(0, Quaternion{})).status == RawReadStatus::BusError);
    CHECK(imu.measure(truth_at(0, {1.0, 0.1, 0.0, 0.0})).status == RawReadStatus::BusError);
    CHECK(imu.measure(truth_at(0, Quaternion::identity(), {kNaN, 0, 0})).status == RawReadStatus::BusError);
    SimulatedImuConfig bad = ideal_imu_config();
    bad.gyro.white_noise_std = {-1.0, 0, 0};
    SimulatedImu b1(bad, 1);
    CHECK(!b1.config_valid());
    CHECK(b1.measure(truth_at(0, Quaternion::identity())).status == RawReadStatus::BusError);
    bad = ideal_imu_config();
    bad.accel.full_scale = {0.0, 1.0, 1.0};
    CHECK(!SimulatedImu(bad, 1).config_valid());
    bad = ideal_imu_config();
    bad.sensor_to_body = Quaternion{};
    CHECK(!SimulatedImu(bad, 1).config_valid());
    bad = ideal_imu_config();
    bad.gyro.scale_misalignment.m[2][2] = kNaN;
    CHECK(!SimulatedImu(bad, 1).config_valid());
    SimulatedMagnetometer mag(ideal_mag_config({kNaN, 0, 0}), 1);
    CHECK(!mag.config_valid());
    SimulatedMagnetometer mag2(ideal_mag_config(example_field_world_T()), 1);
    CHECK(mag2.measure(truth_at(0, Quaternion::identity()), {kNaN, 0, 0}).status == RawReadStatus::BusError);
}

void test_schedule_basics() {
    SampleScheduleConfig cfg;
    cfg.start_us = 1000;
    cfg.period_us = 5000;
    cfg.end_us = 51000;
    SampleSchedule s(cfg, 1);
    CHECK(s.config_valid());
    std::vector<std::uint64_t> times;
    for (ScheduledEvent e = s.next(); e.action != ScheduledAction::End; e = s.next()) {
        CHECK(e.action == ScheduledAction::Measure);
        times.push_back(e.timestamp_us);
    }
    CHECK(times.size() == 10);
    CHECK(times.front() == 1000 && times.back() == 46000);
    CHECK(s.next().action == ScheduledAction::End);  // stays exhausted
}

void test_schedule_jitter_drop_and_outage() {
    SampleScheduleConfig cfg;
    cfg.start_us = 10000;
    cfg.period_us = 5000;
    cfg.end_us = 10000 + 5000ull * 20000;
    cfg.jitter_us = 400;
    cfg.drop_probability = 0.05;
    cfg.bus_error_probability = 0.02;
    cfg.duplicate_probability = 0.01;
    cfg.outages[0] = {50000, 100000};  // nominal 50000..95000 are skipped (10 instants)
    SampleSchedule s(cfg, 3);
    int measure = 0, drop = 0, bus = 0, dup = 0, total = 0;
    std::uint64_t last = 0;
    std::uint64_t last_measure = 0;
    bool first = true;
    for (ScheduledEvent e = s.next(); e.action != ScheduledAction::End; e = s.next()) {
        if (e.action == ScheduledAction::Duplicate) {
            ++dup;
            CHECK(e.timestamp_us == last_measure);
            continue;
        }
        ++total;
        const std::uint64_t nominal = ((e.timestamp_us + 2500) / 5000) * 5000;
        CHECK(e.timestamp_us + 400 >= nominal && e.timestamp_us <= nominal + 400);
        CHECK(!(nominal >= 50000 && nominal < 100000));
        CHECK(first || e.timestamp_us > last);
        first = false;
        last = e.timestamp_us;
        if (e.action == ScheduledAction::Measure) {
            ++measure;
            last_measure = e.timestamp_us;
        } else if (e.action == ScheduledAction::Drop) {
            ++drop;
        } else if (e.action == ScheduledAction::BusError) {
            ++bus;
        }
    }
    CHECK(total == 20000 - 10);
    CHECK(drop > 0.04 * total && drop < 0.06 * total);
    CHECK(bus > 0.014 * total && bus < 0.026 * total);
    CHECK(dup > 0.006 * measure && dup < 0.014 * measure);
    // Same seed, same events.
    SampleSchedule s1(cfg, 3);
    SampleSchedule s2(cfg, 3);
    bool same = true;
    for (int i = 0; i < 1000; ++i) {
        const ScheduledEvent a = s1.next();
        const ScheduledEvent b = s2.next();
        same = same && a.timestamp_us == b.timestamp_us && a.action == b.action;
    }
    CHECK(same);
}

void test_schedule_config_validation() {
    SampleScheduleConfig ok;
    ok.start_us = 10000;
    ok.period_us = 5000;
    CHECK(schedule_config_ok(ok));
    SampleScheduleConfig c = ok;
    c.period_us = 0;
    CHECK(!schedule_config_ok(c));
    c = ok;
    c.jitter_us = 2499;  // 2j < period
    CHECK(schedule_config_ok(c));
    c.jitter_us = 2500;  // 2j == period
    CHECK(!schedule_config_ok(c));
    c = ok;
    c.start_us = 1000;
    c.jitter_us = 1000;  // equal to start: allowed
    CHECK(schedule_config_ok(c));
    c.jitter_us = 1001;  // larger than start: timestamps could wrap below zero
    CHECK(!schedule_config_ok(c));
    c = ok;
    c.drop_probability = 1.5;
    CHECK(!schedule_config_ok(c));
    c = ok;
    c.drop_probability = 0.6;
    c.bus_error_probability = 0.6;
    CHECK(!schedule_config_ok(c));
    c = ok;
    c.duplicate_probability = kNaN;
    CHECK(!schedule_config_ok(c));
    c = ok;
    c.outages[1] = {200, 100};
    CHECK(!schedule_config_ok(c));
    SampleSchedule invalid(c, 1);
    CHECK(!invalid.config_valid() && invalid.next().action == ScheduledAction::End);
}

void test_datasheet_profiles() {
    // 0.005 deg/s/sqrt(Hz) over 100 Hz gives the datasheet's 0.05 deg/s rms.
    CHECK(std::fabs(noise_std_from_density(0.005, 100.0) - 0.05) <= 1e-15);
    for (std::uint64_t seed = 1; seed <= 50; ++seed) {
        DeterministicRandom draw(seed);
        const SimulatedImuConfig c = mpu6050_datasheet_imu_config(draw, 44.0, 44.0);
        const double zro = 20.0 * kDegToRad;
        CHECK(std::fabs(c.gyro.constant_bias.x) <= zro && std::fabs(c.gyro.constant_bias.z) <= zro);
        CHECK(std::fabs(c.gyro.white_noise_std.x - 0.005 * kDegToRad * std::sqrt(44.0)) <= 1e-18);
        CHECK(std::fabs(c.accel.constant_bias.x) <= 0.050 * g && std::fabs(c.accel.constant_bias.z) <= 0.080 * g);
        CHECK(std::fabs(c.accel.scale_misalignment.m[1][1] - 1.0) <= 0.03);
        CHECK(std::fabs(c.accel.scale_misalignment.m[0][2]) <= 0.02);
        CHECK(c.gyro.scale_misalignment.m[0][0] == 1.0);  // gyro scale tolerance not modelled
        CHECK(std::fabs(c.gyro.full_scale.y - 250.0 * kDegToRad) <= 1e-15);
        CHECK(std::fabs(c.accel.resolution - g / 16384.0) <= 1e-18);
        CHECK(SimulatedImu(c, 1).config_valid());

        const SimulatedMagConfig m = lis3mdl_datasheet_mag_config(draw, example_field_world_T());
        CHECK(std::fabs(m.field.constant_bias.y) <= 1e-4);
        CHECK(std::fabs(m.field.white_noise_std.z - 4.1e-7) <= 1e-20);
        CHECK(m.field.scale_misalignment.m[0][1] == m.field.scale_misalignment.m[1][0]);
        CHECK(std::fabs(m.field.resolution - 1e-4 / 6842.0) <= 1e-22);
        CHECK(SimulatedMagnetometer(m, 1).config_valid());
    }
    const Vector3 f = example_field_world_T();
    CHECK(std::fabs(norm(f) - 45e-6) <= 1e-18);
    CHECK(std::fabs(std::atan2(-f.z, f.x) - 55.0 * kDegToRad) <= 1e-12);
}

void test_end_to_end_through_acquisition() {
    sensing_support::PiecewiseRotation traj(quaternion_from_euler(0.05, -0.02, 0.3));
    traj.rest(1.0).slew({0, 0, 1}, 0.8, 0.3, 0.6).rest(1.0);
    sensing_support::SensorSimulationConfig cfg;
    cfg.imu = ideal_imu_config();
    cfg.mag = ideal_mag_config(example_field_world_T());
    cfg.imu_schedule.start_us = 5000;
    cfg.imu_schedule.period_us = 5000;
    cfg.imu_schedule.end_us = static_cast<std::uint64_t>(traj.duration_s() * 1e6);
    cfg.imu_schedule.drop_probability = 0.02;
    cfg.imu_schedule.bus_error_probability = 0.01;
    cfg.imu_schedule.duplicate_probability = 0.01;
    cfg.mag_schedule.start_us = 12500;
    cfg.mag_schedule.period_us = 12500;
    cfg.mag_schedule.end_us = cfg.imu_schedule.end_us;
    cfg.seed = 4;
    const sensing_support::SensorLog log =
        sensing_support::simulate_sensors(cfg, [&](std::uint64_t t, SensorTruth& out) {
            out = traj.at_us(t);
            return true;
        });
    ImuAcquisitionConfig icfg;
    icfg.timing = {DataSource::Simulated, ClockDomain::Simulation, 0, 5000, 0};
    MagAcquisitionConfig mcfg;
    mcfg.timing = {DataSource::Simulated, ClockDomain::Simulation, 0, 12500, 0};
    ImuAcquisition imu(icfg);
    MagAcquisition mag(mcfg);
    std::uint64_t previous = 0;
    double max_rate_error = 0.0;
    double max_field_error = 0.0;
    for (const sensing_support::SensorRecord& r : log.records) {
        const std::uint64_t t = r.kind == sensing_support::RecordKind::Imu ? r.imu.timestamp_us : r.mag.timestamp_us;
        CHECK(t >= previous);  // the merged log is time ordered
        previous = t;
        if (r.kind == sensing_support::RecordKind::Imu) {
            const ImuAcquisitionResult a = imu.process(r.imu);
            if (a.event == AcquisitionEvent::Accepted) {
                const SensorTruth truth = traj.at_us(t);
                max_rate_error = std::fmax(max_rate_error, norm(sub(a.sample.gyro_rad_s, truth.body_rate_rad_s)));
            }
        } else {
            const MagAcquisitionResult a = mag.process(r.mag);
            CHECK(a.event == AcquisitionEvent::Accepted);
            const SensorTruth truth = traj.at_us(t);
            max_field_error = std::fmax(
                max_field_error, norm(sub(a.sample.field_T, rotate_inverse(truth.body_to_world, example_field_world_T()))));
        }
    }
    CHECK(max_rate_error <= 1e-15);
    CHECK(max_field_error <= 1e-20);
    const AcquisitionCounters& c = imu.counters();
    CHECK(c.duplicates > 0 && c.bus_errors > 0 && c.gaps > 0);
    CHECK(c.accepted + c.bus_errors + c.duplicates == static_cast<std::uint32_t>(
                                                          std::count_if(log.records.begin(), log.records.end(),
                                                                        [](const sensing_support::SensorRecord& r) {
                                                                            return r.kind ==
                                                                                   sensing_support::RecordKind::Imu;
                                                                        })));
    CHECK(mag.counters().accepted > 200);
}
}  // namespace

int main() {
    test_ideal_at_rest();
    test_ideal_frames_with_attitude_and_mounting();
    test_lever_arm_and_pivot_acceleration();
    test_deterministic_error_terms();
    test_white_noise_statistics();
    test_bias_random_walk_statistics();
    test_reproducibility();
    test_refuses_invalid_inputs();
    test_schedule_basics();
    test_schedule_jitter_drop_and_outage();
    test_schedule_config_validation();
    test_datasheet_profiles();
    test_end_to_end_through_acquisition();
    return finish("sensing.simulated_sensors");
}
