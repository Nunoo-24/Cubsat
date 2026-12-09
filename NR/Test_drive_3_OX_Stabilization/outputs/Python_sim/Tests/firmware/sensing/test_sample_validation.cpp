// S1 boundary tests: ordered availability checks for every shared sample type.
#include <cmath>
#include <cstdint>
#include <limits>

#include "adcs/data_types.hpp"
#include "adcs/sample_validation.hpp"
#include "check.hpp"
#include "sensing_fixtures.hpp"

using namespace adcs;
using sensing_fixtures::identity_attitude;
using sensing_fixtures::valid_meta;
using sensing_fixtures::zero_wheels;

namespace {
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
constexpr double kInf = std::numeric_limits<double>::infinity();
constexpr std::uint64_t kMax = std::numeric_limits<std::uint64_t>::max();

TimeContext sim_ctx(std::uint64_t now, std::uint64_t max_age, std::uint32_t epoch = 0) {
    return {now, ClockDomain::Simulation, epoch, max_age};
}

void test_defaults() {
    const Attitude3DEstimate a;
    CHECK(a.meta.validity == SampleValidity::Unavailable);
    CHECK(a.meta.source == DataSource::Fixture);
    CHECK(a.meta.clock_domain == ClockDomain::Monotonic);
    CHECK(a.meta.timestamp_us == 0 && a.meta.epoch == 0);
    CHECK(check_attitude_3d(a, {0, ClockDomain::Monotonic, 0, 1000}) == DataCheck::Unavailable);
    CHECK(!is_unit_quaternion(a.body_to_world));  // default storage is not a rotation
    const TelemetrySnapshot s;
    CHECK(s.uptime_ms == 0 && s.operating_mode == OperatingMode::Standby);
    CHECK(s.attitude.meta.validity == SampleValidity::Unavailable);
    CHECK(s.wheels.meta.validity == SampleValidity::Unavailable);
    CHECK(AttitudeEstimate{}.meta.validity == SampleValidity::Unavailable);
}

void test_unavailable_wins() {
    Attitude3DEstimate a;  // Unavailable
    a.body_to_world = {kNaN, 0, 0, 0};
    a.meta.timestamp_us = 999;
    a.meta.clock_domain = ClockDomain::Simulation;
    CHECK(check_attitude_3d(a, {0, ClockDomain::Monotonic, 7, 0}) == DataCheck::Unavailable);
}

void test_time_zero_is_an_instant() {
    CHECK(check_attitude_3d(identity_attitude(0), sim_ctx(0, 0)) == DataCheck::Usable);
}

void test_invalid_data() {
    Attitude3DEstimate a = identity_attitude(10);
    a.meta.validity = SampleValidity::Invalid;
    CHECK(check_attitude_3d(a, sim_ctx(10, 5)) == DataCheck::InvalidData);

    a = identity_attitude(10);
    a.body_rate_rad_s.y = kNaN;
    CHECK(check_attitude_3d(a, sim_ctx(10, 5)) == DataCheck::InvalidData);
    a.body_rate_rad_s.y = kInf;
    CHECK(check_attitude_3d(a, sim_ctx(10, 5)) == DataCheck::InvalidData);
    a.body_rate_rad_s.y = -kInf;
    CHECK(check_attitude_3d(a, sim_ctx(10, 5)) == DataCheck::InvalidData);

    a = identity_attitude(10);
    a.body_to_world = {0, 0, 0, 0};  // a zero quaternion must never become a pose
    CHECK(check_attitude_3d(a, sim_ctx(10, 5)) == DataCheck::InvalidData);
    a.body_to_world = {2, 0, 0, 0};
    CHECK(check_attitude_3d(a, sim_ctx(10, 5)) == DataCheck::InvalidData);
    a.body_to_world = {kInf, 0, 0, 0};
    CHECK(check_attitude_3d(a, sim_ctx(10, 5)) == DataCheck::InvalidData);
    a.body_to_world = {1, kNaN, 0, 0};
    CHECK(check_attitude_3d(a, sim_ctx(10, 5)) == DataCheck::InvalidData);
    a.body_to_world = {1.0 + 2e-6, 0, 0, 0};  // just outside 1e-6
    CHECK(check_attitude_3d(a, sim_ctx(10, 5)) == DataCheck::InvalidData);
    a.body_to_world = {1.0 - 2e-6, 0, 0, 0};
    CHECK(check_attitude_3d(a, sim_ctx(10, 5)) == DataCheck::InvalidData);
    a.body_to_world = {1.0 + 5e-7, 0, 0, 0};  // just inside 1e-6
    CHECK(check_attitude_3d(a, sim_ctx(10, 5)) == DataCheck::Usable);
    a.body_to_world = {-1.0, 0, 0, 0};  // q and -q are the same attitude
    CHECK(check_attitude_3d(a, sim_ctx(10, 5)) == DataCheck::Usable);
    a.body_to_world = {0.5, 0.5, 0.5, 0.5};  // genuinely unit, not axis aligned
    CHECK(check_attitude_3d(a, sim_ctx(10, 5)) == DataCheck::Usable);

    a = identity_attitude(10);
    a.meta.validity = static_cast<SampleValidity>(99);  // corrupted enumerator
    CHECK(check_attitude_3d(a, sim_ctx(10, 5)) == DataCheck::InvalidData);
}

void test_clock_mismatch() {
    Attitude3DEstimate a = identity_attitude(10);  // Simulation, epoch 0
    CHECK(check_attitude_3d(a, {10, ClockDomain::Monotonic, 0, 5}) == DataCheck::ClockMismatch);
    CHECK(check_attitude_3d(a, sim_ctx(10, 5, 1)) == DataCheck::ClockMismatch);  // other epoch
    // Representation problems are reported before a clock mismatch.
    a.body_rate_rad_s.x = kNaN;
    CHECK(check_attitude_3d(a, {10, ClockDomain::Monotonic, 0, 5}) == DataCheck::InvalidData);
    // A mismatch is reported before a future timestamp or stale age.
    a = identity_attitude(500);
    CHECK(check_attitude_3d(a, {10, ClockDomain::Monotonic, 0, 5}) == DataCheck::ClockMismatch);
}

void test_future_timestamp() {
    CHECK(check_attitude_3d(identity_attitude(11), sim_ctx(10, 1000)) == DataCheck::FutureTimestamp);
    // Would wrap to a huge "age" (and look usable or stale) with naive unsigned subtraction.
    CHECK(check_attitude_3d(identity_attitude(kMax), sim_ctx(0, kMax)) == DataCheck::FutureTimestamp);
    CHECK(check_attitude_3d(identity_attitude(1), sim_ctx(0, kMax)) == DataCheck::FutureTimestamp);
}

void test_age_limit() {
    const Attitude3DEstimate a = identity_attitude(1000);
    CHECK(check_attitude_3d(a, sim_ctx(1999, 1000)) == DataCheck::Usable);
    CHECK(check_attitude_3d(a, sim_ctx(2000, 1000)) == DataCheck::Usable);  // exactly at the limit
    CHECK(check_attitude_3d(a, sim_ctx(2001, 1000)) == DataCheck::Stale);   // one microsecond beyond
    CHECK(check_attitude_3d(a, sim_ctx(1000, 0)) == DataCheck::Usable);     // age 0, limit 0
    CHECK(check_attitude_3d(a, sim_ctx(1001, 0)) == DataCheck::Stale);
    const Attitude3DEstimate z = identity_attitude(0);
    CHECK(check_attitude_3d(z, sim_ctx(kMax, kMax)) == DataCheck::Usable);      // limit at maximum
    CHECK(check_attitude_3d(z, sim_ctx(kMax, kMax - 1)) == DataCheck::Stale);
}

void test_legacy_yaw_projection_type() {
    AttitudeEstimate y;
    y.meta = valid_meta(0);
    CHECK(check_attitude(y, sim_ctx(0, 0)) == DataCheck::Usable);
    y.yaw_rad = -kPi;  // included
    CHECK(check_attitude(y, sim_ctx(0, 0)) == DataCheck::Usable);
    y.yaw_rad = kPi;  // excluded
    CHECK(check_attitude(y, sim_ctx(0, 0)) == DataCheck::InvalidData);
    y.yaw_rad = 3.2;
    CHECK(check_attitude(y, sim_ctx(0, 0)) == DataCheck::InvalidData);
    y.yaw_rad = -3.2;
    CHECK(check_attitude(y, sim_ctx(0, 0)) == DataCheck::InvalidData);
    y.yaw_rad = kNaN;
    CHECK(check_attitude(y, sim_ctx(0, 0)) == DataCheck::InvalidData);
    y.yaw_rad = 0.25;
    y.body_yaw_rate_rad_s = kInf;
    CHECK(check_attitude(y, sim_ctx(0, 0)) == DataCheck::InvalidData);
    CHECK(check_attitude(AttitudeEstimate{}, sim_ctx(0, 0)) == DataCheck::Unavailable);
}

void test_other_sample_types() {
    WheelSpeedSample w = zero_wheels(100);
    CHECK(check_wheel_speeds(w, sim_ctx(100, 0)) == DataCheck::Usable);
    w.relative_rad_s[2] = kNaN;
    CHECK(check_wheel_speeds(w, sim_ctx(100, 0)) == DataCheck::InvalidData);
    w.relative_rad_s[2] = 0.0;
    w.relative_rad_s[0] = kInf;
    CHECK(check_wheel_speeds(w, sim_ctx(100, 0)) == DataCheck::InvalidData);
    CHECK(check_wheel_speeds(WheelSpeedSample{}, sim_ctx(100, 0)) == DataCheck::Unavailable);

    MotorDiagnosticSample motor;
    motor.meta=valid_meta(100);
    CHECK(check_motor_diagnostics(motor,sim_ctx(100,0))==DataCheck::Usable); // absent optional values remain unavailable
    motor.valid_fields[1]=kMotorDiagQCurrentValid;
    motor.measured_q_current_a[1]=1.25;
    CHECK(check_motor_diagnostics(motor,sim_ctx(100,0))==DataCheck::Usable);
    motor.measured_q_current_a[1]=kNaN;
    CHECK(check_motor_diagnostics(motor,sim_ctx(100,0))==DataCheck::InvalidData);
    motor.valid_fields[1]=0;
    motor.measured_q_current_a[1]=0.0;
    CHECK(check_motor_diagnostics(motor,sim_ctx(100,0))==DataCheck::Usable);
    motor.valid_fields[1]=0x80;
    CHECK(check_motor_diagnostics(motor,sim_ctx(100,0))==DataCheck::InvalidData);
    CHECK(check_motor_diagnostics(MotorDiagnosticSample{},sim_ctx(100,0))==DataCheck::Unavailable);

    ImuSample imu;
    imu.meta = valid_meta(100);
    CHECK(check_imu(imu, sim_ctx(100, 0)) == DataCheck::Usable);  // zero is a usable value when Valid
    imu.specific_force_m_s2.z = kInf;
    CHECK(check_imu(imu, sim_ctx(100, 0)) == DataCheck::InvalidData);
    imu.specific_force_m_s2.z = 0.0;
    imu.gyro_rad_s.x = kNaN;
    CHECK(check_imu(imu, sim_ctx(100, 0)) == DataCheck::InvalidData);
    CHECK(check_imu(ImuSample{}, sim_ctx(100, 0)) == DataCheck::Unavailable);

    MagnetometerSample mag;
    mag.meta = valid_meta(100);
    CHECK(check_magnetometer(mag, sim_ctx(149, 49)) == DataCheck::Usable);
    CHECK(check_magnetometer(mag, sim_ctx(150, 49)) == DataCheck::Stale);
    mag.field_T.x = kNaN;
    CHECK(check_magnetometer(mag, sim_ctx(100, 0)) == DataCheck::InvalidData);
    CHECK(check_magnetometer(MagnetometerSample{}, sim_ctx(100, 0)) == DataCheck::Unavailable);
}

void test_sources() {
    // Fixture and Simulated are usable in their identified context. Hardware is neither
    // blocked nor authorized by the numerical checks (application decision).
    Attitude3DEstimate a = identity_attitude(5);
    for (const DataSource s : {DataSource::Fixture, DataSource::Simulated, DataSource::Hardware}) {
        a.meta.source = s;
        CHECK(check_attitude_3d(a, sim_ctx(5, 0)) == DataCheck::Usable);
    }
}
}  // namespace

int main() {
    test_defaults();
    test_unavailable_wins();
    test_time_zero_is_an_instant();
    test_invalid_data();
    test_clock_mismatch();
    test_future_timestamp();
    test_age_limit();
    test_legacy_yaw_projection_type();
    test_other_sample_types();
    test_sources();
    return finish("sensing.validation");
}
