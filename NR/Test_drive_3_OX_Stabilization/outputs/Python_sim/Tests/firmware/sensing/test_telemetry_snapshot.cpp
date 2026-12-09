// S1 snapshot boundary: supplied state is preserved; nothing is invented or repaired.
#include <cstdint>
#include <type_traits>

#include "adcs/data_types.hpp"
#include "adcs/sample_validation.hpp"
#include "adcs/telemetry_snapshot.hpp"
#include "check.hpp"
#include "sensing_fixtures.hpp"

using namespace adcs;

int main() {
    // The example snapshot preserves every supplied value, source and validity.
    const TelemetrySnapshot s = sensing_fixtures::example_snapshot();
    CHECK(s.uptime_ms == 5400);
    CHECK(s.operating_mode == OperatingMode::Standby);
    CHECK(s.attitude.meta.timestamp_us == 5400000);
    CHECK(s.attitude.meta.validity == SampleValidity::Valid);
    CHECK(s.attitude.meta.source == DataSource::Fixture);
    CHECK(s.attitude.meta.clock_domain == ClockDomain::Simulation);
    CHECK(s.attitude.body_to_world.w == 1.0 && s.attitude.body_to_world.x == 0.0);
    CHECK(s.attitude.body_rate_rad_s.z == -0.1);
    CHECK(s.wheels.relative_rad_s[0] == 10.0 && s.wheels.relative_rad_s[1] == -20.0 &&
          s.wheels.relative_rad_s[2] == 30.0);
    // The sample is usable at its own capture instant; uptime is a separate quantity.
    const TimeContext ctx{5400000, ClockDomain::Simulation, 0, 0};
    CHECK(check_attitude_3d(s.attitude, ctx) == DataCheck::Usable);
    CHECK(check_wheel_speeds(s.wheels, ctx) == DataCheck::Usable);

    // Unavailable input stays unavailable; it never becomes a valid zero.
    const TelemetrySnapshot u =
        make_telemetry_snapshot(0, OperatingMode::Standby, Attitude3DEstimate{}, WheelSpeedSample{});
    CHECK(u.attitude.meta.validity == SampleValidity::Unavailable);
    CHECK(u.wheels.meta.validity == SampleValidity::Unavailable);
    const TimeContext mono{0, ClockDomain::Monotonic, 0, 1000};
    CHECK(check_attitude_3d(u.attitude, mono) == DataCheck::Unavailable);
    CHECK(check_wheel_speeds(u.wheels, mono) == DataCheck::Unavailable);

    // Mixed validity is preserved independently: usable attitude, unavailable wheels.
    const TelemetrySnapshot m = make_telemetry_snapshot(
        7, OperatingMode::Standby, sensing_fixtures::identity_attitude(0), WheelSpeedSample{});
    CHECK(check_attitude_3d(m.attitude, {0, ClockDomain::Simulation, 0, 0}) == DataCheck::Usable);
    CHECK(check_wheel_speeds(m.wheels, {0, ClockDomain::Simulation, 0, 0}) == DataCheck::Unavailable);

    // No repair: an off-norm quaternion survives unchanged and is reported by the check.
    Attitude3DEstimate bad = sensing_fixtures::identity_attitude(0);
    bad.body_to_world = {2.0, 0.0, 0.0, 0.0};
    const TelemetrySnapshot b =
        make_telemetry_snapshot(1, OperatingMode::Standby, bad, sensing_fixtures::zero_wheels(0));
    CHECK(b.attitude.body_to_world.w == 2.0);
    CHECK(check_attitude_3d(b.attitude, {0, ClockDomain::Simulation, 0, 0}) == DataCheck::InvalidData);

    // Value semantics: later changes to the source do not alter the snapshot.
    Attitude3DEstimate src = sensing_fixtures::identity_attitude(7);
    const TelemetrySnapshot c =
        make_telemetry_snapshot(2, OperatingMode::Standby, src, sensing_fixtures::zero_wheels(7));
    src.body_rate_rad_s.x = 9.0;
    CHECK(c.attitude.body_rate_rad_s.x == 0.0);

    // Maximum uptime is carried without truncation.
    const TelemetrySnapshot big = make_telemetry_snapshot(
        UINT64_MAX, OperatingMode::Standby, Attitude3DEstimate{}, WheelSpeedSample{});
    CHECK(big.uptime_ms == UINT64_MAX);

    static_assert(std::is_nothrow_default_constructible_v<TelemetrySnapshot>);
    return finish("sensing.snapshot");
}
