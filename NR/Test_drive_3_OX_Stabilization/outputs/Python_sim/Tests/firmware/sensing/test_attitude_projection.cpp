// S1 legacy Yaw projection: compared with the simulator's own Python reference
// (simulator.dynamics.three_axis.euler_from_quaternion and the ICD 0.3 rate formula)
// plus explicit singularity and validity behaviour.
#include <cmath>
#include <cstdint>
#include <limits>

#include "adcs/attitude_projection.hpp"
#include "adcs/data_types.hpp"
#include "adcs/sample_validation.hpp"
#include "check.hpp"
#include "sensing_fixtures.hpp"

using namespace adcs;
using sensing_fixtures::identity_attitude;

namespace {
struct GoldenCase {
    double q[4];
    double rate[3];
    double yaw;
    double yaw_rate;
};

#include "golden_projection.inc"

constexpr double kTol = 1e-12;
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

Attitude3DEstimate make(const Quaternion& q, const Vector3& rate) {
    Attitude3DEstimate a = identity_attitude(100);
    a.body_to_world = q;
    a.body_rate_rad_s = rate;
    return a;
}

Quaternion about(double angle, double ax, double ay, double az) {
    const double s = std::sin(angle / 2.0);
    return {std::cos(angle / 2.0), ax * s, ay * s, az * s};
}

void test_golden() {
    int n = 0;
    for (const GoldenCase& g : kGolden) {
        const Attitude3DEstimate in = make({g.q[0], g.q[1], g.q[2], g.q[3]}, {g.rate[0], g.rate[1], g.rate[2]});
        const AttitudeEstimate out = project_legacy_yaw(in);
        CHECK(out.meta.validity == SampleValidity::Valid);
        CHECK(std::fabs(out.yaw_rad - g.yaw) <= kTol);
        CHECK(std::fabs(out.body_yaw_rate_rad_s - g.yaw_rate) <= kTol);
        CHECK(out.yaw_rad >= -kPi && out.yaw_rad < kPi);
        CHECK(check_attitude(out, {100, ClockDomain::Simulation, 0, 0}) == DataCheck::Usable);
        ++n;
    }
    CHECK(n >= 20);
}

void test_reduces_to_body_z_yaw() {
    // Pure yaw (DYN1 reduction): the projected rate equals the body-Z rate exactly.
    const AttitudeEstimate o = project_legacy_yaw(make(about(0.6, 0, 0, 1), {0.0, 0.0, -0.25}));
    CHECK(std::fabs(o.yaw_rad - 0.6) <= kTol);
    CHECK(std::fabs(o.body_yaw_rate_rad_s - (-0.25)) <= kTol);
    // Identity attitude, zero rate: valid zero yaw (a measurement, not "missing").
    const AttitudeEstimate z = project_legacy_yaw(identity_attitude(0));
    CHECK(z.meta.validity == SampleValidity::Valid && z.yaw_rad == 0.0 && z.body_yaw_rate_rad_s == 0.0);
}

void test_q_and_minus_q_equivalent() {
    const Quaternion q = about(1.1, 0.0, 0.6, 0.8);
    const Quaternion nq{-q.w, -q.x, -q.y, -q.z};
    const AttitudeEstimate a = project_legacy_yaw(make(q, {0.1, 0.2, 0.3}));
    const AttitudeEstimate b = project_legacy_yaw(make(nq, {0.1, 0.2, 0.3}));
    CHECK(std::fabs(a.yaw_rad - b.yaw_rad) <= kTol);
    CHECK(std::fabs(a.body_yaw_rate_rad_s - b.body_yaw_rate_rad_s) <= kTol);
}

void test_yaw_wrap_boundary() {
    // 180 degrees about Z: atan2 sits on +pi/-pi; the result must lie in [-pi, pi).
    const AttitudeEstimate a = project_legacy_yaw(make(about(kPi, 0, 0, 1), {0, 0, 0}));
    CHECK(a.meta.validity == SampleValidity::Valid);
    CHECK(a.yaw_rad >= -kPi && a.yaw_rad < kPi);
    CHECK(std::fabs(std::fabs(a.yaw_rad) - kPi) <= 1e-9);
}

void test_singularity() {
    // Pitch +90 degrees about Y: legacy projection unavailable, full pose still usable.
    const Attitude3DEstimate up = make(about(kPi / 2.0, 0, 1, 0), {0.1, 0.2, 0.3});
    const TimeContext ctx{100, ClockDomain::Simulation, 0, 0};
    CHECK(check_attitude_3d(up, ctx) == DataCheck::Usable);
    const AttitudeEstimate p = project_legacy_yaw(up);
    CHECK(p.meta.validity == SampleValidity::Unavailable);
    CHECK(check_attitude(p, ctx) == DataCheck::Unavailable);
    CHECK(project_legacy_yaw(make(about(-kPi / 2.0, 0, 1, 0), {0, 0, 0})).meta.validity ==
          SampleValidity::Unavailable);
    // Just outside the suppression band (|cos(pitch)| a little above 1e-4) stays available.
    const double pitch_ok = kPi / 2.0 - 2e-4;
    CHECK(project_legacy_yaw(make(about(pitch_ok, 0, 1, 0), {0, 0, 0.1})).meta.validity == SampleValidity::Valid);
    // Just inside it (|cos(pitch)| about 5e-5) is unavailable.
    const double pitch_bad = kPi / 2.0 - 5e-5;
    CHECK(project_legacy_yaw(make(about(pitch_bad, 0, 1, 0), {0, 0, 0.1})).meta.validity ==
          SampleValidity::Unavailable);
}

void test_validity_propagation() {
    // Unavailable stays unavailable (not a valid zero); metadata is carried over.
    Attitude3DEstimate u;
    u.meta.timestamp_us = 55;
    u.meta.epoch = 3;
    const AttitudeEstimate ou = project_legacy_yaw(u);
    CHECK(ou.meta.validity == SampleValidity::Unavailable && ou.meta.timestamp_us == 55 && ou.meta.epoch == 3);

    // Invalid input, non-unit quaternion and non-finite rate yield an Invalid projection.
    Attitude3DEstimate a = identity_attitude(10);
    a.meta.validity = SampleValidity::Invalid;
    CHECK(project_legacy_yaw(a).meta.validity == SampleValidity::Invalid);
    a = make({2, 0, 0, 0}, {0, 0, 0});
    CHECK(project_legacy_yaw(a).meta.validity == SampleValidity::Invalid);
    a = make({0, 0, 0, 0}, {0, 0, 0});
    CHECK(project_legacy_yaw(a).meta.validity == SampleValidity::Invalid);
    a = make(Quaternion::identity(), {kNaN, 0, 0});
    CHECK(project_legacy_yaw(a).meta.validity == SampleValidity::Invalid);

    // Metadata of a valid projection is copied unchanged.
    Attitude3DEstimate v = identity_attitude(1234);
    v.meta.epoch = 9;
    v.meta.source = DataSource::Simulated;
    const AttitudeEstimate ov = project_legacy_yaw(v);
    CHECK(ov.meta.timestamp_us == 1234 && ov.meta.epoch == 9 && ov.meta.source == DataSource::Simulated &&
          ov.meta.clock_domain == ClockDomain::Simulation);
}
}  // namespace

int main() {
    test_golden();
    test_reduces_to_body_z_yaw();
    test_q_and_minus_q_equivalent();
    test_yaw_wrap_boundary();
    test_singularity();
    test_validity_propagation();
    return finish("sensing.projection");
}
