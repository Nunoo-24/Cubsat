// S8 visual/inertial coordination (DRAFT for C9).
//
// Part 1, exact: attitude history interpolation/extrapolation and its refusals,
// pointing geometry and roll-policy helpers, the tracker state machine with
// exact synthetic observations.
// Part 2, closed chain in simulation: simulated IMU/magnetometer -> S2
// acquisition -> S3 calibration/estimator -> tracker; synthetic camera frames
// rendered from TRUTH at the capture instant -> S7 detector -> delivered to the
// tracker 100 ms later. Truth is used only to simulate sensors/images and to
// evaluate. Simulation evidence only: no camera, cube, controller or level is
// claimed.
#include <cmath>
#include <cstdint>
#include <cstdio>

#include "adcs/attitude_history.hpp"
#include "adcs/deterministic_random.hpp"
#include "adcs/rotation_math.hpp"
#include "adcs/visual_observation.hpp"
#include "adcs/visual_target_tracker.hpp"
#include "check.hpp"
#include "support/kinematic_trajectory.hpp"
#include "support/visual_scenario.hpp"

using namespace adcs;
using sensing_support::PiecewiseRotation;

namespace {
constexpr double kDeg = kPi / 180.0;
constexpr ClockDomain kDomain = ClockDomain::Simulation;

double angle_deg(const Vector3& a, const Vector3& b) {
    return std::atan2(norm(cross(a, b)), dot(a, b)) / kDeg;
}

Quaternion constant_rate(const Quaternion& q0, const Vector3& omega, double t) {
    return multiply(q0, quaternion_from_rotation_vector(scale(omega, t)));
}

Attitude3DEstimate estimate_of(std::uint64_t t_us, const Quaternion& q, const Vector3& rate,
                               SampleValidity v = SampleValidity::Valid) {
    Attitude3DEstimate e;
    e.meta = {t_us, kDomain, DataSource::Simulated, v, 0};
    e.body_to_world = q;
    e.body_rate_rad_s = rate;
    return e;
}

VisualObservation observation_of(std::uint64_t t_capture_us, const Vector3& ray_body) {
    VisualObservation o;
    o.meta = {t_capture_us, kDomain, DataSource::Simulated, SampleValidity::Valid, 0};
    o.status = TargetStatus::Detected;
    Vector3 r;
    (void)try_normalize(ray_body, r);
    o.direction_body = r;
    o.azimuth_error_rad = azimuth_of(r);
    o.elevation_error_rad = elevation_of(r);
    return o;
}

VisualObservation not_visible(std::uint64_t t_capture_us) {
    VisualObservation o;
    o.meta = {t_capture_us, kDomain, DataSource::Simulated, SampleValidity::Unavailable, 0};
    o.status = TargetStatus::NotFound;
    return o;
}

// ---------------------------------------------------------------------------
// Attitude history
// ---------------------------------------------------------------------------

void test_history_interpolation() {
    const Vector3 omega = scale(Vector3{0.3, -0.5, 0.81}, 1.0 / norm(Vector3{0.3, -0.5, 0.81}));  // 1 rad/s
    const Quaternion q0 = quaternion_from_euler(0.2, -0.4, 1.1);
    // Sparse entries (0.1 rad apart): true slerp, exact for a constant body rate.
    AttitudeHistory<64> h(AttitudeHistoryConfig{200000, 20000});
    for (int k = 0; k <= 20; ++k) {
        const double t = 0.1 * k;
        CHECK(h.push(static_cast<std::uint64_t>(k) * 100000u, constant_rate(q0, omega, t), omega) ==
              HistoryPush::Stored);
    }
    DeterministicRandom r(5);
    double worst = 0.0;
    for (int i = 0; i < 500; ++i) {
        const std::uint64_t t_us = static_cast<std::uint64_t>(r.uniform(0.0, 2000000.0));
        Quaternion q;
        CHECK(h.lookup(t_us, q) == AttitudeLookup::Interpolated);
        worst = std::fmax(worst, rotation_angle_between(q, constant_rate(q0, omega, 1e-6 * static_cast<double>(t_us))));
    }
    CHECK(worst < 1e-12);
    Quaternion q;
    CHECK(h.lookup(700000, q) == AttitudeLookup::Interpolated);  // exactly on an entry
    CHECK(rotation_angle_between(q, constant_rate(q0, omega, 0.7)) < 1e-15);
    // Dense entries (5 ms): the near-parallel branch, still far below any need.
    AttitudeHistory<512> d;
    for (int k = 0; k <= 400; ++k) {
        CHECK(d.push(static_cast<std::uint64_t>(k) * 5000u, constant_rate(q0, omega, 0.005 * k), omega) ==
              HistoryPush::Stored);
    }
    worst = 0.0;
    for (int i = 0; i < 500; ++i) {
        const std::uint64_t t_us = static_cast<std::uint64_t>(r.uniform(0.0, 2000000.0));
        CHECK(d.lookup(t_us, q) == AttitudeLookup::Interpolated);
        worst = std::fmax(worst, rotation_angle_between(q, constant_rate(q0, omega, 1e-6 * static_cast<double>(t_us))));
    }
    CHECK(worst < 1e-9);
}

void test_history_bounds_and_refusals() {
    const Vector3 omega{0.0, 0.0, 0.5};
    AttitudeHistory<8> h;  // gap 20 ms, extrapolation 20 ms
    Quaternion q;
    CHECK(h.lookup(0, q) == AttitudeLookup::Empty && h.empty());
    for (int k = 0; k < 20; ++k) {
        CHECK(h.push(static_cast<std::uint64_t>(k) * 5000u, constant_rate(Quaternion::identity(), omega, 0.005 * k),
                     omega) == HistoryPush::Stored);
    }
    // Ring buffer: the 8 newest entries (60..95 ms) remain.
    CHECK(h.size() == 8 && h.capacity() == 8 && h.oldest_us() == 60000 && h.newest_us() == 95000);
    CHECK(h.lookup(59999, q) == AttitudeLookup::TooOld);
    CHECK(h.lookup(60000, q) == AttitudeLookup::Interpolated);
    CHECK(h.lookup(77500, q) == AttitudeLookup::Interpolated);
    CHECK(rotation_angle_between(q, constant_rate(Quaternion::identity(), omega, 0.0775)) < 1e-12);
    // Extrapolation with the newest rate (exact for a constant rate), bounded.
    CHECK(h.lookup(115000, q) == AttitudeLookup::Extrapolated);
    CHECK(rotation_angle_between(q, constant_rate(Quaternion::identity(), omega, 0.115)) < 1e-12);
    CHECK(h.lookup(115001, q) == AttitudeLookup::TooNew);
    CHECK(h.lookup(95000, q) == AttitudeLookup::Interpolated);
    // Refused pushes leave the history unchanged.
    CHECK(h.push(95000, Quaternion::identity(), omega) == HistoryPush::Duplicate);
    CHECK(h.push(90000, Quaternion::identity(), omega) == HistoryPush::OutOfOrder);
    CHECK(h.push(100000, Quaternion{0.0, 0.0, 0.0, 0.0}, omega) == HistoryPush::Invalid);
    CHECK(h.push(100000, Quaternion{0.9, 0.0, 0.0, 0.0}, omega) == HistoryPush::Invalid);
    CHECK(h.push(100000, Quaternion::identity(), Vector3{std::nan(""), 0.0, 0.0}) == HistoryPush::Invalid);
    CHECK(h.size() == 8 && h.newest_us() == 95000);
    // A gap longer than the limit is never interpolated across.
    CHECK(h.push(116000, constant_rate(Quaternion::identity(), omega, 0.116), omega) == HistoryPush::Stored);
    CHECK(h.lookup(105000, q) == AttitudeLookup::Gap);
    CHECK(h.lookup(116000, q) == AttitudeLookup::Interpolated);
    CHECK(h.push(136000, constant_rate(Quaternion::identity(), omega, 0.136), omega) == HistoryPush::Stored);
    CHECK(h.lookup(126000, q) == AttitudeLookup::Interpolated);  // exactly 20 ms apart: allowed
    h.clear();
    CHECK(h.empty() && h.lookup(126000, q) == AttitudeLookup::Empty);
    CHECK(!attitude_history_config_ok(AttitudeHistoryConfig{0, 0}));
}

// ---------------------------------------------------------------------------
// Pointing geometry and roll policies
// ---------------------------------------------------------------------------

void test_pointing_geometry() {
    const Vector3 x{1, 0, 0};
    // Signs follow VisualObservation: target to the left (+Y) -> positive Z
    // rotation; target up (+Z) -> negative Y rotation.
    const Vector3 rz = pointing_error_rotation(x, {0.0, 1.0, 0.0});
    CHECK(std::fabs(rz.z - kPi / 2.0) < 1e-15 && std::fabs(rz.x) < 1e-15 && std::fabs(rz.y) < 1e-15);
    const Vector3 ry = pointing_error_rotation(x, {std::cos(0.1), 0.0, std::sin(0.1)});
    CHECK(std::fabs(ry.y + 0.1) < 1e-15 && std::fabs(ry.x) < 1e-15 && std::fabs(ry.z) < 1e-15);
    CHECK(norm(pointing_error_rotation(x, x)) == 0.0);
    const Vector3 opp = pointing_error_rotation(x, {-1.0, 0.0, 0.0});
    CHECK(std::fabs(norm(opp) - kPi) < 1e-12 && std::fabs(opp.x) < 1e-12);
    // No line-of-sight component; the minimal attitude puts the reference on the target.
    DeterministicRandom r(9);
    for (int i = 0; i < 200; ++i) {
        const Quaternion q = quaternion_from_euler(r.uniform(-3, 3), r.uniform(-1.5, 1.5), r.uniform(-3, 3));
        Vector3 ref;
        Vector3 tgt;
        CHECK(try_normalize(Vector3{1.0, r.uniform(-0.5, 0.5), r.uniform(-0.5, 0.5)}, ref));
        CHECK(try_normalize(Vector3{r.uniform(-1, 1), r.uniform(-1, 1), r.uniform(-1, 1)}, tgt));
        const Vector3 e = pointing_error_rotation(ref, tgt);
        CHECK(std::fabs(dot(e, ref)) < 1e-12 && std::fabs(dot(e, tgt)) < 1e-12);
        const Quaternion qd = pointing_attitude_minimal(q, e);
        CHECK(angle_deg(rotate(qd, ref), rotate(q, tgt)) < 1e-9);
        // Level policy: reference on the target, body up in the vertical plane, upward.
        const Vector3 up_w{0, 0, 1};
        const Vector3 up_b{0, 0, 1};
        const Vector3 tw = rotate(q, tgt);
        Quaternion ql;
        if (pointing_attitude_level(tw, ref, up_w, up_b, ql)) {
            CHECK(angle_deg(rotate(ql, ref), tw) < 1e-9);
            Vector3 side;
            CHECK(try_normalize(cross(tw, up_w), side));
            const Vector3 ub_w = rotate(ql, up_b);
            CHECK(std::fabs(dot(ub_w, side)) < 1e-12);
            // Of the attitudes with ref on tw, this one has the highest body-up.
            const Quaternion other =
                multiply(quaternion_from_rotation_vector(scale(tw, 0.2)), ql);  // rolled about the line of sight
            CHECK(dot(ub_w, up_w) >= dot(rotate(other, up_b), up_w) - 1e-12);
        } else {
            CHECK(norm(cross(tw, up_w)) < 1e-3 || norm(cross(ref, up_b)) < 1e-3);
        }
    }
    Quaternion untouched = Quaternion::identity();
    CHECK(!pointing_attitude_level({0, 0, 1}, x, {0, 0, 1}, {0, 0, 1}, untouched));  // target straight up
    CHECK(!pointing_attitude_level({1, 0, 0}, x, {0, 0, 0}, {0, 0, 1}, untouched));
    CHECK(rotation_angle_between(untouched, Quaternion::identity()) == 0.0);
}

// ---------------------------------------------------------------------------
// Tracker state machine (exact observations)
// ---------------------------------------------------------------------------

struct ExactWorld {
    Vector3 omega{0.0, 0.0, 0.05};  // slow rotation
    Quaternion q0 = quaternion_from_euler(0.05, -0.1, 0.3);
    Vector3 target_world{0.9, 0.3, 0.1};
    [[nodiscard]] Quaternion q(std::uint64_t t_us) const {
        return constant_rate(q0, omega, 1e-6 * static_cast<double>(t_us));
    }
    [[nodiscard]] Vector3 ray(std::uint64_t t_us, const Vector3& tw) const {
        Vector3 d;
        (void)try_normalize(rotate_inverse(q(t_us), tw), d);
        return d;
    }
    [[nodiscard]] Vector3 ray(std::uint64_t t_us) const { return ray(t_us, target_world); }
};

template <std::size_t N>
void feed(VisualTargetTracker<N>& tr, const ExactWorld& w, std::uint64_t from_us, std::uint64_t to_us) {
    for (std::uint64_t t = from_us; t <= to_us; t += 5000) {
        CHECK(tr.on_attitude(estimate_of(t, w.q(t), w.omega)) == AttitudeInputEvent::Stored);
    }
}

void test_tracker_states() {
    const ExactWorld w;
    VisualTrackerConfig cfg;
    cfg.clock_domain = kDomain;
    VisualTargetTracker<> tr(cfg);
    const Vector3 boresight{1, 0, 0};
    CHECK(tr.configured());
    // No attitude yet.
    VisualPointing p = tr.output(1000, boresight);
    CHECK(p.status == VisualPointingStatus::AttitudeUnavailable && p.meta.validity == SampleValidity::Unavailable);
    CHECK(tr.on_observation(observation_of(1000, w.ray(1000)), 101000) == VisualObservationEvent::RejectedNoAttitude);
    CHECK(tr.diagnostics().last_lookup_failure == AttitudeLookup::Empty);
    feed(tr, w, 0, 1000000);
    p = tr.output(1000000, boresight);
    CHECK(p.status == VisualPointingStatus::NoTarget && p.state == VisualTrackState::NoTarget);
    CHECK(p.meta.validity == SampleValidity::Unavailable);  // never a zero error
    // Acquisition: two consistent frames.
    CHECK(tr.on_observation(observation_of(850000, w.ray(850000)), 950000) == VisualObservationEvent::Candidate);
    CHECK(tr.state() == VisualTrackState::Acquiring);
    CHECK(tr.output(950000, boresight).status == VisualPointingStatus::NoTarget);
    CHECK(tr.on_observation(observation_of(900000, w.ray(900000)), 1000000) == VisualObservationEvent::Confirmed);
    CHECK(tr.state() == VisualTrackState::Tracking && tr.diagnostics().acquisitions == 1);
    // A control instant before the last capture: the age saturates at 0.
    CHECK(tr.output(850000, boresight).target_age_us == 0);
    CHECK(tr.diagnostics().last_latency_us == 100000);
    // Tracking: the pointing at "now" equals the true ray at "now" (exact attitude).
    p = tr.output(1000000, boresight);
    CHECK(p.status == VisualPointingStatus::Ok && p.meta.validity == SampleValidity::Valid);
    CHECK(p.meta.timestamp_us == 1000000 && p.meta.clock_domain == kDomain && p.meta.source == DataSource::Simulated);
    CHECK(angle_deg(p.target_body, w.ray(1000000)) < 1e-9);
    CHECK(p.target_age_us == 100000);
    CHECK(std::fabs(p.azimuth_error_rad - azimuth_of(w.ray(1000000))) < 1e-12);
    CHECK(std::fabs(p.elevation_error_rad - elevation_of(w.ray(1000000))) < 1e-12);
    CHECK(std::fabs(p.angle_to_reference_rad - angle_deg(boresight, w.ray(1000000)) * kDeg) < 1e-12);
    CHECK(norm(sub(p.error_rotation_body, pointing_error_rotation(boresight, w.ray(1000000)))) < 1e-12);
    // Any reference ray (Phase 7 pixel set-point): errors are differences.
    const Vector3 ref2{0.95, 0.1, 0.2};
    p = tr.output(1000000, ref2);
    CHECK(p.status == VisualPointingStatus::Ok && std::fabs(norm(p.reference_body) - 1.0) < 1e-15);
    CHECK(std::fabs(p.azimuth_error_rad - (azimuth_of(w.ray(1000000)) - azimuth_of(ref2))) < 1e-12);
    CHECK(std::fabs(p.elevation_error_rad - (elevation_of(w.ray(1000000)) - elevation_of(ref2))) < 1e-12);
    CHECK(std::fabs(p.angle_to_reference_rad - angle_deg(ref2, w.ray(1000000)) * kDeg) < 1e-12);
    // Propagated to a control instant after the newest attitude (12 ms extrapolation).
    p = tr.output(1012000, boresight);
    CHECK(p.status == VisualPointingStatus::Ok && angle_deg(p.target_body, w.ray(1012000)) < 1e-9);
    CHECK(tr.output(1021000, boresight).status == VisualPointingStatus::AttitudeUnavailable);  // attitude too old

    // Occlusion: frames without target. Holding 300 ms after the last accepted
    // frame ARRIVED (1.0 s), Lost after 3 s; the age is from its capture (0.9 s).
    std::uint64_t t = 1000000;
    for (std::uint64_t tc = 950000; tc <= 5000000; tc += 50000) {
        const std::uint64_t now = tc + 100000;
        feed(tr, w, t + 5000, now);
        t = now;
        CHECK(tr.on_observation(not_visible(tc), now) == VisualObservationEvent::NotVisible);
        const VisualPointing q = tr.output(now, boresight);
        const std::uint64_t age = now - 1000000;
        if (age <= 300000) {
            CHECK(q.state == VisualTrackState::Tracking && q.status == VisualPointingStatus::Ok);
        } else if (age <= 3000000) {
            CHECK(q.state == VisualTrackState::Holding && q.status == VisualPointingStatus::Ok);
            CHECK(angle_deg(q.target_body, w.ray(now)) < 1e-9);  // inertial pointing continues
            CHECK(q.target_age_us == now - 900000);
        } else {
            CHECK(q.state == VisualTrackState::Lost && q.status == VisualPointingStatus::TargetLost);
            CHECK(q.meta.validity == SampleValidity::Unavailable);
        }
    }
    CHECK(tr.diagnostics().losses == 1);
    // Re-acquisition after Lost needs the acquisition confirmations again.
    std::uint64_t now = t + 50000;
    feed(tr, w, t + 5000, now);
    t = now;
    CHECK(tr.on_observation(observation_of(now - 100000, w.ray(now - 100000)), now) ==
          VisualObservationEvent::Candidate);
    CHECK(tr.output(now, boresight).status == VisualPointingStatus::NoTarget);
    now = t + 50000;
    feed(tr, w, t + 5000, now);
    t = now;
    CHECK(tr.on_observation(observation_of(now - 100000, w.ray(now - 100000)), now) ==
          VisualObservationEvent::Confirmed);
    CHECK(tr.diagnostics().acquisitions == 2 && tr.state() == VisualTrackState::Tracking);

    // A single false detection 20 deg away is not used; the memory is unchanged.
    const Vector3 far_world = rotate(quaternion_from_rotation_vector({0.0, 0.0, 20.0 * kDeg}), w.target_world);
    auto step = [&](const Vector3& tw) {
        const std::uint64_t n = t + 50000;
        feed(tr, w, t + 5000, n);
        t = n;
        return tr.on_observation(observation_of(n - 100000, w.ray(n - 100000, tw)), n);
    };
    CHECK(step(far_world) == VisualObservationEvent::Candidate);
    p = tr.output(t, boresight);
    CHECK(p.status == VisualPointingStatus::Ok && angle_deg(p.target_body, w.ray(t)) < 1e-9);
    CHECK(step(w.target_world) == VisualObservationEvent::Accepted);
    // A real jump (poster moved 10 deg) is followed after three consistent frames.
    const Vector3 moved = rotate(quaternion_from_rotation_vector({0.0, 10.0 * kDeg, 0.0}), w.target_world);
    CHECK(step(moved) == VisualObservationEvent::Candidate);
    CHECK(step(moved) == VisualObservationEvent::Candidate);
    CHECK(angle_deg(tr.output(t, boresight).target_body, w.ray(t)) < 1e-9);  // still the old memory
    CHECK(step(moved) == VisualObservationEvent::Confirmed);
    CHECK(tr.diagnostics().retargets == 1);
    CHECK(angle_deg(tr.output(t, boresight).target_body, w.ray(t, moved)) < 1e-9);
    // Interrupted candidates do not accumulate.
    CHECK(step(w.target_world) == VisualObservationEvent::Candidate);
    CHECK(step(moved) == VisualObservationEvent::Accepted);
    CHECK(step(w.target_world) == VisualObservationEvent::Candidate);
    CHECK(step(w.target_world) == VisualObservationEvent::Candidate);
    CHECK(step(moved) == VisualObservationEvent::Accepted);
    CHECK(tr.diagnostics().retargets == 1);
    // Jump candidates separated by more than the visible timeout start again.
    CHECK(step(w.target_world) == VisualObservationEvent::Candidate);
    CHECK(step(w.target_world) == VisualObservationEvent::Candidate);
    for (int k = 0; k < 7; ++k) {  // 350 ms without a target
        const std::uint64_t n = t + 50000;
        feed(tr, w, t + 5000, n);
        t = n;
        CHECK(tr.on_observation(not_visible(n - 100000), n) == VisualObservationEvent::NotVisible);
    }
    CHECK(step(w.target_world) == VisualObservationEvent::Candidate);  // 1, not 3
    CHECK(step(w.target_world) == VisualObservationEvent::Candidate);
    CHECK(step(w.target_world) == VisualObservationEvent::Confirmed);
    CHECK(tr.diagnostics().retargets == 2);
    CHECK(step(moved) == VisualObservationEvent::Candidate);
    CHECK(step(moved) == VisualObservationEvent::Candidate);
    CHECK(step(moved) == VisualObservationEvent::Confirmed);
    CHECK(tr.diagnostics().retargets == 3);

    // Refusals (each counted, none changes the memory).
    now = t;
    VisualObservation o = observation_of(now - 100000, w.ray(now - 100000));
    o.meta.clock_domain = ClockDomain::Monotonic;
    CHECK(tr.on_observation(o, now) == VisualObservationEvent::RejectedClock);
    o = observation_of(now - 100000, w.ray(now - 100000));
    o.meta.epoch = 1;
    CHECK(tr.on_observation(o, now) == VisualObservationEvent::RejectedClock);
    CHECK(tr.on_observation(observation_of(now + 1, w.ray(now)), now) == VisualObservationEvent::RejectedFuture);
    CHECK(tr.on_observation(observation_of(now - 500001, w.ray(now - 500001)), now) ==
          VisualObservationEvent::RejectedTooOld);
    CHECK(tr.on_observation(observation_of(now - 150000, w.ray(now - 150000)), now) ==
          VisualObservationEvent::RejectedOutOfOrder);  // older than the last processed frame
    CHECK(tr.on_observation(observation_of(now - 100000, w.ray(now - 100000)), now) ==
          VisualObservationEvent::RejectedOutOfOrder);  // the same frame again
    o = observation_of(now - 40000, w.ray(now - 40000));
    o.meta.source = DataSource::Hardware;
    CHECK(tr.on_observation(o, now) == VisualObservationEvent::RejectedSource);
    o = observation_of(now - 40000, w.ray(now - 40000));
    o.direction_body = {2.0, 0.0, 0.0};  // not a unit ray
    CHECK(tr.on_observation(o, now) == VisualObservationEvent::InvalidObservation);
    o = observation_of(now - 40000, w.ray(now - 40000));
    o.meta.validity = SampleValidity::Invalid;
    o.status = TargetStatus::InvalidFrame;
    CHECK(tr.on_observation(o, now) == VisualObservationEvent::InvalidObservation);
    const VisualTrackerDiagnostics& dg = tr.diagnostics();
    CHECK(dg.rejected_clock == 2 && dg.rejected_future == 1 && dg.rejected_too_old == 1 &&
          dg.rejected_out_of_order == 2 && dg.rejected_source == 1 && dg.invalid == 2);
    CHECK(angle_deg(tr.output(now, boresight).target_body, w.ray(now, moved)) < 1e-9);
    // An estimator correction (e.g. a magnetometer update) rotates the estimate
    // by 5 deg about world Z while the body does not move: the pointing is
    // unchanged; the world-frame outputs show the correction.
    const Quaternion jump = quaternion_from_rotation_vector({0.0, 0.0, 5.0 * kDeg});
    auto feed_jumped = [&](std::uint64_t from, std::uint64_t to) {
        for (std::uint64_t tt = from; tt <= to; tt += 5000) {
            CHECK(tr.on_attitude(estimate_of(tt, multiply(jump, w.q(tt)), w.omega)) == AttitudeInputEvent::Stored);
        }
    };
    feed_jumped(now + 5000, now + 50000);
    p = tr.output(now + 50000, boresight);
    CHECK(p.status == VisualPointingStatus::Ok && angle_deg(p.target_body, w.ray(now + 50000, moved)) < 1e-9);
    CHECK(std::fabs(rotation_angle_between(p.body_to_world, w.q(now + 50000)) - 5.0 * kDeg) < 1e-9);
    CHECK(angle_deg(p.target_world, rotate(jump, moved)) < 1e-9);
    // Estimates stop for 100 ms: the odometry restarts on the next estimate and
    // the memory is carried over through the (corrected) world frame.
    t = now + 150000;
    feed_jumped(t, t + 200000);
    t += 200000;
    CHECK(tr.diagnostics().odometry_restarts == 1);
    // A capture from before the restart cannot be used.
    CHECK(tr.on_observation(observation_of(now + 100000, w.ray(now + 100000)), t) ==
          VisualObservationEvent::RejectedNoAttitude);
    CHECK(tr.diagnostics().last_lookup_failure == AttitudeLookup::TooOld);
    p = tr.output(t, boresight);
    CHECK(p.status == VisualPointingStatus::Ok && p.state == VisualTrackState::Holding);
    CHECK(angle_deg(p.target_body, w.ray(t, moved)) < 1e-9);

    // Attitude inputs: Invalid -> output unavailable; Valid again -> back.
    CHECK(tr.on_attitude(estimate_of(t + 5000, w.q(t + 5000), w.omega, SampleValidity::Invalid)) ==
          AttitudeInputEvent::NotValid);
    CHECK(tr.output(t + 5000, boresight).status == VisualPointingStatus::AttitudeUnavailable);
    CHECK(tr.on_attitude(estimate_of(t + 10000, w.q(t + 10000), w.omega)) == AttitudeInputEvent::Stored);
    CHECK(tr.on_attitude(estimate_of(t + 10000, w.q(t + 10000), w.omega)) == AttitudeInputEvent::Ignored);
    Attitude3DEstimate bad = estimate_of(t + 15000, w.q(t + 15000), w.omega);
    bad.meta.source = DataSource::Hardware;
    CHECK(tr.on_attitude(bad) == AttitudeInputEvent::Rejected);
    CHECK(tr.output(t + 15000, boresight).status == VisualPointingStatus::AttitudeUnavailable);
    bad = estimate_of(t + 15000, w.q(t + 15000), w.omega);
    bad.meta.epoch = 3;
    CHECK(tr.on_attitude(bad) == AttitudeInputEvent::Rejected);
    CHECK(tr.on_attitude(estimate_of(t + 15000, Quaternion{2.0, 0.0, 0.0, 0.0}, w.omega)) ==
          AttitudeInputEvent::Rejected);  // not a unit quaternion
    CHECK(tr.on_attitude(estimate_of(t + 5000, w.q(t + 5000), w.omega)) ==
          AttitudeInputEvent::Rejected);  // older than the newest estimate
    CHECK(tr.on_attitude(estimate_of(t + 15000, w.q(t + 15000), w.omega)) == AttitudeInputEvent::Stored);
    // Unavailable attitude = estimator not running: reference reset.
    const std::uint32_t resets = tr.diagnostics().reference_resets;
    CHECK(tr.on_attitude(estimate_of(t + 20000, Quaternion{}, Vector3{}, SampleValidity::Unavailable)) ==
          AttitudeInputEvent::ReferenceReset);
    CHECK(tr.diagnostics().reference_resets == resets + 1);
    CHECK(tr.state() == VisualTrackState::NoTarget && tr.history().empty());
    feed(tr, w, t + 50000, t + 100000);  // 35 ms after the last Valid estimate
    // After a reference reset the odometry starts afresh (not counted as a restart).
    CHECK(tr.diagnostics().odometry_restarts == 1);
    CHECK(tr.output(t + 100000, boresight).status == VisualPointingStatus::NoTarget);
    // A reset with only a history (no target) is counted; with nothing to drop it is not.
    CHECK(tr.on_attitude(estimate_of(t + 105000, Quaternion{}, Vector3{}, SampleValidity::Unavailable)) ==
          AttitudeInputEvent::ReferenceReset);
    CHECK(tr.diagnostics().reference_resets == resets + 2);
    CHECK(tr.on_attitude(estimate_of(t + 110000, Quaternion{}, Vector3{}, SampleValidity::Unavailable)) ==
          AttitudeInputEvent::ReferenceReset);
    CHECK(tr.diagnostics().reference_resets == resets + 2);
    feed(tr, w, t + 115000, t + 200000);
    // Reference: zero ray is invalid input.
    CHECK(tr.output(t + 200000, Vector3{}).status == VisualPointingStatus::InvalidInput);
}

void test_tracker_candidate_expiry_gain_and_config() {
    const ExactWorld w;
    VisualTrackerConfig cfg;
    cfg.clock_domain = kDomain;
    {
        VisualTargetTracker<> tr(cfg);
        // The history holds 128 estimates (0.64 s at 200 Hz): feed as time goes.
        feed(tr, w, 0, 1100000);
        CHECK(tr.on_observation(observation_of(1000000, w.ray(1000000)), 1100000) ==
              VisualObservationEvent::Candidate);
        // No confirmation within the visible timeout: back to NoTarget.
        // (counted from the candidate's arrival at 1.1 s)
        feed(tr, w, 1105000, 1405000);
        CHECK(tr.output(1100000 + 300000, {1, 0, 0}).state == VisualTrackState::Acquiring);
        CHECK(tr.output(1100000 + 300001, {1, 0, 0}).state == VisualTrackState::NoTarget);
        // A late second frame starts a new candidate rather than confirming the old one.
        feed(tr, w, 1410000, 1500000);
        CHECK(tr.on_observation(observation_of(1400000, w.ray(1400000)), 1500000) ==
              VisualObservationEvent::Candidate);
        feed(tr, w, 1505000, 1550000);
        CHECK(tr.on_observation(observation_of(1450000, w.ray(1450000)), 1550000) ==
              VisualObservationEvent::Confirmed);
        // A capture older than the stored history is refused (TooOld).
        feed(tr, w, 1555000, 2300000);
        CHECK(tr.on_observation(observation_of(1600000, w.ray(1600000)), 2000000) ==
              VisualObservationEvent::RejectedNoAttitude);
        CHECK(tr.diagnostics().last_lookup_failure == AttitudeLookup::TooOld);
    }
    {
        // A long camera latency (400 ms, longer than the visible timeout) does
        // not prevent acquisition or tracking: the states follow frame arrivals.
        VisualTargetTracker<> tr(cfg);
        std::uint64_t fed = 0;
        feed(tr, w, 0, 1000000);
        fed = 1000000;
        for (std::uint64_t tc = 650000; tc <= 1600000; tc += 50000) {
            const std::uint64_t arrival = tc + 400000;
            feed(tr, w, fed + 5000, arrival);
            fed = arrival;
            const VisualObservationEvent ev = tr.on_observation(observation_of(tc, w.ray(tc)), arrival);
            if (tc == 650000) {
                CHECK(ev == VisualObservationEvent::Candidate);
            } else if (tc == 700000) {
                CHECK(ev == VisualObservationEvent::Confirmed);
            } else {
                CHECK(ev == VisualObservationEvent::Accepted);
            }
            const VisualPointing p = tr.output(arrival + 10000, {1, 0, 0});  // 10 ms after the newest estimate
            if (tc >= 700000) {
                CHECK(p.status == VisualPointingStatus::Ok && p.state == VisualTrackState::Tracking);
                CHECK(p.target_age_us == 410000);
                CHECK(angle_deg(p.target_body, w.ray(p.meta.timestamp_us)) < 1e-9);
            }
        }
        CHECK(tr.diagnostics().last_latency_us == 400000 && tr.diagnostics().losses == 0);
    }
    {
        // A pending candidate is carried over an odometry restart too.
        VisualTargetTracker<> tr(cfg);
        const Quaternion jump = quaternion_from_rotation_vector({0.0, 0.0, 8.0 * kDeg});
        feed(tr, w, 0, 1000000);
        for (std::uint64_t t = 1005000; t <= 1100000; t += 5000) {  // a correction jump
            CHECK(tr.on_attitude(estimate_of(t, multiply(jump, w.q(t)), w.omega)) == AttitudeInputEvent::Stored);
        }
        CHECK(tr.on_observation(observation_of(1050000, w.ray(1050000)), 1100000) ==
              VisualObservationEvent::Candidate);
        for (std::uint64_t t = 1200000; t <= 1300000; t += 5000) {  // after a 100 ms gap
            CHECK(tr.on_attitude(estimate_of(t, multiply(jump, w.q(t)), w.omega)) == AttitudeInputEvent::Stored);
        }
        CHECK(tr.diagnostics().odometry_restarts == 1);
        CHECK(tr.on_observation(observation_of(1250000, w.ray(1250000)), 1300000) ==
              VisualObservationEvent::Confirmed);
        CHECK(angle_deg(tr.output(1300000, {1, 0, 0}).target_body, w.ray(1300000)) < 1e-9);
    }
    {
        // Acquisition candidates must agree with each other.
        VisualTargetTracker<> tr(cfg);
        const Vector3 other = rotate(quaternion_from_rotation_vector({0.0, 0.0, 20.0 * kDeg}), w.target_world);
        feed(tr, w, 0, 1100000);
        CHECK(tr.on_observation(observation_of(1000000, w.ray(1000000)), 1100000) ==
              VisualObservationEvent::Candidate);
        feed(tr, w, 1105000, 1150000);
        CHECK(tr.on_observation(observation_of(1050000, w.ray(1050000, other)), 1150000) ==
              VisualObservationEvent::Candidate);
        feed(tr, w, 1155000, 1200000);
        CHECK(tr.on_observation(observation_of(1100000, w.ray(1100000, other)), 1200000) ==
              VisualObservationEvent::Confirmed);
        CHECK(angle_deg(tr.output(1200000, {1, 0, 0}).target_world, other) < 1e-9);
    }
    {
        // Smoothing: with gain 0.5 the memory moves half way (small angles).
        VisualTrackerConfig g = cfg;
        g.memory_gain = 0.5;
        g.acquire_confirmations = 1;
        VisualTargetTracker<> tr(g);
        feed(tr, w, 0, 1100000);
        CHECK(tr.on_observation(observation_of(1000000, w.ray(1000000)), 1100000) ==
              VisualObservationEvent::Confirmed);
        feed(tr, w, 1105000, 1150000);
        const Vector3 shifted = rotate(quaternion_from_rotation_vector({0.0, 0.0, 2.0 * kDeg}), w.target_world);
        CHECK(tr.on_observation(observation_of(1050000, w.ray(1050000, shifted)), 1150000) ==
              VisualObservationEvent::Accepted);
        const VisualPointing p = tr.output(1150000, {1, 0, 0});
        const double full = angle_deg(w.target_world, shifted);
        CHECK(full > 1.9 && full < 2.0);
        CHECK(std::fabs(angle_deg(p.target_world, w.target_world) - full / 2.0) < 1e-9);
        CHECK(std::fabs(angle_deg(p.target_world, shifted) - full / 2.0) < 1e-9);
        // reset(): back to the constructed state.
        tr.reset();
        CHECK(tr.state() == VisualTrackState::NoTarget && tr.history().empty());
        CHECK(tr.diagnostics().accepted == 0 && tr.diagnostics().frames == 0);
        CHECK(tr.output(1150000, {1, 0, 0}).status == VisualPointingStatus::AttitudeUnavailable);
        feed(tr, w, 1155000, 1250000);
        // The frame order restarts too (not OutOfOrder; refused only for lack of attitude).
        CHECK(tr.on_observation(observation_of(1040000, w.ray(1040000)), 1250000) ==
              VisualObservationEvent::RejectedNoAttitude);
        CHECK(tr.on_observation(observation_of(1200000, w.ray(1200000)), 1250000) ==
              VisualObservationEvent::Confirmed);  // acquire_confirmations = 1 here
    }
    VisualTrackerConfig bad = cfg;
    bad.hold_timeout_us = bad.visible_timeout_us - 1;
    CHECK(!visual_tracker_config_ok(bad));
    bad = cfg;
    bad.association_gate_rad = 0.0;
    CHECK(!visual_tracker_config_ok(bad));
    bad = cfg;
    bad.memory_gain = 1.5;
    CHECK(!visual_tracker_config_ok(bad));
    bad = cfg;
    bad.jump_confirmations = 0;
    CHECK(!visual_tracker_config_ok(bad));
    bad = cfg;
    bad.history.max_interpolation_gap_us = 0;
    CHECK(!visual_tracker_config_ok(bad));
    VisualTargetTracker<> tr(bad);
    CHECK(!tr.configured());
    CHECK(tr.on_attitude(estimate_of(0, Quaternion::identity(), {})) == AttitudeInputEvent::Rejected);
    CHECK(tr.on_observation(observation_of(0, {1, 0, 0}), 0) == VisualObservationEvent::RejectedConfig);
    CHECK(tr.output(0, {1, 0, 0}).status == VisualPointingStatus::InvalidInput);
}

// ---------------------------------------------------------------------------
// Closed chain in simulation (support/visual_scenario.hpp)
// ---------------------------------------------------------------------------

using ScenarioConfig = sensing_support::VisualScenarioConfig;
using ScenarioResult = sensing_support::VisualScenarioResult;

ScenarioResult run_scenario(const ScenarioConfig& c) {
    const ScenarioResult r = sensing_support::run_visual_scenario(c);
    CHECK(r.harness_ok);
    return r;
}

void print(const char* name, const ScenarioResult& r) {
    std::printf(
        "%s: valid %u/%u, err max %.3f rms %.3f deg, naive max %.2f deg, frames %u detected %u, holding %u lost %u, "
        "acq %u retarget %u candidates %u losses %u, latency max %.0f ms\n",
        name, r.valid, r.outputs, r.max_err_deg, r.rms_err_deg, r.max_naive_err_deg, r.frames, r.detected, r.holding,
        r.lost, r.diag.acquisitions, r.diag.retargets, r.diag.candidates, r.diag.losses,
        static_cast<double>(r.diag.max_latency_us) * 1e-3);
    if (r.first_lost_us > 0) {
        std::printf("    first Lost output at %.3f s, first Valid output after it at %.3f s\n",
                    static_cast<double>(r.first_lost_us) * 1e-6, static_cast<double>(r.reacquired_us) * 1e-6);
    }
}

// Initial yaw 30 deg away from the target (Test 1 geometry), slewed to the
// centre, then a fast 20 deg nudge and its recovery (Test 3 geometry), a pitch
// nudge and a roll about the line of sight. The motions are SCRIPTED (no
// controller): this checks the pointing information, not pointing control.
PiecewiseRotation dynamic_trajectory() {
    PiecewiseRotation tr(quaternion_from_rotation_vector({0.0, 0.0, -30.0 * kDeg}));
    tr.rest(16.0);
    tr.slew({0, 0, 1}, 30.0 * kDeg, 40.0 * kDeg, 80.0 * kDeg);
    tr.rest(2.0);
    tr.slew({0, 0, 1}, 20.0 * kDeg, 100.0 * kDeg, 600.0 * kDeg);  // nudge
    tr.slew({0, 0, 1}, -20.0 * kDeg, 30.0 * kDeg, 60.0 * kDeg);   // recovery
    tr.rest(1.0);
    tr.slew({0, 1, 0}, 15.0 * kDeg, 100.0 * kDeg, 600.0 * kDeg);
    tr.slew({0, 1, 0}, -15.0 * kDeg, 30.0 * kDeg, 60.0 * kDeg);
    tr.rest(1.0);
    tr.slew({1, 0, 0}, 30.0 * kDeg, 60.0 * kDeg, 120.0 * kDeg);  // roll about the boresight
    tr.rest(2.0);
    return tr;
}

void test_scenario_dynamic() {
    ScenarioConfig c;
    c.trajectory = dynamic_trajectory();
    const ScenarioResult r = run_scenario(c);
    print("S8-A acquisition geometry, nudges, roll", r);
    CHECK(r.consistent);
    CHECK(r.diag.acquisitions == 1 && r.diag.retargets == 0 && r.diag.losses == 0);
    CHECK(r.valid == r.outputs);  // confirmed before the evaluation window and never lost
    CHECK(r.detected >= r.frames * 98 / 100);
    CHECK(r.max_err_deg < 0.5);       // latency-compensated pointing information
    CHECK(r.max_naive_err_deg > 5.0);  // the raw, late camera ray during the nudge
    CHECK(r.diag.max_latency_us == 100000);
}

void test_scenario_occlusion_short() {
    // Camera covered for 2 s (Test 5) while the cube slowly turns 10 deg.
    ScenarioConfig c;
    c.trajectory = PiecewiseRotation(quaternion_from_rotation_vector({0.0, 0.0, 5.0 * kDeg}));
    c.trajectory.rest(18.0).slew({0, 0, 1}, -10.0 * kDeg, 10.0 * kDeg, 20.0 * kDeg).rest(4.0);
    c.cover_from_us = 18000000;
    c.cover_to_us = 20000000;
    const ScenarioResult r = run_scenario(c);
    print("S8-B 2 s occlusion while turning", r);
    CHECK(r.consistent);
    CHECK(r.valid == r.outputs && r.lost == 0 && r.diag.losses == 0);  // held through the occlusion
    CHECK(r.holding > 0);
    CHECK(r.max_err_while_covered_deg < 0.5);
    CHECK(r.max_err_deg < 0.5);
    CHECK(r.diag.retargets == 0 && r.diag.acquisitions == 1);
}

void test_scenario_occlusion_long() {
    // Covered for 4 s: Lost after 3 s (no output), re-acquired after uncovering.
    ScenarioConfig c;
    c.trajectory = PiecewiseRotation(quaternion_from_rotation_vector({0.0, 0.0, 5.0 * kDeg}));
    c.trajectory.rest(26.0);
    c.cover_from_us = 18000000;
    c.cover_to_us = 22000000;
    const ScenarioResult r = run_scenario(c);
    print("S8-C 4 s occlusion", r);
    CHECK(r.consistent);
    CHECK(r.diag.losses == 1 && r.diag.acquisitions == 2 && r.lost > 0);
    // Last accepted frame captured 17.95 s, arrived 18.05 s: Lost 3 s after its
    // arrival, at the next estimate after 21.05 s.
    CHECK(r.first_lost_us > 21050000 && r.first_lost_us < 21100000);
    // First uncovered capture 22.00 s (delivered 22.10 s) is a candidate; the
    // next one (22.05 s, delivered 22.15 s) confirms it.
    CHECK(r.reacquired_us >= 22150000 && r.reacquired_us <= 22300000);
    CHECK(r.max_err_deg < 0.5);
}

void test_scenario_moving_target() {
    // Test 4 geometry: the poster moves at 3 deg/s about world +Z for 10 s; the
    // cube does not move. The output follows; its error is the target motion
    // during the latency (no target-rate prediction in this draft).
    ScenarioConfig c;
    c.trajectory = PiecewiseRotation(Quaternion::identity());
    c.trajectory.rest(30.0);
    c.target_yaw_rate_rad_s = 3.0 * kDeg;
    c.target_yaw_start_s = 18.0;
    c.target_yaw_stop_s = 28.0;
    const ScenarioResult r = run_scenario(c);
    print("S8-D target moving 3 deg/s", r);
    CHECK(r.consistent);
    CHECK(r.valid == r.outputs && r.diag.retargets == 0 && r.diag.losses == 0);
    // 3 deg/s x (0.10 s latency + up to 0.05 s frame spacing) = 0.45 deg, plus noise.
    CHECK(r.max_err_deg < 0.65);
    CHECK(r.max_err_deg > 0.3);  // the lag is real and visible
}

void test_scenario_reproducible() {
    ScenarioConfig c;
    c.trajectory = PiecewiseRotation(quaternion_from_rotation_vector({0.0, 0.0, 5.0 * kDeg}));
    c.trajectory.rest(18.0);
    const ScenarioResult a = run_scenario(c);
    const ScenarioResult b = run_scenario(c);
    CHECK(a.max_err_deg == b.max_err_deg && a.rms_err_deg == b.rms_err_deg && a.valid == b.valid &&
          a.detected == b.detected);
}

}  // namespace

int main() {
    test_history_interpolation();
    test_history_bounds_and_refusals();
    test_pointing_geometry();
    test_tracker_states();
    test_tracker_candidate_expiry_gain_and_config();
    test_scenario_dynamic();
    test_scenario_occlusion_short();
    test_scenario_occlusion_long();
    test_scenario_moving_target();
    test_scenario_reproducible();
    return finish("sensing.visual_inertial");
}
