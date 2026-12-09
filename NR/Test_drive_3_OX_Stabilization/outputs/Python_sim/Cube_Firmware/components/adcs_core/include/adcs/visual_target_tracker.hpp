#pragma once

// Visual/inertial coordination (S8, Sensing-owned). DRAFT INTERFACE FOR C9:
// the strategy and defaults below are a proposal to be agreed with Control.
//
// Strategy (target memory in a gyro "odometry" frame; no second feedback path
// into the estimator):
//   0. The tracker integrates the estimator's bias-corrected body rate into its
//      own smooth attitude q_O ("odometry": body motion only). The estimator's
//      corrections (accelerometer/magnetometer updates, heading drift) are kept
//      apart in the correction q_WO = q_WB * q_O^-1.
//   1. Every accepted camera observation is a unit ray to the dot in body axes
//      at the frame's CAPTURE instant t_c. With q_O(t_c) from the history
//      (latency compensation) it becomes  d_O = q_O(t_c) * ray_B(t_c).
//   2. The tracker remembers d_O (the target is fixed or moves slowly, whatever
//      the cube does).
//   3. At each control instant t:  target_B(t) = q_O(t)^-1 * d_O,
//      so the pointing error is available at the estimator rate, without the
//      camera latency, and continues through short occlusions.
// Only the gyro-measured body motion between t_c and t enters the pointing;
// estimator corrections and heading/tilt errors never do (a magnetometer
// disturbance, for example, cannot move the pointing). World-frame outputs
// (target_world, body_to_world) use the newest correction. If the estimates
// stop for longer than history.max_interpolation_gap_us, the odometry restarts
// on the next estimate and the memory is carried over through the estimator's
// world frame. The estimator is not corrected by the camera
// (AttitudeEstimator::update_direction exists for a later, agreed aiding mode).
//
// A single point fixes two angular degrees of freedom: rotation about the line
// of sight is not observed. The error rotation reported here has no component
// about the line of sight; roll is a C9 policy (two helpers are provided below).
//
// States (timeouts count from the ARRIVAL, i.e. processing instant, of the last
// accepted frame, so they do not depend on the camera latency; the reported
// target_age_us counts from its capture instant):
//   NoTarget   nothing confirmed yet, or the attitude reference was reset
//   Acquiring  a candidate was seen, waiting for confirmations
//   Tracking   confirmed and a frame accepted within visible_timeout_us
//   Holding    confirmed, no frame accepted for more than visible_timeout_us but
//              at most hold_timeout_us: the memory and the gyro motion are used
//   Lost       no frame accepted for more than hold_timeout_us: no output
// The output is Valid only in Tracking and Holding. A missing target is never a
// zero error. An attitude estimate that is Unavailable (the estimator is not
// Running) is a reference break: its world frame may be redefined when it
// restarts, so the memory is dropped.
//
// Storage: about 40 x N bytes plus ~0.3 kB; keep the object static, not on a
// small task stack. No heap, no clocks: "now" is always passed in.

#include <cmath>
#include <cstddef>
#include <cstdint>

#include "adcs/attitude_history.hpp"
#include "adcs/data_types.hpp"
#include "adcs/rotation_math.hpp"
#include "adcs/sample_validation.hpp"
#include "adcs/visual_observation.hpp"

namespace adcs {

struct VisualTrackerConfig {
    // Inputs (attitude estimates and observations) must carry this domain/epoch.
    ClockDomain clock_domain = ClockDomain::Monotonic;
    std::uint32_t epoch = 0;
    AttitudeHistoryConfig history;
    // Frames processed later than this after capture are not used. Keep it
    // within the history span (HistoryN x estimator period: 0.64 s for 128
    // entries at 200 Hz), otherwise late frames are refused as TooOld anyway.
    std::uint64_t max_observation_age_us = 500000;
    // Tracking -> Holding: a few missed frames (from the last accepted arrival).
    std::uint64_t visible_timeout_us = 300000;
    // Holding -> Lost: longer than the 2 s occlusion test.
    std::uint64_t hold_timeout_us = 3000000;
    // An observation further than this from the memory (or from the candidate)
    // is not associated with it.
    double association_gate_rad = 5.0 * kPi / 180.0;
    // Consecutive consistent observations needed to confirm a first target (or
    // one after Lost), and to move to a new direction while tracking (a false
    // detection or a moved poster).
    std::uint32_t acquire_confirmations = 2;
    std::uint32_t jump_confirmations = 3;
    // 1: the newest observation replaces the memory; < 1: exponential smoothing
    // of the direction (less noise, more lag for a moving target).
    double memory_gain = 1.0;
};

[[nodiscard]] inline bool visual_tracker_config_ok(const VisualTrackerConfig& c) noexcept {
    return is_declared(c.clock_domain) && attitude_history_config_ok(c.history) && c.max_observation_age_us > 0 &&
           c.visible_timeout_us > 0 && c.hold_timeout_us >= c.visible_timeout_us &&
           std::isfinite(c.association_gate_rad) && c.association_gate_rad > 0.0 && c.association_gate_rad < kPi &&
           c.acquire_confirmations >= 1 && c.jump_confirmations >= 1 && std::isfinite(c.memory_gain) &&
           c.memory_gain > 0.0 && c.memory_gain <= 1.0;
}

enum class VisualTrackState : std::uint8_t { NoTarget, Acquiring, Tracking, Holding, Lost };

enum class VisualObservationEvent : std::uint8_t {
    Accepted,            // associated with the memory; memory updated
    Confirmed,           // a candidate reached its confirmations: new memory (acquisition or retarget)
    Candidate,           // not associated; kept as a candidate (counted towards confirmation)
    NotVisible,          // no target in the frame (Unavailable observation)
    InvalidObservation,  // invalid frame or representation
    RejectedClock,       // clock domain / epoch mismatch
    RejectedFuture,      // capture instant after "now"
    RejectedTooOld,      // older than max_observation_age_us
    RejectedOutOfOrder,  // capture instant not after the previous frame's
    RejectedSource,      // data source differs from the attitude stream's
    RejectedNoAttitude,  // no attitude at the capture instant (see AttitudeLookup)
    RejectedConfig       // invalid tracker configuration
};

enum class AttitudeInputEvent : std::uint8_t {
    Stored,
    Ignored,          // duplicate timestamp (the same estimate again)
    NotValid,         // Invalid estimate: not stored, output unavailable until a Valid one
    ReferenceReset,   // Unavailable estimate: history and target memory dropped
    Rejected          // clock domain / epoch / source mismatch, bad representation, out of order
};

enum class VisualPointingStatus : std::uint8_t {
    Ok,
    InvalidInput,         // invalid configuration or reference ray
    AttitudeUnavailable,  // no usable attitude at "now" (invalid, stale, gap, reset)
    NoTarget,             // NoTarget or Acquiring
    TargetLost            // Lost
};

// Pointing information at a control instant. Angles follow VisualObservation:
//   azimuth_error_rad   = azimuth(target) - azimuth(reference), wrapped; positive: target toward body +Y
//   elevation_error_rad = elevation(target) - elevation(reference); positive: target toward body +Z
//   error_rotation_body = the minimal body rotation (rad, body axes) that brings
//                         the reference ray onto the target ray; perpendicular to
//                         both (no line-of-sight component). A positive azimuth
//                         error gives a positive Z component.
// Meaningful only when meta.validity == Valid (status Ok).
struct VisualPointing {
    SampleMeta meta;  // timestamp = the control instant ("now")
    VisualPointingStatus status = VisualPointingStatus::InvalidInput;
    VisualTrackState state = VisualTrackState::NoTarget;
    Vector3 target_world;         // remembered direction in the estimator world frame (newest correction)
    Vector3 target_body;          // target ray in body axes at "now"
    Vector3 reference_body;       // the reference ray used (unit)
    double azimuth_error_rad = 0.0;
    double elevation_error_rad = 0.0;
    double angle_to_reference_rad = 0.0;
    Vector3 error_rotation_body;
    Quaternion body_to_world;     // estimator attitude at "now" (odometry propagated, newest correction)
    std::uint64_t target_age_us = 0;  // now - capture instant of the last accepted observation
};

struct VisualTrackerDiagnostics {
    std::uint32_t frames = 0;  // observations offered
    std::uint32_t accepted = 0;
    std::uint32_t candidates = 0;
    std::uint32_t acquisitions = 0;  // NoTarget/Lost -> Tracking
    std::uint32_t retargets = 0;     // Tracking/Holding -> new direction
    std::uint32_t not_visible = 0;
    std::uint32_t invalid = 0;
    std::uint32_t rejected_clock = 0;
    std::uint32_t rejected_future = 0;
    std::uint32_t rejected_too_old = 0;
    std::uint32_t rejected_out_of_order = 0;
    std::uint32_t rejected_source = 0;
    std::uint32_t rejected_no_attitude = 0;
    AttitudeLookup last_lookup_failure = AttitudeLookup::Empty;
    std::uint32_t losses = 0;           // Tracking/Holding -> Lost
    std::uint32_t reference_resets = 0;
    std::uint32_t odometry_restarts = 0;  // estimates resumed after a gap: memory carried over
    std::uint32_t attitude_rejected = 0;
    // Capture -> processing delay of accepted/confirmed observations.
    std::uint64_t last_latency_us = 0;
    std::uint64_t max_latency_us = 0;
    std::uint64_t latency_sum_us = 0;
    std::uint32_t latency_count = 0;
};

// Minimal rotation (body axes, rad) that brings `from` onto `to` (both unit).
// For opposite rays the axis is a fixed perpendicular of `from`.
[[nodiscard]] inline Vector3 pointing_error_rotation(const Vector3& from, const Vector3& to) noexcept {
    const Vector3 c = cross(from, to);
    const double s = norm(c);
    const double angle = std::atan2(s, dot(from, to));
    Vector3 axis;
    if (!try_normalize(c, axis, 1e-12)) {
        if (angle < 1.0) {
            return {};  // parallel: no rotation
        }
        // Opposite: any perpendicular works; take the one with the basis axis
        // least aligned with `from` so the choice is deterministic.
        const double ax = std::fabs(from.x);
        const double ay = std::fabs(from.y);
        const double az = std::fabs(from.z);
        const Vector3 e = (ax <= ay && ax <= az) ? Vector3{1.0, 0.0, 0.0}
                          : (ay <= az)           ? Vector3{0.0, 1.0, 0.0}
                                                 : Vector3{0.0, 0.0, 1.0};
        if (!try_normalize(cross(from, e), axis)) {
            return {};
        }
    }
    return scale(axis, angle);
}

// Roll policy A ("minimal"): the attitude reached by the minimal rotation; the
// rotation about the line of sight is left as it is (e.g. damped by C9).
[[nodiscard]] inline Quaternion pointing_attitude_minimal(const Quaternion& body_to_world,
                                                          const Vector3& error_rotation_body) noexcept {
    Quaternion q = multiply(body_to_world, quaternion_from_rotation_vector(error_rotation_body));
    Quaternion n;
    return try_normalize(q, n) ? n : q;
}

// Roll policy B ("level", an inertial roll reference): the attitude that puts
// `reference_body` on `target_world` and keeps `up_body` as close as possible to
// `up_world` (TRIAD). False (out unchanged) when either pair is nearly parallel
// (sine below min_sine): the roll is then undefined.
[[nodiscard]] inline bool pointing_attitude_level(const Vector3& target_world, const Vector3& reference_body,
                                                  const Vector3& up_world, const Vector3& up_body, Quaternion& out,
                                                  double min_sine = 1e-3) noexcept {
    Vector3 w1;
    Vector3 b1;
    Vector3 w2;
    Vector3 b2;
    if (!try_normalize(target_world, w1) || !try_normalize(reference_body, b1)) {
        return false;
    }
    const Vector3 cw = cross(w1, up_world);
    const Vector3 cb = cross(b1, up_body);
    Vector3 uw;
    Vector3 ub;
    if (!try_normalize(up_world, uw) || !try_normalize(up_body, ub) || norm(cross(w1, uw)) < min_sine ||
        norm(cross(b1, ub)) < min_sine || !try_normalize(cw, w2) || !try_normalize(cb, b2)) {
        return false;
    }
    const Vector3 w3 = cross(w1, w2);
    const Vector3 b3 = cross(b1, b2);
    // R_WB = [w1 w2 w3] [b1 b2 b3]^T
    Matrix3 r;
    const Vector3 w[3] = {w1, w2, w3};
    const Vector3 b[3] = {b1, b2, b3};
    for (std::size_t i = 0; i < 3; ++i) {
        for (std::size_t j = 0; j < 3; ++j) {
            double s = 0.0;
            for (std::size_t k = 0; k < 3; ++k) {
                s += component(w[k], static_cast<int>(i)) * component(b[k], static_cast<int>(j));
            }
            r.m[i][j] = s;
        }
    }
    Quaternion q;
    if (!try_quaternion_from_rotation_matrix(r, q)) {
        return false;
    }
    out = q;
    return true;
}

template <std::size_t HistoryN = 128>
class VisualTargetTracker {
public:
    explicit VisualTargetTracker(const VisualTrackerConfig& config) noexcept
        : cfg_(config), config_ok_(visual_tracker_config_ok(config)), history_(config.history) {}

    // Back to the constructed state (same configuration). A new clock epoch
    // needs a new configuration, i.e. a new tracker.
    void reset() noexcept {
        history_.clear();
        drop_target(VisualTrackState::NoTarget);
        ever_confirmed_ = false;
        attitude_ok_ = false;
        has_source_ = false;
        has_odometry_ = false;
        correction_ = Quaternion::identity();
        has_last_capture_ = false;
        diag_ = {};
    }

    // Every estimator output (in time order). See the header for the meaning
    // of Unavailable / Invalid.
    AttitudeInputEvent on_attitude(const Attitude3DEstimate& e) noexcept {
        if (!config_ok_ || !is_declared(e.meta.clock_domain) || e.meta.clock_domain != cfg_.clock_domain ||
            e.meta.epoch != cfg_.epoch) {
            ++diag_.attitude_rejected;
            return AttitudeInputEvent::Rejected;
        }
        switch (e.meta.validity) {
            case SampleValidity::Unavailable:
                attitude_ok_ = false;
                if (!history_.empty() || has_memory() || state_ == VisualTrackState::Acquiring) {
                    ++diag_.reference_resets;
                }
                history_.clear();
                has_odometry_ = false;
                correction_ = Quaternion::identity();
                drop_target(VisualTrackState::NoTarget);
                ever_confirmed_ = false;
                return AttitudeInputEvent::ReferenceReset;
            case SampleValidity::Valid:
                break;
            case SampleValidity::Invalid:
            default:
                attitude_ok_ = false;
                return AttitudeInputEvent::NotValid;
        }
        if (!is_declared(e.meta.source) || (has_source_ && e.meta.source != source_) ||
            !is_unit_quaternion(e.body_to_world) || !is_finite(e.body_rate_rad_s)) {
            ++diag_.attitude_rejected;
            attitude_ok_ = false;
            return AttitudeInputEvent::Rejected;
        }
        const std::uint64_t t = e.meta.timestamp_us;
        if (has_odometry_ && t == odo_t_us_) {
            return AttitudeInputEvent::Ignored;  // the same estimate again
        }
        if (has_odometry_ && t < odo_t_us_) {
            ++diag_.attitude_rejected;
            attitude_ok_ = false;
            return AttitudeInputEvent::Rejected;
        }
        Quaternion q_odo;
        if (has_odometry_ && t - odo_t_us_ <= cfg_.history.max_interpolation_gap_us) {
            // Body motion only: the bias-corrected rate, trapezoidal step.
            const double dt = static_cast<double>(t - odo_t_us_) * 1e-6;
            q_odo = unit(multiply(odo_q_, quaternion_from_rotation_vector(
                                              scale(add(odo_rate_, e.body_rate_rad_s), 0.5 * dt))));
        } else {
            // First estimate, or estimates resumed after a gap: restart the
            // odometry on the estimate and carry the memory over through the
            // estimator's world frame (the old odometry history is unusable).
            if (has_odometry_) {
                ++diag_.odometry_restarts;
                memory_ = rotate(correction_, memory_);
                candidate_ = rotate(correction_, candidate_);
            }
            history_.clear();
            q_odo = e.body_to_world;
        }
        if (history_.push(t, q_odo, e.body_rate_rad_s) != HistoryPush::Stored) {
            ++diag_.attitude_rejected;  // not expected: t is newer and q_odo is unit
            attitude_ok_ = false;
            return AttitudeInputEvent::Rejected;
        }
        odo_q_ = q_odo;
        odo_t_us_ = t;
        odo_rate_ = e.body_rate_rad_s;
        has_odometry_ = true;
        correction_ = unit(multiply(e.body_to_world, conjugate(q_odo)));
        source_ = e.meta.source;
        has_source_ = true;
        attitude_ok_ = true;
        return AttitudeInputEvent::Stored;
    }

    // Every processed camera frame (VisualObservation from observe_target),
    // with the processing instant `now_us` in the tracker's clock domain.
    VisualObservationEvent on_observation(const VisualObservation& obs, std::uint64_t now_us) noexcept {
        ++diag_.frames;
        if (!config_ok_) {
            return VisualObservationEvent::RejectedConfig;
        }
        advance_time(now_us);
        const TimeContext ctx{now_us, cfg_.clock_domain, cfg_.epoch, cfg_.max_observation_age_us};
        switch (check_visual_observation(obs, ctx)) {
            case DataCheck::Usable:
                break;
            case DataCheck::Unavailable:
                ++diag_.not_visible;
                return VisualObservationEvent::NotVisible;
            case DataCheck::ClockMismatch:
                ++diag_.rejected_clock;
                return VisualObservationEvent::RejectedClock;
            case DataCheck::FutureTimestamp:
                ++diag_.rejected_future;
                return VisualObservationEvent::RejectedFuture;
            case DataCheck::Stale:
                ++diag_.rejected_too_old;
                return VisualObservationEvent::RejectedTooOld;
            case DataCheck::InvalidData:
            default:
                ++diag_.invalid;
                return VisualObservationEvent::InvalidObservation;
        }
        const std::uint64_t t_c = obs.meta.timestamp_us;
        if (has_last_capture_ && t_c <= last_capture_us_) {
            ++diag_.rejected_out_of_order;
            return VisualObservationEvent::RejectedOutOfOrder;
        }
        if (has_source_ && obs.meta.source != source_) {
            ++diag_.rejected_source;
            return VisualObservationEvent::RejectedSource;
        }
        Quaternion q_c;
        const AttitudeLookup lk = history_.lookup(t_c, q_c);
        if (!lookup_ok(lk)) {
            ++diag_.rejected_no_attitude;
            diag_.last_lookup_failure = lk;
            return VisualObservationEvent::RejectedNoAttitude;
        }
        Vector3 d;
        if (!try_normalize(rotate(q_c, obs.direction_body), d)) {
            ++diag_.invalid;
            return VisualObservationEvent::InvalidObservation;
        }
        last_capture_us_ = t_c;
        has_last_capture_ = true;
        return associate(d, t_c, now_us);
    }

    // Pointing at the control instant `now_us` relative to `reference_body`
    // (the camera boresight, or the ray of a Ground Station pixel set-point).
    [[nodiscard]] VisualPointing output(std::uint64_t now_us, const Vector3& reference_body) noexcept {
        VisualPointing p;
        p.meta.timestamp_us = now_us;
        p.meta.clock_domain = cfg_.clock_domain;
        p.meta.epoch = cfg_.epoch;
        p.meta.source = has_source_ ? source_ : DataSource::Fixture;
        p.meta.validity = SampleValidity::Unavailable;
        if (config_ok_) {
            advance_time(now_us);
        }
        p.state = state_;
        Vector3 ref;
        if (!config_ok_ || !try_normalize(reference_body, ref)) {
            p.status = VisualPointingStatus::InvalidInput;
            p.meta.validity = SampleValidity::Invalid;
            return p;
        }
        p.reference_body = ref;
        Quaternion q;  // odometry attitude at "now"
        if (!attitude_ok_ || !lookup_ok(history_.lookup(now_us, q))) {
            p.status = VisualPointingStatus::AttitudeUnavailable;
            return p;
        }
        if (state_ == VisualTrackState::Lost) {
            p.status = VisualPointingStatus::TargetLost;
            return p;
        }
        if (state_ != VisualTrackState::Tracking && state_ != VisualTrackState::Holding) {
            p.status = VisualPointingStatus::NoTarget;
            return p;
        }
        Vector3 tb;
        if (!try_normalize(rotate_inverse(q, memory_), tb)) {
            p.status = VisualPointingStatus::AttitudeUnavailable;
            return p;
        }
        p.status = VisualPointingStatus::Ok;
        p.meta.validity = SampleValidity::Valid;
        p.body_to_world = unit(multiply(correction_, q));
        p.target_world = rotate(correction_, memory_);
        p.target_body = tb;
        p.azimuth_error_rad = wrap_angle(azimuth_of(tb) - azimuth_of(ref));
        p.elevation_error_rad = elevation_of(tb) - elevation_of(ref);
        p.angle_to_reference_rad = std::atan2(norm(cross(ref, tb)), dot(ref, tb));
        p.error_rotation_body = pointing_error_rotation(ref, tb);
        p.target_age_us = now_us > last_seen_capture_us_ ? now_us - last_seen_capture_us_ : 0;
        return p;
    }

    [[nodiscard]] VisualTrackState state() const noexcept { return state_; }
    [[nodiscard]] const VisualTrackerDiagnostics& diagnostics() const noexcept { return diag_; }
    [[nodiscard]] const VisualTrackerConfig& config() const noexcept { return cfg_; }
    [[nodiscard]] bool configured() const noexcept { return config_ok_; }
    [[nodiscard]] const AttitudeHistory<HistoryN>& history() const noexcept { return history_; }

private:
    [[nodiscard]] bool has_memory() const noexcept {
        return state_ == VisualTrackState::Tracking || state_ == VisualTrackState::Holding;
    }

    [[nodiscard]] static Quaternion unit(const Quaternion& q) noexcept {
        Quaternion n;
        return try_normalize(q, n) ? n : q;
    }

    void drop_target(VisualTrackState s) noexcept {
        state_ = s;
        memory_ = {};
        candidate_count_ = 0;
        candidate_ = {};
    }

    // Time-driven transitions (from arrival instants; saturating).
    void advance_time(std::uint64_t now_us) noexcept {
        if (has_memory()) {
            const std::uint64_t age = now_us > last_seen_arrival_us_ ? now_us - last_seen_arrival_us_ : 0;
            if (age > cfg_.hold_timeout_us) {
                state_ = VisualTrackState::Lost;
                memory_ = {};
                candidate_count_ = 0;
                ++diag_.losses;
            } else if (age > cfg_.visible_timeout_us) {
                state_ = VisualTrackState::Holding;
            } else {
                state_ = VisualTrackState::Tracking;
            }
        } else if (state_ == VisualTrackState::Acquiring) {
            const std::uint64_t age =
                now_us > candidate_last_arrival_us_ ? now_us - candidate_last_arrival_us_ : 0;
            if (age > cfg_.visible_timeout_us) {
                state_ = ever_confirmed_ ? VisualTrackState::Lost : VisualTrackState::NoTarget;
                candidate_count_ = 0;
            }
        }
    }

    [[nodiscard]] double angle_between(const Vector3& a, const Vector3& b) const noexcept {
        return std::atan2(norm(cross(a, b)), dot(a, b));
    }

    void record_latency(std::uint64_t t_c, std::uint64_t now_us) noexcept {
        const std::uint64_t lat = now_us > t_c ? now_us - t_c : 0;
        diag_.last_latency_us = lat;
        diag_.max_latency_us = lat > diag_.max_latency_us ? lat : diag_.max_latency_us;
        diag_.latency_sum_us += lat;
        ++diag_.latency_count;
    }

    VisualObservationEvent associate(const Vector3& d, std::uint64_t t_c, std::uint64_t now_us) noexcept {
        if (has_memory() && angle_between(d, memory_) <= cfg_.association_gate_rad) {
            Vector3 m;
            const Vector3 blend = add(scale(memory_, 1.0 - cfg_.memory_gain), scale(d, cfg_.memory_gain));
            memory_ = try_normalize(blend, m) ? m : d;
            last_seen_capture_us_ = t_c;
            last_seen_arrival_us_ = now_us;
            state_ = VisualTrackState::Tracking;
            candidate_count_ = 0;
            ++diag_.accepted;
            record_latency(t_c, now_us);
            return VisualObservationEvent::Accepted;
        }
        // Not associated: candidate for a first target, a re-acquisition or a jump.
        // Consecutive candidates: capture spacing within the visible timeout.
        const bool continues = candidate_count_ > 0 &&
                               t_c - candidate_last_capture_us_ <= cfg_.visible_timeout_us &&
                               angle_between(d, candidate_) <= cfg_.association_gate_rad;
        candidate_count_ = continues ? candidate_count_ + 1 : 1;
        candidate_ = d;
        candidate_last_capture_us_ = t_c;
        candidate_last_arrival_us_ = now_us;
        const bool tracking = has_memory();
        const std::uint32_t needed = tracking ? cfg_.jump_confirmations : cfg_.acquire_confirmations;
        if (candidate_count_ >= needed) {
            memory_ = d;
            last_seen_capture_us_ = t_c;
            last_seen_arrival_us_ = now_us;
            state_ = VisualTrackState::Tracking;
            ever_confirmed_ = true;
            candidate_count_ = 0;
            if (tracking) {
                ++diag_.retargets;
            } else {
                ++diag_.acquisitions;
            }
            record_latency(t_c, now_us);
            return VisualObservationEvent::Confirmed;
        }
        if (!tracking) {
            state_ = VisualTrackState::Acquiring;
        }
        ++diag_.candidates;
        return VisualObservationEvent::Candidate;
    }

    VisualTrackerConfig cfg_;
    bool config_ok_ = false;
    AttitudeHistory<HistoryN> history_;
    bool attitude_ok_ = false;
    bool has_source_ = false;
    DataSource source_ = DataSource::Fixture;
    // Odometry (body motion only) and the estimator correction q_WO.
    bool has_odometry_ = false;
    Quaternion odo_q_ = Quaternion::identity();
    std::uint64_t odo_t_us_ = 0;
    Vector3 odo_rate_{};
    Quaternion correction_ = Quaternion::identity();
    VisualTrackState state_ = VisualTrackState::NoTarget;
    bool ever_confirmed_ = false;
    Vector3 memory_{};  // odometry frame
    std::uint64_t last_seen_capture_us_ = 0;
    std::uint64_t last_seen_arrival_us_ = 0;
    Vector3 candidate_{};  // odometry frame
    std::uint32_t candidate_count_ = 0;
    std::uint64_t candidate_last_capture_us_ = 0;
    std::uint64_t candidate_last_arrival_us_ = 0;
    bool has_last_capture_ = false;
    std::uint64_t last_capture_us_ = 0;
    VisualTrackerDiagnostics diag_{};
};

}  // namespace adcs
