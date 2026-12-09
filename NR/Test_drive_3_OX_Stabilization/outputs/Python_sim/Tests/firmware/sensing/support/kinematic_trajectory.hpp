#pragma once

// HOST-ONLY test support: exact kinematic truth for sensor and estimator tests.
//
// The trajectory is a sequence of segments. In each segment the body rotates
// about one FIXED body axis with an angular rate that changes linearly in time:
//     omega(tau) = axis * (rate0 + accel * tau)
//     q(tau)     = q_start (x) exp(axis * (rate0 * tau + accel * tau^2 / 2))
// which is the exact solution of q_dot = 0.5 q (x) (0, omega) because the axis is
// fixed. No numerical integration is involved, so tests can compare an
// estimator with truth at any instant. Values are synthetic test inputs only.

#include <cmath>
#include <cstdint>
#include <vector>

#include "adcs/data_types.hpp"
#include "adcs/rotation_math.hpp"
#include "adcs/simulated_sensors.hpp"

namespace sensing_support {

struct RotationSegment {
    double duration_s = 0.0;
    adcs::Vector3 axis_body{0.0, 0.0, 1.0};  // unit
    double rate0_rad_s = 0.0;
    double accel_rad_s2 = 0.0;
};

class PiecewiseRotation {
public:
    explicit PiecewiseRotation(const adcs::Quaternion& q0 = adcs::Quaternion::identity()) : q0_(q0) {}

    PiecewiseRotation& add(const RotationSegment& s) {
        Entry e;
        e.segment = s;
        e.start_s = total_s_;
        e.start_q = end_attitude();
        entries_.push_back(e);
        total_s_ += s.duration_s;
        return *this;
    }

    PiecewiseRotation& rest(double duration_s) { return add({duration_s, {0.0, 0.0, 1.0}, 0.0, 0.0}); }

    // Rest-to-rest trapezoidal slew of `angle_rad` about a body axis with the given
    // peak rate and acceleration (a triangular profile when the angle is short).
    PiecewiseRotation& slew(const adcs::Vector3& axis_body, double angle_rad, double max_rate_rad_s,
                            double accel_rad_s2) {
        const double sign = angle_rad < 0.0 ? -1.0 : 1.0;
        const double angle = std::fabs(angle_rad);
        double ta = max_rate_rad_s / accel_rad_s2;
        double tc = 0.0;
        if (accel_rad_s2 * ta * ta >= angle) {
            ta = std::sqrt(angle / accel_rad_s2);
        } else {
            tc = (angle - accel_rad_s2 * ta * ta) / max_rate_rad_s;
        }
        const double peak = accel_rad_s2 * ta;
        const adcs::Vector3 axis = adcs::scale(axis_body, sign);
        add({ta, axis, 0.0, accel_rad_s2});
        if (tc > 0.0) {
            add({tc, axis, peak, 0.0});
        }
        add({ta, axis, peak, -accel_rad_s2});
        return *this;
    }

    [[nodiscard]] double duration_s() const { return total_s_; }

    [[nodiscard]] adcs::SensorTruth at_us(std::uint64_t t_us) const { return at(static_cast<double>(t_us) * 1e-6, t_us); }

private:
    struct Entry {
        RotationSegment segment;
        double start_s = 0.0;
        adcs::Quaternion start_q;
    };

    [[nodiscard]] static adcs::Quaternion advance(const adcs::Quaternion& q, const RotationSegment& s, double tau) {
        const double theta = s.rate0_rad_s * tau + 0.5 * s.accel_rad_s2 * tau * tau;
        adcs::Quaternion r = adcs::multiply(q, adcs::quaternion_from_rotation_vector(adcs::scale(s.axis_body, theta)));
        adcs::Quaternion n;
        return adcs::try_normalize(r, n) ? n : r;
    }

    [[nodiscard]] adcs::Quaternion end_attitude() const {
        if (entries_.empty()) {
            return q0_;
        }
        const Entry& e = entries_.back();
        return advance(e.start_q, e.segment, e.segment.duration_s);
    }

    [[nodiscard]] adcs::SensorTruth at(double t_s, std::uint64_t t_us) const {
        adcs::SensorTruth truth;
        truth.timestamp_us = t_us;
        if (entries_.empty()) {
            truth.body_to_world = q0_;
            return truth;
        }
        const Entry* e = &entries_.front();
        for (const Entry& candidate : entries_) {
            if (candidate.start_s <= t_s) {
                e = &candidate;
            }
        }
        double tau = t_s - e->start_s;
        if (tau > e->segment.duration_s) {  // after the end: hold the final attitude at rest
            truth.body_to_world = advance(e->start_q, e->segment, e->segment.duration_s);
            return truth;
        }
        if (tau < 0.0) {
            tau = 0.0;
        }
        truth.body_to_world = advance(e->start_q, e->segment, tau);
        truth.body_rate_rad_s =
            adcs::scale(e->segment.axis_body, e->segment.rate0_rad_s + e->segment.accel_rad_s2 * tau);
        truth.body_angular_accel_rad_s2 = adcs::scale(e->segment.axis_body, e->segment.accel_rad_s2);
        return truth;
    }

    adcs::Quaternion q0_;
    std::vector<Entry> entries_;
    double total_s_ = 0.0;
};

}  // namespace sensing_support
