#pragma once

// Attitude history for camera-latency compensation (S8, Sensing-owned).
//
// A camera frame arrives about 0.1 s after its capture instant. To use it, the
// attitude AT THE CAPTURE INSTANT is needed, not the current one. This ring
// buffer keeps the recent estimated attitudes (q_WB) and answers "what was the
// attitude at time t?":
//   * inside the stored span: spherical interpolation between the two
//     bracketing entries (exact for a constant body rate between them);
//   * slightly after the newest entry (at most max_extrapolation_us): the newest
//     attitude propagated with the newest body rate;
//   * never across a gap longer than max_interpolation_gap_us (an estimator
//     outage), never before the oldest entry, never far in the future.
// Timestamps are plain microseconds; the owner checks clock domain and epoch.
// Fixed capacity, no heap. Storage: N x 40 bytes.

#include <array>
#include <cstddef>
#include <cstdint>

#include "adcs/data_types.hpp"
#include "adcs/rotation_math.hpp"
#include "adcs/sample_validation.hpp"

namespace adcs {

struct AttitudeHistoryConfig {
    std::uint64_t max_interpolation_gap_us = 20000;  // 4 periods at 200 Hz (tolerates a dropped sample)
    std::uint64_t max_extrapolation_us = 20000;      // beyond the newest entry
};

[[nodiscard]] inline bool attitude_history_config_ok(const AttitudeHistoryConfig& c) noexcept {
    return c.max_interpolation_gap_us > 0;
}

enum class AttitudeLookup : std::uint8_t {
    Interpolated,  // inside the stored span (exact match included)
    Extrapolated,  // after the newest entry, within max_extrapolation_us
    Empty,         // nothing stored
    TooOld,        // before the oldest entry (history too short for this latency)
    TooNew,        // more than max_extrapolation_us after the newest entry
    Gap            // the bracketing entries are further apart than max_interpolation_gap_us
};

[[nodiscard]] constexpr bool lookup_ok(AttitudeLookup r) noexcept {
    return r == AttitudeLookup::Interpolated || r == AttitudeLookup::Extrapolated;
}

enum class HistoryPush : std::uint8_t {
    Stored,
    Duplicate,   // same timestamp as the newest entry: ignored
    OutOfOrder,  // older than the newest entry: ignored
    Invalid      // not a unit quaternion or not a finite rate: ignored
};

template <std::size_t N>
class AttitudeHistory {
    static_assert(N >= 2, "AttitudeHistory needs at least two entries");

public:
    explicit AttitudeHistory(const AttitudeHistoryConfig& config = AttitudeHistoryConfig{}) noexcept : cfg_(config) {}

    void clear() noexcept {
        start_ = 0;
        count_ = 0;
        newest_rate_ = {};
    }

    // Stores one attitude. The rate is kept only for the newest entry
    // (extrapolation); interpolation uses the attitudes alone.
    HistoryPush push(std::uint64_t timestamp_us, const Quaternion& body_to_world,
                     const Vector3& body_rate_rad_s) noexcept {
        if (!is_unit_quaternion(body_to_world) || !is_finite(body_rate_rad_s)) {
            return HistoryPush::Invalid;
        }
        if (count_ > 0) {
            const std::uint64_t newest = at(count_ - 1).timestamp_us;
            if (timestamp_us == newest) {
                return HistoryPush::Duplicate;
            }
            if (timestamp_us < newest) {
                return HistoryPush::OutOfOrder;
            }
        }
        Entry e;
        e.timestamp_us = timestamp_us;
        e.q = body_to_world;
        if (count_ < N) {
            buffer_[(start_ + count_) % N] = e;
            ++count_;
        } else {
            buffer_[start_] = e;  // overwrite the oldest
            start_ = (start_ + 1) % N;
        }
        newest_rate_ = body_rate_rad_s;
        return HistoryPush::Stored;
    }

    [[nodiscard]] AttitudeLookup lookup(std::uint64_t t_us, Quaternion& out) const noexcept {
        if (count_ == 0) {
            return AttitudeLookup::Empty;
        }
        const Entry& oldest = at(0);
        const Entry& newest = at(count_ - 1);
        if (t_us < oldest.timestamp_us) {
            return AttitudeLookup::TooOld;
        }
        if (t_us >= newest.timestamp_us) {
            const std::uint64_t dt_us = t_us - newest.timestamp_us;
            if (dt_us > cfg_.max_extrapolation_us) {
                return AttitudeLookup::TooNew;
            }
            if (dt_us == 0) {
                out = newest.q;
                return AttitudeLookup::Interpolated;
            }
            const double dt = static_cast<double>(dt_us) * 1e-6;
            out = normalized(multiply(newest.q, quaternion_from_rotation_vector(scale(newest_rate_, dt))));
            return AttitudeLookup::Extrapolated;
        }
        // First index whose timestamp is >= t (exists: t < newest).
        std::size_t lo = 0;
        std::size_t hi = count_ - 1;
        while (lo < hi) {
            const std::size_t mid = lo + (hi - lo) / 2;
            if (at(mid).timestamp_us < t_us) {
                lo = mid + 1;
            } else {
                hi = mid;
            }
        }
        const Entry& b = at(lo);
        if (b.timestamp_us == t_us) {
            out = b.q;
            return AttitudeLookup::Interpolated;
        }
        const Entry& a = at(lo - 1);  // lo >= 1 because t >= oldest and t != at(lo)
        const std::uint64_t span = b.timestamp_us - a.timestamp_us;
        if (span > cfg_.max_interpolation_gap_us) {
            return AttitudeLookup::Gap;
        }
        const double f = static_cast<double>(t_us - a.timestamp_us) / static_cast<double>(span);
        out = slerp(a.q, b.q, f);
        return AttitudeLookup::Interpolated;
    }

    [[nodiscard]] std::size_t size() const noexcept { return count_; }
    [[nodiscard]] static constexpr std::size_t capacity() noexcept { return N; }
    [[nodiscard]] bool empty() const noexcept { return count_ == 0; }
    // Meaningful only when not empty.
    [[nodiscard]] std::uint64_t oldest_us() const noexcept { return count_ > 0 ? at(0).timestamp_us : 0; }
    [[nodiscard]] std::uint64_t newest_us() const noexcept { return count_ > 0 ? at(count_ - 1).timestamp_us : 0; }
    [[nodiscard]] const AttitudeHistoryConfig& config() const noexcept { return cfg_; }

private:
    struct Entry {
        std::uint64_t timestamp_us = 0;
        Quaternion q;
    };

    [[nodiscard]] const Entry& at(std::size_t i) const noexcept { return buffer_[(start_ + i) % N]; }

    [[nodiscard]] static Quaternion normalized(const Quaternion& q) noexcept {
        Quaternion n;
        return try_normalize(q, n) ? n : q;
    }

    AttitudeHistoryConfig cfg_;
    std::array<Entry, N> buffer_{};
    std::size_t start_ = 0;
    std::size_t count_ = 0;
    Vector3 newest_rate_{};
};

}  // namespace adcs
