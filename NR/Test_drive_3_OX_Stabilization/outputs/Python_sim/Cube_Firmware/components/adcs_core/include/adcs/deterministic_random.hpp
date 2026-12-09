#pragma once

// Deterministic pseudo-random numbers for SIMULATED sensors (S2).
//
// Why not <random>: std::normal_distribution (and the other distributions) are
// implementation defined, so the same seed gives different noise with GCC, Clang
// and MSVC. This generator is fully specified here:
//   * seeding: SplitMix64 (Steele, Lea, Flood 2014) expands one 64-bit seed;
//   * generator: xoshiro256** 1.0 (Blackman and Vigna, public domain reference);
//   * uniform: the top 53 bits scaled by 2^-53, in [0, 1);
//   * normal: Marsaglia polar method with one cached spare value.
// The integer and uniform sequences are bit-identical on every conforming
// platform. Normal deviates also call std::log and std::sqrt; sqrt is correctly
// rounded by IEEE 754, but log may differ in the last bit between C libraries,
// so normal sequences are reproducible on one toolchain and statistically
// equivalent across toolchains.
//
// This is NOT a cryptographic generator and never runs on measured data.

#include <cmath>
#include <cstdint>

namespace adcs {

class DeterministicRandom {
public:
    explicit DeterministicRandom(std::uint64_t seed = 0) noexcept { reseed(seed); }

    void reseed(std::uint64_t seed) noexcept {
        std::uint64_t x = seed;
        for (std::uint64_t& word : state_) {
            word = splitmix64(x);
        }
        has_spare_ = false;
        spare_ = 0.0;
    }

    // xoshiro256** 1.0
    std::uint64_t next_u64() noexcept {
        const std::uint64_t result = rotl(state_[1] * 5u, 7) * 9u;
        const std::uint64_t t = state_[1] << 17;
        state_[2] ^= state_[0];
        state_[3] ^= state_[1];
        state_[1] ^= state_[2];
        state_[0] ^= state_[3];
        state_[2] ^= t;
        state_[3] = rotl(state_[3], 45);
        return result;
    }

    // Uniform in [0, 1).
    double uniform01() noexcept { return static_cast<double>(next_u64() >> 11) * 0x1.0p-53; }

    // Uniform in [lo, hi).
    double uniform(double lo, double hi) noexcept { return lo + (hi - lo) * uniform01(); }

    // Standard normal deviate (mean 0, variance 1).
    double standard_normal() noexcept {
        if (has_spare_) {
            has_spare_ = false;
            return spare_;
        }
        double u = 0.0;
        double v = 0.0;
        double s = 0.0;
        do {
            u = 2.0 * uniform01() - 1.0;
            v = 2.0 * uniform01() - 1.0;
            s = u * u + v * v;
        } while (s >= 1.0 || s == 0.0);
        const double factor = std::sqrt(-2.0 * std::log(s) / s);
        spare_ = v * factor;
        has_spare_ = true;
        return u * factor;
    }

    double normal(double mean, double standard_deviation) noexcept {
        return mean + standard_deviation * standard_normal();
    }

    // True with probability p (p <= 0: never, p >= 1: always).
    bool bernoulli(double p) noexcept {
        if (!(p > 0.0)) {
            return false;
        }
        if (p >= 1.0) {
            return true;
        }
        return uniform01() < p;
    }

private:
    static constexpr std::uint64_t rotl(std::uint64_t x, int k) noexcept { return (x << k) | (x >> (64 - k)); }

    static constexpr std::uint64_t splitmix64(std::uint64_t& x) noexcept {
        x += 0x9E3779B97F4A7C15ull;
        std::uint64_t z = x;
        z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull;
        z = (z ^ (z >> 27)) * 0x94D049BB133111EBull;
        return z ^ (z >> 31);
    }

    std::uint64_t state_[4] = {0, 0, 0, 0};
    bool has_spare_ = false;
    double spare_ = 0.0;
};

}  // namespace adcs
