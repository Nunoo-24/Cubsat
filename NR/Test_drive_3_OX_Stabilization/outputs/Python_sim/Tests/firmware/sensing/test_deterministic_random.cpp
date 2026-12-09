// S2 deterministic random numbers: exact parity with an independent Python
// SplitMix64/xoshiro256** reference, reproducibility and basic statistics.
#include <cmath>
#include <cstdint>

#include "adcs/deterministic_random.hpp"
#include "check.hpp"

using adcs::DeterministicRandom;

namespace {
struct RandomGolden {
    unsigned long long seed;
    unsigned long long values[6];
};

#include "golden_random.inc"

void test_golden_sequences() {
    int n = 0;
    for (const RandomGolden& g : kRandomGolden) {
        DeterministicRandom r(g.seed);
        for (const unsigned long long expected : g.values) {
            CHECK(r.next_u64() == expected);
        }
        ++n;
    }
    CHECK(n == 4);
}

void test_reseed_and_independence() {
    DeterministicRandom a(42);
    DeterministicRandom b(42);
    DeterministicRandom c(43);
    bool all_equal = true;
    bool any_differs = false;
    for (int i = 0; i < 100; ++i) {
        const std::uint64_t va = a.next_u64();
        all_equal = all_equal && va == b.next_u64();
        any_differs = any_differs || va != c.next_u64();
    }
    CHECK(all_equal);
    CHECK(any_differs);
    // Reseeding restarts the sequence and clears the cached normal spare.
    DeterministicRandom d(7);
    const double first = d.standard_normal();
    (void)d.standard_normal();
    d.reseed(7);
    CHECK(d.standard_normal() == first);
}

void test_uniform() {
    DeterministicRandom r(2026);
    double sum = 0.0;
    double lo = 1.0;
    double hi = 0.0;
    const int n = 200000;
    for (int i = 0; i < n; ++i) {
        const double u = r.uniform01();
        CHECK(u >= 0.0 && u < 1.0);
        sum += u;
        lo = std::fmin(lo, u);
        hi = std::fmax(hi, u);
    }
    CHECK(std::fabs(sum / n - 0.5) < 0.005);
    CHECK(lo < 1e-3 && hi > 1.0 - 1e-3);
    const double v = r.uniform(-3.0, -1.0);
    CHECK(v >= -3.0 && v < -1.0);
}

void test_normal_statistics() {
    DeterministicRandom r(99);
    const int n = 200000;
    double sum = 0.0;
    double sum2 = 0.0;
    int beyond3 = 0;
    for (int i = 0; i < n; ++i) {
        const double x = r.standard_normal();
        CHECK(std::isfinite(x));
        sum += x;
        sum2 += x * x;
        if (std::fabs(x) > 3.0) {
            ++beyond3;
        }
    }
    const double mean = sum / n;
    const double var = sum2 / n - mean * mean;
    CHECK(std::fabs(mean) < 0.01);
    CHECK(std::fabs(var - 1.0) < 0.02);
    // P(|x| > 3) = 0.0027 for a normal distribution.
    CHECK(beyond3 > 0.0015 * n && beyond3 < 0.0040 * n);
    const double y = r.normal(10.0, 0.0);
    CHECK(y == 10.0);
}

void test_bernoulli() {
    DeterministicRandom r(5);
    int hits = 0;
    for (int i = 0; i < 100000; ++i) {
        hits += r.bernoulli(0.1) ? 1 : 0;
    }
    CHECK(hits > 9500 && hits < 10500);
    CHECK(!r.bernoulli(0.0));
    CHECK(!r.bernoulli(-1.0));
    CHECK(r.bernoulli(1.0));
    CHECK(!r.bernoulli(std::nan("")));
}
}  // namespace

int main() {
    test_golden_sequences();
    test_reseed_and_independence();
    test_uniform();
    test_normal_statistics();
    test_bernoulli();
    return finish("sensing.deterministic_random");
}
