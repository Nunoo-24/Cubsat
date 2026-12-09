// Regression tests for metadata validation in the common classifier
// (PR #18 review finding): DataSource, the sample ClockDomain and the caller's
// ClockDomain must be declared values, and an undeclared value must never become
// usable merely because two undeclared values compare equal.
//
// The classifier is exercised through every public sample helper, so a future
// helper that bypasses classify_sample will be noticed by adding it to the list.
#include <cstdint>
#include <limits>

#include "adcs/data_types.hpp"
#include "adcs/sample_validation.hpp"
#include "check.hpp"
#include "sensing_fixtures.hpp"

using namespace adcs;
using sensing_fixtures::valid_meta;

namespace {
constexpr std::uint64_t kMax = std::numeric_limits<std::uint64_t>::max();

// Undeclared enumerator values (as produced by corrupted storage or a bad cast).
const DataSource kBadSource = static_cast<DataSource>(99);
const ClockDomain kBadDomain = static_cast<ClockDomain>(99);
const ClockDomain kOtherBadDomain = static_cast<ClockDomain>(7);

// One entry per public helper: build a Valid, otherwise correct sample with the given
// metadata and classify it. The sample content is always representable (identity
// quaternion, finite zero rates), so only metadata can change the outcome.
struct HelperUnderTest {
    const char* name;
    DataCheck (*classify)(const SampleMeta&, const TimeContext&);
};

DataCheck via_attitude_3d(const SampleMeta& m, const TimeContext& c) {
    Attitude3DEstimate s;
    s.meta = m;
    s.body_to_world = Quaternion::identity();
    return check_attitude_3d(s, c);
}
DataCheck via_attitude(const SampleMeta& m, const TimeContext& c) {
    AttitudeEstimate s;
    s.meta = m;
    return check_attitude(s, c);
}
DataCheck via_wheels(const SampleMeta& m, const TimeContext& c) {
    WheelSpeedSample s;
    s.meta = m;
    return check_wheel_speeds(s, c);
}
DataCheck via_imu(const SampleMeta& m, const TimeContext& c) {
    ImuSample s;
    s.meta = m;
    return check_imu(s, c);
}
DataCheck via_magnetometer(const SampleMeta& m, const TimeContext& c) {
    MagnetometerSample s;
    s.meta = m;
    return check_magnetometer(s, c);
}

const HelperUnderTest kHelpers[] = {
    {"check_attitude_3d", via_attitude_3d}, {"check_attitude", via_attitude},
    {"check_wheel_speeds", via_wheels},     {"check_imu", via_imu},
    {"check_magnetometer", via_magnetometer},
};

// Sample captured at t=100 us in the Simulation domain, epoch 0, age limit 50 us.
SampleMeta good_meta() { return valid_meta(100, ClockDomain::Simulation, 0); }
TimeContext good_ctx(std::uint64_t now = 100) { return {now, ClockDomain::Simulation, 0, 50}; }

#define CHECK_HELPER(h, expr, expected)                                                         \
    do {                                                                                        \
        if ((expr) != (expected)) {                                                             \
            std::fprintf(stderr, "FAIL %s:%d: %s: %s\n", __FILE__, __LINE__, (h).name, #expr);  \
            ++sensing_test::failures;                                                           \
        }                                                                                       \
    } while (0)

void test_predicates() {
    CHECK(is_declared(DataSource::Fixture) && is_declared(DataSource::Simulated) &&
          is_declared(DataSource::Hardware));
    CHECK(!is_declared(kBadSource));
    CHECK(!is_declared(static_cast<DataSource>(3)));  // first value after the declared set
    CHECK(!is_declared(static_cast<DataSource>(255)));
    CHECK(is_declared(ClockDomain::Simulation) && is_declared(ClockDomain::Monotonic));
    CHECK(!is_declared(kBadDomain));
    CHECK(!is_declared(static_cast<ClockDomain>(2)));
    CHECK(!is_declared(static_cast<ClockDomain>(255)));
}

void test_baseline_is_usable() {
    // Guards the fixtures themselves: the good sample is usable, so every InvalidData
    // below is caused by the metadata under test and not by the harness.
    for (const HelperUnderTest& h : kHelpers) {
        CHECK_HELPER(h, h.classify(good_meta(), good_ctx()), DataCheck::Usable);
    }
}

void test_unknown_source() {
    for (const HelperUnderTest& h : kHelpers) {
        SampleMeta m = good_meta();
        m.source = kBadSource;
        CHECK_HELPER(h, h.classify(m, good_ctx()), DataCheck::InvalidData);
        m.source = static_cast<DataSource>(3);
        CHECK_HELPER(h, h.classify(m, good_ctx()), DataCheck::InvalidData);
        m.source = static_cast<DataSource>(255);
        CHECK_HELPER(h, h.classify(m, good_ctx()), DataCheck::InvalidData);
    }
}

void test_unknown_sample_domain() {
    for (const HelperUnderTest& h : kHelpers) {
        SampleMeta m = good_meta();
        m.clock_domain = kBadDomain;  // valid context: used to be ClockMismatch
        CHECK_HELPER(h, h.classify(m, good_ctx()), DataCheck::InvalidData);
        m.clock_domain = static_cast<ClockDomain>(2);
        CHECK_HELPER(h, h.classify(m, good_ctx()), DataCheck::InvalidData);
    }
}

void test_unknown_context_domain() {
    for (const HelperUnderTest& h : kHelpers) {
        TimeContext c = good_ctx();
        c.clock_domain = kBadDomain;  // valid sample: used to be ClockMismatch
        CHECK_HELPER(h, h.classify(good_meta(), c), DataCheck::InvalidData);
        c.clock_domain = static_cast<ClockDomain>(2);
        CHECK_HELPER(h, h.classify(good_meta(), c), DataCheck::InvalidData);
    }
}

void test_equal_unknown_domains_do_not_match() {
    for (const HelperUnderTest& h : kHelpers) {
        SampleMeta m = good_meta();
        m.clock_domain = kBadDomain;
        TimeContext c = good_ctx();
        c.clock_domain = kBadDomain;  // used to be Usable
        CHECK_HELPER(h, h.classify(m, c), DataCheck::InvalidData);
        // Different undeclared values on both sides are equally invalid.
        c.clock_domain = kOtherBadDomain;
        CHECK_HELPER(h, h.classify(m, c), DataCheck::InvalidData);
    }
}

void test_invalid_metadata_beats_time_checks() {
    for (const HelperUnderTest& h : kHelpers) {
        // Future timestamp (sample at 100, now 10) with each kind of bad metadata.
        SampleMeta m = good_meta();
        m.source = kBadSource;
        CHECK_HELPER(h, h.classify(m, good_ctx(10)), DataCheck::InvalidData);
        m = good_meta();
        m.clock_domain = kBadDomain;
        CHECK_HELPER(h, h.classify(m, good_ctx(10)), DataCheck::InvalidData);
        TimeContext c = good_ctx(10);
        c.clock_domain = kBadDomain;
        CHECK_HELPER(h, h.classify(good_meta(), c), DataCheck::InvalidData);

        // Stale (age 1000 > limit 50) with each kind of bad metadata.
        m = good_meta();
        m.source = kBadSource;
        CHECK_HELPER(h, h.classify(m, good_ctx(1100)), DataCheck::InvalidData);
        m = good_meta();
        m.clock_domain = kBadDomain;
        CHECK_HELPER(h, h.classify(m, good_ctx(1100)), DataCheck::InvalidData);
        c = good_ctx(1100);
        c.clock_domain = kBadDomain;
        CHECK_HELPER(h, h.classify(good_meta(), c), DataCheck::InvalidData);

        // Epoch mismatch together with bad metadata: InvalidData still wins.
        m = good_meta();
        m.source = kBadSource;
        m.epoch = 5;
        CHECK_HELPER(h, h.classify(m, good_ctx()), DataCheck::InvalidData);

        // Extreme timestamps do not change the precedence (no unsigned underflow involved).
        m = valid_meta(kMax, ClockDomain::Simulation, 0);
        m.source = kBadSource;
        CHECK_HELPER(h, h.classify(m, {0, ClockDomain::Simulation, 0, kMax}), DataCheck::InvalidData);
    }
}

void test_unavailable_keeps_precedence() {
    for (const HelperUnderTest& h : kHelpers) {
        SampleMeta m;  // Unavailable by default
        m.source = kBadSource;
        m.clock_domain = kBadDomain;
        m.epoch = 9;
        m.timestamp_us = 100000;  // would be a future timestamp
        TimeContext c = good_ctx(10);
        c.clock_domain = kOtherBadDomain;
        CHECK_HELPER(h, h.classify(m, c), DataCheck::Unavailable);

        // Each field alone, Unavailable sample.
        m = SampleMeta{};
        m.source = kBadSource;
        CHECK_HELPER(h, h.classify(m, good_ctx()), DataCheck::Unavailable);
        m = SampleMeta{};
        m.clock_domain = kBadDomain;
        CHECK_HELPER(h, h.classify(m, good_ctx()), DataCheck::Unavailable);
        CHECK_HELPER(h, h.classify(SampleMeta{}, {0, kBadDomain, 0, 0}), DataCheck::Unavailable);
    }
}

void test_invalid_validity_still_invalid() {
    for (const HelperUnderTest& h : kHelpers) {
        SampleMeta m = good_meta();
        m.validity = SampleValidity::Invalid;
        CHECK_HELPER(h, h.classify(m, good_ctx()), DataCheck::InvalidData);
        m.validity = static_cast<SampleValidity>(99);
        CHECK_HELPER(h, h.classify(m, good_ctx()), DataCheck::InvalidData);
    }
}

void test_valid_but_different_domains_still_mismatch() {
    for (const HelperUnderTest& h : kHelpers) {
        SampleMeta m = valid_meta(100, ClockDomain::Monotonic, 0);
        CHECK_HELPER(h, h.classify(m, good_ctx()), DataCheck::ClockMismatch);
        m = valid_meta(100, ClockDomain::Simulation, 0);
        CHECK_HELPER(h, h.classify(m, {100, ClockDomain::Monotonic, 0, 50}), DataCheck::ClockMismatch);
        // Mismatch is still reported before the future/stale checks.
        m = valid_meta(100, ClockDomain::Monotonic, 0);
        CHECK_HELPER(h, h.classify(m, good_ctx(10)), DataCheck::ClockMismatch);
        CHECK_HELPER(h, h.classify(m, good_ctx(1100)), DataCheck::ClockMismatch);
    }
}

void test_epoch_age_and_source_behaviour_preserved() {
    for (const HelperUnderTest& h : kHelpers) {
        // Epoch.
        SampleMeta m = good_meta();
        m.epoch = 1;
        CHECK_HELPER(h, h.classify(m, good_ctx()), DataCheck::ClockMismatch);
        CHECK_HELPER(h, h.classify(m, {100, ClockDomain::Simulation, 1, 50}), DataCheck::Usable);
        // Future timestamp and no underflow.
        CHECK_HELPER(h, h.classify(good_meta(), good_ctx(99)), DataCheck::FutureTimestamp);
        CHECK_HELPER(h, h.classify(valid_meta(kMax), {0, ClockDomain::Simulation, 0, kMax}),
                     DataCheck::FutureTimestamp);
        // Age boundary: equal to the limit is usable, one microsecond over is stale.
        CHECK_HELPER(h, h.classify(good_meta(), good_ctx(150)), DataCheck::Usable);
        CHECK_HELPER(h, h.classify(good_meta(), good_ctx(151)), DataCheck::Stale);
        // Every declared source and both declared domains stay usable.
        for (const DataSource s : {DataSource::Fixture, DataSource::Simulated, DataSource::Hardware}) {
            for (const ClockDomain d : {ClockDomain::Simulation, ClockDomain::Monotonic}) {
                SampleMeta v = valid_meta(100, d, 0);
                v.source = s;
                CHECK_HELPER(h, h.classify(v, {100, d, 0, 50}), DataCheck::Usable);
            }
        }
    }
}

void test_representation_error_still_invalid_with_good_metadata() {
    // The representation check is unchanged: a non-finite value is InvalidData with good metadata too.
    Attitude3DEstimate a;
    a.meta = good_meta();
    a.body_to_world = {0, 0, 0, 0};
    CHECK(check_attitude_3d(a, good_ctx()) == DataCheck::InvalidData);
}
}  // namespace

int main() {
    test_predicates();
    test_baseline_is_usable();
    test_unknown_source();
    test_unknown_sample_domain();
    test_unknown_context_domain();
    test_equal_unknown_domains_do_not_match();
    test_invalid_metadata_beats_time_checks();
    test_unavailable_keeps_precedence();
    test_invalid_validity_still_invalid();
    test_valid_but_different_domains_still_mismatch();
    test_epoch_age_and_source_behaviour_preserved();
    test_representation_error_still_invalid_with_good_metadata();
    return finish("sensing.metadata");
}
