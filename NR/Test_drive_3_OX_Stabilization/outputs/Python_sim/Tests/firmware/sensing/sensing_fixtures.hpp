#pragma once

// Explicit FIXTURE data for the S1 tests and for the Control developer's
// consumer checks. Nothing here is a hardware measurement or evidence of
// physical accuracy. All values are fictitious.
#include <cstdint>

#include "adcs/data_types.hpp"
#include "adcs/telemetry_snapshot.hpp"

namespace sensing_fixtures {

inline adcs::SampleMeta valid_meta(std::uint64_t t_us, adcs::ClockDomain d = adcs::ClockDomain::Simulation,
                                   std::uint32_t epoch = 0) {
    adcs::SampleMeta m;
    m.timestamp_us = t_us;
    m.clock_domain = d;
    m.source = adcs::DataSource::Fixture;
    m.validity = adcs::SampleValidity::Valid;
    m.epoch = epoch;
    return m;
}

inline adcs::Attitude3DEstimate identity_attitude(std::uint64_t t_us) {
    adcs::Attitude3DEstimate a;
    a.meta = valid_meta(t_us);
    a.body_to_world = adcs::Quaternion::identity();
    return a;  // zero body rate is a usable value when Valid
}

inline adcs::WheelSpeedSample zero_wheels(std::uint64_t t_us) {
    adcs::WheelSpeedSample w;
    w.meta = valid_meta(t_us);
    return w;
}

// Example snapshot for the Control developer. Mirrors the ICD 0.3 example shape
// (identity attitude, small body rate, three wheel speeds), fictitious numbers.
inline adcs::TelemetrySnapshot example_snapshot() {
    adcs::Attitude3DEstimate a = identity_attitude(5400000);
    a.body_rate_rad_s = {0.0, 0.0, -0.1};
    adcs::WheelSpeedSample w = zero_wheels(5400000);
    w.relative_rad_s = {10.0, -20.0, 30.0};
    return adcs::make_telemetry_snapshot(5400, adcs::OperatingMode::Standby, a, w);
}

}  // namespace sensing_fixtures
