#pragma once

// Control-owned, call-local view of the canonical Sensing outputs. No devices,
// scheduling, wire encoding or actuation. Values preserve their original metadata;
// a consumer must check the corresponding DataCheck before using a value.
#include "adcs/battery_monitor.hpp"
#include "adcs/telemetry_snapshot.hpp"
#include "adcs/visual_target_tracker.hpp"

namespace adcs {

struct SensingInputs {
    Attitude3DEstimate attitude;
    WheelSpeedSample wheels;
    BatteryStatus battery;
    VisualPointing pointing;
};

struct SensingPolicy {
    DataSource expected_source = DataSource::Fixture;
    ClockDomain clock_domain = ClockDomain::Monotonic;
    std::uint32_t epoch = 0;
    // Feature-specific limits are supplied by the application, not inferred from
    // publication rate. Default zero permits only samples at exactly now.
    std::uint64_t attitude_max_age_us = 0;
    std::uint64_t wheels_max_age_us = 0;
    std::uint64_t battery_max_age_us = 0;
    std::uint64_t pointing_max_age_us = 0;
};

struct SensingView {
    TelemetrySnapshot snapshot;
    BatteryStatus battery;       // local only; not added to the shared wire schema
    VisualPointing pointing;    // local only; S8 remains a C9 candidate interface
    DataCheck attitude_check = DataCheck::Unavailable;
    DataCheck wheels_check = DataCheck::Unavailable;
    DataCheck battery_check = DataCheck::Unavailable;
    DataCheck pointing_check = DataCheck::Unavailable;
};

// now_us and uptime_ms are independent caller-supplied quantities. This view
// does not make a sample valid, repair it or grant permission to actuate.
[[nodiscard]] SensingView make_sensing_view(const SensingInputs& inputs,
                                           const SensingPolicy& policy,
                                           std::uint64_t now_us,
                                           std::uint64_t uptime_ms) noexcept;
}  // namespace adcs
