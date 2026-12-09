#pragma once

// HOST-ONLY: runs the simulated IMU and magnetometer over a truth source and
// produces a time-ordered raw sensor log (the same records a recorder on the
// cube would produce). Truth is consumed only by the sensor models.

#include <cstdint>
#include <functional>

#include "adcs/deterministic_random.hpp"
#include "adcs/simulated_sensors.hpp"
#include "sensor_log.hpp"

namespace sensing_support {

struct SensorSimulationConfig {
    adcs::SimulatedImuConfig imu;
    adcs::SimulatedMagConfig mag;
    adcs::SampleScheduleConfig imu_schedule;
    adcs::SampleScheduleConfig mag_schedule;
    bool include_mag = true;
    std::uint64_t seed = 1;
    LogMetadata meta;  // written to the log; source Simulated
};

// Independent, documented streams derived from one seed.
inline std::uint64_t derived_seed(std::uint64_t seed, std::uint64_t stream) {
    adcs::DeterministicRandom r(seed ^ (0xA5A5A5A5A5A5A5A5ull * (stream + 1)));
    return r.next_u64();
}

// Truth source: returns false when no truth exists for the instant (the sample
// is then skipped, e.g. outside a recorded truth log).
using TruthSource = std::function<bool(std::uint64_t, adcs::SensorTruth&)>;

inline SensorLog simulate_sensors(const SensorSimulationConfig& cfg, const TruthSource& truth_at) {
    SensorLog log;
    log.meta = cfg.meta;
    adcs::SimulatedImu imu(cfg.imu, derived_seed(cfg.seed, 1));
    adcs::SimulatedMagnetometer mag(cfg.mag, derived_seed(cfg.seed, 2));
    adcs::SampleSchedule imu_schedule(cfg.imu_schedule, derived_seed(cfg.seed, 3));
    adcs::SampleSchedule mag_schedule(cfg.mag_schedule, derived_seed(cfg.seed, 4));

    adcs::ScheduledEvent imu_event = imu_schedule.next();
    adcs::ScheduledEvent mag_event =
        cfg.include_mag ? mag_schedule.next() : adcs::ScheduledEvent{0, adcs::ScheduledAction::End};
    adcs::RawImuReading last_imu{};
    adcs::RawMagReading last_mag{};
    bool have_imu = false;
    bool have_mag = false;

    while (imu_event.action != adcs::ScheduledAction::End || mag_event.action != adcs::ScheduledAction::End) {
        const bool take_imu = imu_event.action != adcs::ScheduledAction::End &&
                              (mag_event.action == adcs::ScheduledAction::End ||
                               imu_event.timestamp_us <= mag_event.timestamp_us);
        const adcs::ScheduledEvent ev = take_imu ? imu_event : mag_event;
        adcs::SensorTruth truth;
        bool stop = false;
        if (ev.action == adcs::ScheduledAction::Measure || ev.action == adcs::ScheduledAction::BusError) {
            stop = !truth_at(ev.timestamp_us, truth);
        }
        if (stop) {
            // No truth for this instant: this stream ends here.
            if (take_imu) {
                imu_event = {0, adcs::ScheduledAction::End};
            } else {
                mag_event = {0, adcs::ScheduledAction::End};
            }
            continue;
        }
        SensorRecord rec;
        bool emit = false;
        if (take_imu) {
            rec.kind = RecordKind::Imu;
            switch (ev.action) {
                case adcs::ScheduledAction::Measure:
                    rec.imu = imu.measure(truth);
                    last_imu = rec.imu;
                    have_imu = true;
                    emit = true;
                    break;
                case adcs::ScheduledAction::BusError:
                    rec.imu = {ev.timestamp_us, adcs::RawReadStatus::BusError, {}, {}};
                    emit = true;
                    break;
                case adcs::ScheduledAction::Duplicate:
                    rec.imu = last_imu;
                    emit = have_imu;
                    break;
                case adcs::ScheduledAction::Drop:
                case adcs::ScheduledAction::End:
                    break;
            }
            imu_event = imu_schedule.next();
        } else {
            rec.kind = RecordKind::Mag;
            switch (ev.action) {
                case adcs::ScheduledAction::Measure:
                    rec.mag = mag.measure(truth);
                    last_mag = rec.mag;
                    have_mag = true;
                    emit = true;
                    break;
                case adcs::ScheduledAction::BusError:
                    rec.mag = {ev.timestamp_us, adcs::RawReadStatus::BusError, {}};
                    emit = true;
                    break;
                case adcs::ScheduledAction::Duplicate:
                    rec.mag = last_mag;
                    emit = have_mag;
                    break;
                case adcs::ScheduledAction::Drop:
                case adcs::ScheduledAction::End:
                    break;
            }
            mag_event = mag_schedule.next();
        }
        if (emit) {
            log.records.push_back(rec);
        }
    }
    return log;
}

}  // namespace sensing_support
