#include "adcs/sensing_consumer.hpp"
#include "adcs/attitude_estimator.hpp"
#include "adcs/sensor_acquisition.hpp"
#include <array>
#include <cmath>
#include <cstdio>
#include <limits>

namespace {
int failures = 0;
#define REQUIRE(expr) do { if (!(expr)) { std::fprintf(stderr, "line %d: %s\n", __LINE__, #expr); ++failures; } } while (false)

void consumer_boundaries() {
    using namespace adcs;
    SensingPolicy p;
    p.expected_source = DataSource::Simulated;
    p.clock_domain = ClockDomain::Simulation;
    p.epoch = 3;
    p.attitude_max_age_us = 10;
    p.wheels_max_age_us = 20;
    p.battery_max_age_us = 100;
    p.pointing_max_age_us = 5;
    SensingInputs in;
    auto v = make_sensing_view(in, p, 0, 99);
    REQUIRE(v.snapshot.operating_mode == OperatingMode::Standby);
    REQUIRE(v.attitude_check == DataCheck::Unavailable && v.wheels_check == DataCheck::Unavailable);
    REQUIRE(v.battery_check == DataCheck::Unavailable && v.pointing_check == DataCheck::Unavailable);
    REQUIRE(v.snapshot.uptime_ms == 99);
    in.attitude.meta = {0, p.clock_domain, p.expected_source, SampleValidity::Valid, p.epoch};
    in.attitude.body_to_world = Quaternion::identity();
    in.wheels.meta = in.attitude.meta;
    in.wheels.relative_rad_s = {1, 2, 3};
    in.battery.meta = in.attitude.meta;
    in.battery.voltage_V = 20;
    v = make_sensing_view(in, p, 10, 500);
    REQUIRE(v.attitude_check == DataCheck::Usable && v.wheels_check == DataCheck::Usable);
    REQUIRE(v.battery_check == DataCheck::Usable);
    REQUIRE(v.snapshot.attitude.meta.timestamp_us == 0 && v.snapshot.uptime_ms == 500);
    v = make_sensing_view(in, p, 11, 500);
    REQUIRE(v.attitude_check == DataCheck::Stale && v.wheels_check == DataCheck::Usable);
    REQUIRE(v.snapshot.attitude.meta.validity == SampleValidity::Valid); // original data, explicit separate check
    in.attitude.meta.timestamp_us = 30;
    REQUIRE(make_sensing_view(in, p, 20, 0).attitude_check == DataCheck::FutureTimestamp);
    in.attitude.meta.timestamp_us = 0;
    in.attitude.meta.epoch = 2;
    REQUIRE(make_sensing_view(in, p, 0, 0).attitude_check == DataCheck::ClockMismatch);
    in.attitude.meta.epoch = 3;
    p.expected_source = DataSource::Hardware;
    REQUIRE(make_sensing_view(in, p, 0, 0).attitude_check == DataCheck::InvalidData);
    p.expected_source = DataSource::Simulated;
    in.attitude.body_to_world.w = std::numeric_limits<double>::quiet_NaN();
    REQUIRE(make_sensing_view(in, p, 0, 0).attitude_check == DataCheck::InvalidData);
    in.attitude.meta.validity = SampleValidity::Unavailable;
    REQUIRE(make_sensing_view(in, p, 0, 0).attitude_check == DataCheck::Unavailable);
    // A shape accepted on the PC must also be addressable by the 32-bit ESP32.
    // No pixel is read here: this is the public shape boundary only.
    std::uint8_t storage = 0;
    ImageFrame oversized;
    oversized.pixels = &storage; oversized.width = 2; oversized.height = 2;
    oversized.stride_bytes = std::numeric_limits<std::uint32_t>::max();
    REQUIRE(check_frame_shape(oversized) == FrameShape::BadStride);
}

void delivered_pipeline_to_control() {
    using namespace adcs;
    constexpr std::uint32_t epoch = 4;
    ImuAcquisitionConfig ac;
    ac.timing = {DataSource::Simulated, ClockDomain::Simulation, epoch, 5000, 0};
    ImuAcquisition acquisition(ac);
    auto ec = mpu6050_lis3mdl_starting_config(ClockDomain::Simulation, epoch);
    ec.use_magnetometer = false;
    AttitudeEstimator estimator(ec);
    const auto calibration = ImuCalibration::identity(); // explicit synthetic test, not physical calibration
    for (std::uint64_t t = 0; t <= 2500000; t += 5000) {
        RawImuReading raw;
        raw.timestamp_us = t;
        raw.status = RawReadStatus::Ok;
        raw.gyro_rad_s = {0, 0, 0.01};
        raw.specific_force_m_s2 = {0, 0, 9.80665};
        const auto acquired = acquisition.process(raw);
        REQUIRE(acquired.event == AcquisitionEvent::Accepted);
        estimator.process_imu(apply_imu_calibration(calibration, acquired.sample));
    }
    REQUIRE(estimator.state() == EstimatorState::Running);
    SensingInputs in;
    in.attitude = estimator.estimate();
    REQUIRE(std::fabs(in.attitude.body_rate_rad_s.z) < 1e-5);

    // Actual S6 -> S7 -> S8 APIs, driven by an identified synthetic Gray8 frame.
    std::array<std::uint8_t, 64 * 48> pixels{};
    pixels.fill(230);
    for (int y = 0; y < 48; ++y) for (int x = 0; x < 64; ++x) {
        if ((x - 32) * (x - 32) + (y - 24) * (y - 24) <= 16) {
            pixels[static_cast<std::size_t>(y * 64 + x)] = 10;
        }
    }
    ImageFrame frame;
    frame.meta = in.attitude.meta;
    frame.width = 64; frame.height = 48; frame.stride_bytes = 64; frame.pixels = pixels.data();
    const auto camera = camera_from_fov(64, 48, kPi / 3);
    Vector3 reference;
    REQUIRE(boresight_body(camera, reference));
    DetectionWorkspace workspace;
    const TimeContext ctx{2500000, ClockDomain::Simulation, epoch, 0};
    const auto observation = observe_target(frame, ctx, camera, reference, {}, workspace);
    REQUIRE(observation.meta.validity == SampleValidity::Valid);
    VisualTrackerConfig tc;
    tc.clock_domain = ClockDomain::Simulation; tc.epoch = epoch;
    tc.acquire_confirmations = 1; // explicit test configuration; production default remains two
    VisualTargetTracker<> tracker(tc);
    REQUIRE(tracker.on_attitude(in.attitude) == AttitudeInputEvent::Stored);
    REQUIRE(tracker.on_observation(observation, ctx.now_us) == VisualObservationEvent::Confirmed);
    in.pointing = tracker.output(ctx.now_us, reference);
    BatteryConfig bc;
    bc.source = DataSource::Simulated; bc.clock_domain = ClockDomain::Simulation; bc.epoch = epoch;
    BatteryMonitor battery(bc);
    in.battery = battery.process({ctx.now_us, true, 2000});
    SensingPolicy policy;
    policy.expected_source = DataSource::Simulated;
    policy.clock_domain = ClockDomain::Simulation; policy.epoch = epoch;
    auto view = make_sensing_view(in, policy, ctx.now_us, 7000);
    REQUIRE(view.attitude_check == DataCheck::Usable);
    REQUIRE(view.pointing_check == DataCheck::Usable && view.battery_check == DataCheck::Usable);
    REQUIRE(view.wheels_check == DataCheck::Unavailable); // never fabricate wheel feedback
    REQUIRE(view.snapshot.uptime_ms == 7000 && view.snapshot.attitude.meta.timestamp_us == ctx.now_us);
    in.pointing.state = VisualTrackState::Lost;
    REQUIRE(make_sensing_view(in, policy, ctx.now_us, 7000).pointing_check == DataCheck::InvalidData);
    in.pointing = tracker.output(ctx.now_us, reference);
    in.pointing.target_world.x = std::numeric_limits<double>::quiet_NaN();
    REQUIRE(make_sensing_view(in, policy, ctx.now_us, 7000).pointing_check == DataCheck::InvalidData);
    in.pointing = tracker.output(ctx.now_us, reference);
    view = make_sensing_view(in, policy, ctx.now_us + 1, 7001);
    REQUIRE(view.attitude_check == DataCheck::Stale && view.pointing_check == DataCheck::Stale);
    tracker.reset();
    in.pointing = tracker.output(ctx.now_us, reference);
    REQUIRE(make_sensing_view(in, policy, ctx.now_us, 7000).pointing_check == DataCheck::Unavailable);
}
}  // namespace
int main() {
    consumer_boundaries();
    delivered_pipeline_to_control();
    if (!failures) std::puts("PASS: Sensing -> Control, provenance, age and unavailable boundaries");
    return failures ? 1 : 0;
}
