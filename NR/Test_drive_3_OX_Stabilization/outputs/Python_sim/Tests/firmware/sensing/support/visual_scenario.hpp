#pragma once

// HOST-ONLY test support: the closed visual/inertial chain in simulation (S8,
// reused by the S9 robustness sweeps).
//
//   truth trajectory -> simulated MPU-6050 / LIS3MDL (Level 2 setup) -> S2
//   acquisition -> S3 calibration and estimator -> VisualTargetTracker
//   truth at the capture instant -> synthetic frame (S6) -> S7 detector ->
//   delivered to the tracker `latency_us` later
//
// The tracker output at every estimate is compared with the TRUE target ray at
// that instant. Truth is used only to simulate the sensors/images and to
// evaluate. The motions are scripted kinematics, not a controller.

#include <cmath>
#include <cstdint>
#include <functional>
#include <vector>

#include "adcs/attitude_estimator.hpp"
#include "adcs/camera_model.hpp"
#include "adcs/deterministic_random.hpp"
#include "adcs/image_frame.hpp"
#include "adcs/rotation_math.hpp"
#include "adcs/sensor_acquisition.hpp"
#include "adcs/sensor_calibration.hpp"
#include "adcs/synthetic_image.hpp"
#include "adcs/target_detection.hpp"
#include "adcs/visual_observation.hpp"
#include "adcs/visual_target_tracker.hpp"
#include "estimation_scenario.hpp"
#include "kinematic_trajectory.hpp"
#include "sensor_simulation.hpp"

namespace sensing_support {

inline double scenario_angle_deg(const adcs::Vector3& a, const adcs::Vector3& b) {
    return std::atan2(adcs::norm(adcs::cross(a, b)), adcs::dot(a, b)) / adcs::kDegToRad;
}

struct VisualScenarioConfig {
    std::uint64_t seed = 21;
    PiecewiseRotation trajectory;
    // Target direction in the TRUTH world frame as a function of time.
    adcs::Vector3 target_world0{1.0, 0.0, 0.0};
    double target_yaw_rate_rad_s = 0.0;  // rotation of the target about world +Z
    double target_yaw_start_s = 0.0;
    double target_yaw_stop_s = 0.0;
    std::uint64_t camera_start_us = 14000000;
    std::uint64_t frame_period_us = 50000;  // 20 fps
    std::uint64_t latency_us = 100000;      // capture -> tracker
    std::uint64_t cover_from_us = 0;        // camera covered in [from, to)
    std::uint64_t cover_to_us = 0;
    std::uint64_t evaluate_from_us = 16000000;
    // Optional extra evaluation window (max error reported separately).
    std::uint64_t window_from_us = 0;
    std::uint64_t window_to_us = 0;
    adcs::VisualTrackerConfig tracker;  // clock domain forced to Simulation
    // Optional change of the raw sensor log (e.g. a magnetic disturbance).
    std::function<void(SensorLog&)> modify_log;
};

struct VisualScenarioResult {
    bool harness_ok = true;
    std::uint32_t outputs = 0;
    std::uint32_t valid = 0;
    double max_err_deg = 0.0;
    double rms_err_deg = 0.0;
    double max_naive_err_deg = 0.0;  // last raw camera ray (late) versus truth
    std::uint32_t frames = 0;
    std::uint32_t detected = 0;
    std::uint32_t holding = 0;
    std::uint32_t lost = 0;
    std::uint64_t first_lost_us = 0;
    std::uint64_t reacquired_us = 0;  // first Valid output after a Lost period
    double max_err_while_covered_deg = 0.0;
    double max_err_window_deg = 0.0;
    adcs::VisualTrackerDiagnostics diag;
    // Valid exactly when Tracking/Holding with status Ok (checked at every output).
    bool consistent = true;
};

inline adcs::Vector3 scenario_target_world(const VisualScenarioConfig& c, std::uint64_t t_us) {
    const double t = 1e-6 * static_cast<double>(t_us);
    const double active = std::fmin(std::fmax(t, c.target_yaw_start_s), c.target_yaw_stop_s) - c.target_yaw_start_s;
    const double yaw = c.target_yaw_rate_rad_s * std::fmax(active, 0.0);
    return adcs::rotate(adcs::quaternion_from_rotation_vector({0.0, 0.0, yaw}), c.target_world0);
}

inline VisualScenarioResult run_visual_scenario(const VisualScenarioConfig& c) {
    using namespace adcs;
    static DetectionWorkspace ws;  // ~20 kB
    static std::vector<std::uint8_t> pixels(160 * 120);
    VisualScenarioResult res;
    const std::uint64_t end_us = static_cast<std::uint64_t>(c.trajectory.duration_s() * 1e6);
    Level2Setup s = make_level2_setup(c.seed, 0, end_us);
    const TruthSource truth = [&](std::uint64_t t, SensorTruth& out) {
        if (t > end_us) {
            return false;
        }
        out = c.trajectory.at_us(t);
        return true;
    };
    SensorLog log = simulate_sensors(s.sim, truth);
    if (c.modify_log) {
        c.modify_log(log);
    }
    ImuAcquisition imu_acq(s.run.imu_acquisition);
    MagAcquisition mag_acq(s.run.mag_acquisition);
    AttitudeEstimator est(s.run.estimator);

    const CameraModel cam = camera_from_fov(160, 120, 100.0 * kDegToRad);  // simulator camera
    Vector3 boresight;
    res.harness_ok = boresight_body(cam, boresight);
    VisualTrackerConfig tcfg = c.tracker;
    tcfg.clock_domain = ClockDomain::Simulation;
    tcfg.epoch = 0;
    VisualTargetTracker<> tracker(tcfg);  // ~5.5 kB (static on the ESP32)
    DeterministicRandom image_rng(derived_seed(c.seed, 40));

    std::uint64_t next_capture = c.camera_start_us;
    bool have_naive = false;
    Vector3 naive_ray;
    double sum2 = 0.0;
    std::uint32_t nerr = 0;
    bool was_lost = false;

    // Capture (render from truth) and deliver every frame whose processing
    // instant (capture + latency) has been reached.
    auto deliver_frames_until = [&](std::uint64_t t_now) {
        while (next_capture + c.latency_us <= t_now && next_capture <= end_us) {
            const std::uint64_t t_c = next_capture;
            next_capture += c.frame_period_us;
            const std::uint64_t t_proc = t_c + c.latency_us;
            SyntheticScene scene;
            scene.target_direction_world = scenario_target_world(c, t_c);
            scene.target_angular_radius_rad = 3.0 * kDegToRad;
            scene.background_level = 200.0;
            scene.target_level = 25.0;
            scene.noise_std = 3.0;
            scene.supersampling = 2;
            if (t_c >= c.cover_from_us && t_c < c.cover_to_us) {  // a hand over the lens
                scene.occluder = {true, 0.0, 0.0, 159.0, 119.0, 15.0};
            }
            ImageFrame frame;
            const RenderInfo info = render_synthetic_frame(cam, c.trajectory.at_us(t_c).body_to_world, scene,
                                                           image_rng, pixels.data(), pixels.size(), frame);
            res.harness_ok = res.harness_ok && info.result == RenderResult::Ok;
            frame.meta = {t_c, ClockDomain::Simulation, DataSource::Simulated, SampleValidity::Valid, 0};
            frame.frame_id = ++res.frames;
            const TimeContext ctx{t_proc, ClockDomain::Simulation, 0, 1000000};
            const VisualObservation obs = observe_target(frame, ctx, cam, boresight, DetectionConfig{}, ws);
            if (obs.meta.validity == SampleValidity::Valid) {
                ++res.detected;
                naive_ray = obs.direction_body;
                have_naive = true;
            }
            (void)tracker.on_observation(obs, t_proc);
        }
    };

    for (const SensorRecord& rec : log.records) {
        if (rec.kind == RecordKind::Mag) {
            const MagAcquisitionResult m = mag_acq.process(rec.mag);
            if (m.event == AcquisitionEvent::Accepted) {
                est.process_mag(apply_mag_calibration(s.run.mag_calibration, m.sample));
            }
            continue;
        }
        const ImuAcquisitionResult a = imu_acq.process(rec.imu);
        if (a.event != AcquisitionEvent::Accepted) {
            continue;
        }
        const std::uint64_t t = a.sample.meta.timestamp_us;
        deliver_frames_until(t);
        est.process_imu(apply_imu_calibration(s.run.imu_calibration, a.sample));
        // Every estimate goes to the tracker, as in the firmware (Unavailable
        // during initialization is a reference reset with nothing to drop).
        (void)tracker.on_attitude(est.estimate());
        const VisualPointing p = tracker.output(t, boresight);
        if (t < c.evaluate_from_us) {
            continue;
        }
        ++res.outputs;
        const bool covered = t >= c.cover_from_us && t < c.cover_to_us + c.latency_us;
        if (p.state == VisualTrackState::Holding) {
            ++res.holding;
        }
        if (p.state == VisualTrackState::Lost) {
            ++res.lost;
            if (res.first_lost_us == 0) {
                res.first_lost_us = t;
            }
            was_lost = true;
        }
        const bool target_state = p.state == VisualTrackState::Tracking || p.state == VisualTrackState::Holding;
        if ((p.meta.validity == SampleValidity::Valid) != (target_state && p.status == VisualPointingStatus::Ok)) {
            res.consistent = false;
        }
        if (p.meta.validity != SampleValidity::Valid) {
            continue;
        }
        if (was_lost && res.reacquired_us == 0) {
            res.reacquired_us = t;
        }
        ++res.valid;
        Vector3 truth_ray;  // the target ray in body axes at this instant
        if (!try_normalize(rotate_inverse(c.trajectory.at_us(t).body_to_world, scenario_target_world(c, t)),
                           truth_ray)) {
            res.harness_ok = false;
            continue;
        }
        const double err = scenario_angle_deg(p.target_body, truth_ray);
        res.max_err_deg = std::fmax(res.max_err_deg, err);
        if (covered) {
            res.max_err_while_covered_deg = std::fmax(res.max_err_while_covered_deg, err);
        }
        if (t >= c.window_from_us && t < c.window_to_us) {
            res.max_err_window_deg = std::fmax(res.max_err_window_deg, err);
        }
        sum2 += err * err;
        ++nerr;
        if (have_naive) {
            res.max_naive_err_deg = std::fmax(res.max_naive_err_deg, scenario_angle_deg(naive_ray, truth_ray));
        }
    }
    res.rms_err_deg = nerr > 0 ? std::sqrt(sum2 / nerr) : 0.0;
    res.diag = tracker.diagnostics();
    return res;
}

}  // namespace sensing_support
