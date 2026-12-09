// S9 robustness sweeps in simulation (degraded data envelope).
//
// The roadmap's S9 evidence ("illumination, vibration, occlusion and degraded
// data that explains final control behaviour") needs the cube. These sweeps run
// the SAME Sensing code over hypothetical degradations so the cube
// measurements can be placed in a known envelope:
//   A  vision: contrast, illumination, noise, gradient, vignetting, dot size,
//      second dark object (S6 renderer -> S7 detector)
//   B  magnetic disturbance (e.g. wheel motors): estimator heading (S3) and
//      pointing through an occlusion (S8)
//   C  vibration: linear (gimbal shaking) and two-axis angular "coning" (S3)
//   D  degraded data: IMU sample loss/bus errors (S2/S3); camera rate and
//      latency (S8)
// Every amplitude here is HYPOTHETICAL, not a measurement. The sensor models
// have no anti-alias/DLPF filter, so vibration results are pessimistic.
// Checks assert design properties (refuse rather than report wrong values,
// tilt independent of the magnetometer, re-anchoring after occlusion); the
// printed tables are the evidence recorded in Docs/firmware/S9_ROBUSTNESS.md.
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <vector>

#include "adcs/camera_model.hpp"
#include "adcs/deterministic_random.hpp"
#include "adcs/image_frame.hpp"
#include "adcs/rotation_math.hpp"
#include "adcs/simulated_sensors.hpp"
#include "adcs/synthetic_image.hpp"
#include "adcs/target_detection.hpp"
#include "check.hpp"
#include "support/estimation_scenario.hpp"
#include "support/kinematic_trajectory.hpp"
#include "support/sensor_simulation.hpp"
#include "support/visual_scenario.hpp"

using namespace adcs;
using sensing_support::PiecewiseRotation;

namespace {
constexpr double kDeg = kPi / 180.0;

// ---------------------------------------------------------------------------
// A. Vision envelope
// ---------------------------------------------------------------------------

// "Wrong": a reported position more than 3 px (about 2.6 deg, more than the
// +-2 deg hold tolerance) from the true dot centre. With a second dot in the
// image, from BOTH dots (a position between them would be wrong).
constexpr double kWrongPx = 3.0;

struct VisionStats {
    int frames = 0;
    int detected = 0;
    int wrong = 0;
    int picked_other = 0;     // reported the second dot instead of the real one
    int false_positive = 0;   // detected in a frame without the dot
    int no_target_frames = 0;
    double max_err_px = 0.0;
    double max_err_centre_px = 0.0;  // dots within 15 deg of the boresight
    int refusals[8] = {};     // by TargetStatus
};

DetectionWorkspace g_ws;
std::vector<std::uint8_t> g_px(160 * 120);

// second_dot_scale > 0 adds a second dark dot of that relative size.
VisionStats run_vision(const SyntheticScene& base, std::uint64_t seed, int n, double second_dot_scale = 0.0) {
    VisionStats st;
    const CameraModel cam = camera_from_fov(160, 120, 100.0 * kDeg);
    DeterministicRandom r(seed);
    const double margin_px = 8.0 + base.target_angular_radius_rad * cam.intrinsics.fx;
    const double half_h = std::atan((cam.intrinsics.width / 2.0 - margin_px) / cam.intrinsics.fx);
    const double half_v = std::atan((cam.intrinsics.height / 2.0 - margin_px) / cam.intrinsics.fy);
    for (int i = 0; i < n + n / 2; ++i) {
        const bool with_target = i < n;
        SyntheticScene scene = base;
        const Quaternion att = quaternion_from_euler(r.uniform(-0.1, 0.1), r.uniform(-0.1, 0.1), r.uniform(-0.1, 0.1));
        const Vector3 in_body{1.0, std::tan(r.uniform(-half_h, half_h)), std::tan(r.uniform(-half_v, half_v))};
        scene.target_direction_world = rotate(att, in_body);
        if (!with_target) {
            scene.target_direction_world = scale(scene.target_direction_world, -1.0);  // behind the camera
        }
        ImageFrame frame;
        RenderInfo info = render_synthetic_frame(cam, att, scene, r, g_px.data(), g_px.size(), frame);
        double u2 = 0.0;
        const double v2 = 60.0;
        if (second_dot_scale > 0.0) {
            // A second dark object away from the first.
            u2 = info.target_u < 80.0 ? info.target_u + 50.0 : info.target_u - 50.0;
            scene.distractors[0] = {true, u2, v2,
                                    second_dot_scale * base.target_angular_radius_rad * cam.intrinsics.fx,
                                    base.target_level};
            info = render_synthetic_frame(cam, att, scene, r, g_px.data(), g_px.size(), frame);
        }
        CHECK(info.result == RenderResult::Ok);
        frame.meta = {1000, ClockDomain::Monotonic, DataSource::Simulated, SampleValidity::Valid, 0};
        const TargetDetection d = detect_target(frame, DetectionConfig{}, g_ws);
        if (!with_target) {
            ++st.no_target_frames;
            if (d.status == TargetStatus::Detected) {
                ++st.false_positive;
            }
            continue;
        }
        ++st.frames;
        if (d.status == TargetStatus::Detected) {
            ++st.detected;
            const double e = std::hypot(d.u_px - info.target_u, d.v_px - info.target_v);
            st.max_err_px = std::fmax(st.max_err_px, e);
            if (std::atan(std::hypot(in_body.y, in_body.z)) < 15.0 * kDeg) {
                st.max_err_centre_px = std::fmax(st.max_err_centre_px, e);
            }
            const double e2 = second_dot_scale > 0.0 ? std::hypot(d.u_px - u2, d.v_px - v2) : 1e9;
            if (e > kWrongPx && e2 > kWrongPx) {
                ++st.wrong;
            } else if (e > kWrongPx) {
                ++st.picked_other;
            }
        } else {
            const auto k = static_cast<std::size_t>(d.status);
            if (k < 8) {
                ++st.refusals[k];
            }
        }
    }
    return st;
}

const char* status_name(std::size_t k) {
    switch (static_cast<TargetStatus>(k)) {
        case TargetStatus::Detected:
            return "Detected";
        case TargetStatus::NotFound:
            return "NotFound";
        case TargetStatus::LowContrast:
            return "LowContrast";
        case TargetStatus::Ambiguous:
            return "Ambiguous";
        case TargetStatus::TooManyCandidates:
            return "TooManyCandidates";
        case TargetStatus::InvalidFrame:
            return "InvalidFrame";
    }
    return "?";
}

void print_vision(const char* label, const VisionStats& s) {
    int top = -1;
    std::size_t top_k = 0;
    for (std::size_t k = 0; k < 8; ++k) {
        if (s.refusals[k] > top) {
            top = s.refusals[k];
            top_k = k;
        }
    }
    std::printf(
        "  %-34s detected %5.1f %%  max err %.2f px (centre %.2f)  wrong %d  false+ %d/%d  main refusal %s (%d)\n",
        label, 100.0 * s.detected / s.frames, s.max_err_px, s.max_err_centre_px, s.wrong, s.false_positive,
        s.no_target_frames, top > 0 ? status_name(top_k) : "-", top > 0 ? top : 0);
    if (s.picked_other > 0) {
        std::printf("  %-34s reported the OTHER dot in %d frames\n", "", s.picked_other);
    }
}

SyntheticScene nominal_scene() {
    SyntheticScene s;
    s.target_angular_radius_rad = 3.0 * kDeg;
    s.background_level = 200.0;
    s.target_level = 25.0;
    s.noise_std = 3.0;
    s.supersampling = 2;
    return s;
}

void test_vision_envelope() {
    std::printf("A. Vision envelope (160x120, 100 deg HFOV, dot radius 3 deg unless stated; 100 frames + 50 without dot)\n");
    const int n = 100;
    int total_wrong = 0;
    int total_false = 0;
    char label[64];
    auto run = [&](const char* l, const SyntheticScene& sc, double second = 0.0) {
        const VisionStats st = run_vision(sc, 77, n, second);
        print_vision(l, st);
        total_wrong += st.wrong;
        if (second == 0.0) {  // with a second dot, a "dot" IS in the image
            total_false += st.false_positive;
        }
        return st;
    };
    const VisionStats nominal = run("nominal (bg 200, dot 25, noise 3)", nominal_scene());
    CHECK(nominal.detected >= 98 && nominal.max_err_px < 1.0 && nominal.max_err_centre_px < 0.3);
    for (const double dot : {100.0, 140.0, 155.0, 165.0, 175.0}) {
        SyntheticScene s = nominal_scene();
        s.target_level = dot;
        std::snprintf(label, sizeof(label), "contrast %3.0f (dot level %3.0f)", 200.0 - dot, dot);
        const VisionStats st = run(label, s);
        if (200.0 - dot < 40.0) {
            CHECK(st.detected == 0);  // below the configured minimum contrast: refused
        }
    }
    for (const double k : {0.5, 0.3, 0.2, 0.15}) {
        SyntheticScene s = nominal_scene();
        s.background_level *= k;
        s.target_level *= k;
        std::snprintf(label, sizeof(label), "dim light x%.2f (bg %.0f)", k, s.background_level);
        run(label, s);
    }
    {
        SyntheticScene s = nominal_scene();
        s.background_level = 255.0;  // over-exposed background (clipped)
        s.target_level = 60.0;
        run("over-exposed (bg 255, dot 60)", s);
    }
    for (const double noise : {8.0, 15.0, 25.0, 40.0}) {
        SyntheticScene s = nominal_scene();
        s.noise_std = noise;
        std::snprintf(label, sizeof(label), "noise std %.0f", noise);
        run(label, s);
    }
    for (const double g : {0.3, 0.6, 1.0, 1.5}) {
        SyntheticScene s = nominal_scene();
        s.gradient_u = g;
        s.gradient_v = 0.5 * g;
        std::snprintf(label, sizeof(label), "gradient %.1f /px (side light)", g);
        run(label, s);
    }
    for (const double v : {0.3, 0.6, 0.9}) {
        SyntheticScene s = nominal_scene();
        s.vignetting = v;
        std::snprintf(label, sizeof(label), "vignetting %.1f", v);
        run(label, s);
    }
    for (const double rad : {1.0, 1.5, 2.0, 6.0, 10.0, 15.0}) {
        SyntheticScene s = nominal_scene();
        s.target_angular_radius_rad = rad * kDeg;
        std::snprintf(label, sizeof(label), "dot radius %.1f deg", rad);
        (void)run(label, s);
    }
    {
        // Two similar dots: refused (Ambiguous) or the clearly better one,
        // never a position between them. With the real dot out of view, the
        // other dark dot IS reported (the detector cannot tell): counted as
        // false+ here and recorded as a test set-up requirement in S9.
        const VisionStats same = run("second dark dot, same size", nominal_scene(), 1.0);
        const VisionStats larger = run("second dark dot, 30 % larger", nominal_scene(), 1.3);
        CHECK(same.refusals[static_cast<std::size_t>(TargetStatus::Ambiguous)] > 0);
        CHECK(larger.picked_other > 0);  // a known limitation, recorded in the S9 document
        CHECK(same.false_positive == same.no_target_frames && larger.false_positive == larger.no_target_frames);
    }
    // Design property: degraded images are refused, never reported wrongly.
    CHECK(total_wrong == 0);
    CHECK(total_false == 0);
}

// ---------------------------------------------------------------------------
// B. Magnetic disturbance
// ---------------------------------------------------------------------------

// Adds a field (body axes, tesla) to every magnetometer reading from `from_us`
// on, like a motor or current switched on next to the sensor; with ramp_us > 0
// it grows linearly to its full value over that time (a motor speeding up).
void add_mag_disturbance(sensing_support::SensorLog& log, const Vector3& field_body_T, std::uint64_t from_us,
                         std::uint64_t ramp_us = 0) {
    const Vector3 in_sensor = rotate_inverse(sensing_support::level2_mag_mount(), field_body_T);
    for (sensing_support::SensorRecord& rec : log.records) {
        if (rec.kind == sensing_support::RecordKind::Mag && rec.mag.timestamp_us >= from_us &&
            rec.mag.status == RawReadStatus::Ok) {
            const double k = ramp_us == 0 ? 1.0
                                          : std::fmin(1.0, static_cast<double>(rec.mag.timestamp_us - from_us) /
                                                               static_cast<double>(ramp_us));
            rec.mag.field_T = add(rec.mag.field_T, scale(in_sensor, k));
        }
    }
}

void test_magnetic_disturbance_estimator() {
    std::printf("B1. Magnetic disturbance on body +Y (horizontal, across the field) from t = 30 s; cube at rest\n");
    const double bh_uT = 45.0 * std::cos(55.0 * kDeg);
    const double cases[][2] = {{0.0, 0.0}, {1.0, 0.0}, {2.0, 0.0}, {5.0, 0.0}, {10.0, 0.0}, {20.0, 0.0}, {10.0, 30.0}};
    for (const auto& cs : cases) {
        const double m_uT = cs[0];
        const std::uint64_t ramp_us = static_cast<std::uint64_t>(cs[1] * 1e6);
        const std::uint64_t end_us = 90000000;
        sensing_support::Level2Setup s = sensing_support::make_level2_setup(31, 0, end_us);
        PiecewiseRotation traj(quaternion_from_euler(0.02, -0.03, 0.4));
        traj.rest(90.0);
        const sensing_support::TruthSource truth = [&](std::uint64_t t, SensorTruth& out) {
            if (t > end_us) {
                return false;
            }
            out = traj.at_us(t);
            return true;
        };
        sensing_support::SensorLog log = sensing_support::simulate_sensors(s.sim, truth);
        add_mag_disturbance(log, {0.0, m_uT * 1e-6, 0.0}, 30000000, ramp_us);
        s.run.evaluation_start_us = 25000000;
        const sensing_support::EstimationRunResult r = sensing_support::run_estimation(s.run, log, truth, true);
        double heading_before = 0.0;
        double heading_end = 0.0;
        double heading_max = 0.0;
        double t_half = -1.0;
        for (const sensing_support::ErrorRow& row : r.rows) {
            if (row.t_us < 30000000) {
                heading_before = row.heading_deg;
            } else {
                heading_end = row.heading_deg;
                heading_max = std::fmax(heading_max, std::fabs(row.heading_deg - heading_before));
            }
        }
        const double expected = std::atan(m_uT / bh_uT) / kDeg;
        for (const sensing_support::ErrorRow& row : r.rows) {
            if (row.t_us >= 30000000 && t_half < 0.0 && m_uT > 0.0 &&
                std::fabs(row.heading_deg - heading_before) >= 0.5 * expected) {
                t_half = static_cast<double>(row.t_us - 30000000) * 1e-6;
            }
        }
        std::printf(
            "  %4.0f uT%s: heading shift at 90 s %6.2f deg (max %6.2f; atan(m/Bh) = %5.2f), half-way after %5.1f s, "
            "max tilt %.2f deg, mag updates %u, rejected gate %u magnitude %u dip %u, invalid %u\n",
            m_uT, ramp_us > 0 ? " ramped over 30 s" : "", heading_end - heading_before, heading_max, expected, t_half,
            r.max_tilt_deg,
            r.diagnostics.mag_updates, r.diagnostics.mag_rejected_gate, r.diagnostics.mag_rejected_magnitude,
            r.diagnostics.mag_rejected_dip, r.invalid_after_start);
        // The magnetometer update acts on heading; tilt moves only through the
        // filter's cross-covariance (a few % of the heading shift).
        CHECK(r.max_tilt_deg < 1.0);
        if (m_uT == 0.0) {
            CHECK(std::fabs(heading_end - heading_before) < 0.5);
        }
        if (ramp_us > 0) {
            // A slowly growing disturbance is not gated: the heading follows it.
            CHECK(std::fabs(heading_end - heading_before) > 0.8 * expected);
        }
    }
}

void test_magnetic_disturbance_during_occlusion() {
    std::printf("B2. The same disturbance switched on when the camera is covered (18-20 s), cube turning 10 deg\n");
    for (const double m_uT : {0.0, 2.0, 5.0, 10.0}) {
        sensing_support::VisualScenarioConfig c;
        c.trajectory = PiecewiseRotation(quaternion_from_rotation_vector({0.0, 0.0, 5.0 * kDeg}));
        c.trajectory.rest(18.0).slew({0, 0, 1}, -10.0 * kDeg, 10.0 * kDeg, 20.0 * kDeg).rest(6.0);
        c.cover_from_us = 18000000;
        c.cover_to_us = 20000000;
        c.window_from_us = 20500000;  // after re-acquisition
        c.window_to_us = 25500000;
        c.modify_log = [m_uT](sensing_support::SensorLog& log) {
            add_mag_disturbance(log, {0.0, m_uT * 1e-6, 0.0}, 18000000);
        };
        const sensing_support::VisualScenarioResult r = sensing_support::run_visual_scenario(c);
        std::printf("  %4.0f uT: max pointing error while covered %.2f deg, after re-acquisition %.2f deg, losses %u\n",
                    m_uT, r.max_err_while_covered_deg, r.max_err_window_deg, r.diag.losses);
        CHECK(r.harness_ok && r.consistent && r.diag.losses == 0);
        // Design property: once the dot is seen again the memory is re-anchored,
        // so a heading bias of the estimator does not stay in the pointing.
        CHECK(r.max_err_window_deg < 0.5);
    }
}

// ---------------------------------------------------------------------------
// C. Vibration
// ---------------------------------------------------------------------------

struct VibrationResult {
    sensing_support::EstimationRunResult run;
};

// Rest attitude plus (a) a sinusoidal linear acceleration of the rotation
// centre along world X, (b) two-axis angular vibration in quadrature
// (coning): q = q0 * Rx(a sin wt) * Ry(a (cos wt - 1)).
// s3_behaviour: both S9 vibration time constants set to 0 (the S3 estimator).
sensing_support::EstimationRunResult run_vibration(double lin_amp_m_s2, double lin_hz, double ang_amp_rad,
                                                   double ang_hz, bool mag_off_after_init, bool s3_behaviour = false) {
    const std::uint64_t end_us = 75000000;
    sensing_support::Level2Setup s = sensing_support::make_level2_setup(41, 0, end_us);
    if (s3_behaviour) {
        s.run.estimator.accel_scatter_time_constant_s = 0.0;
        s.run.estimator.accel_rate_filter_time_constant_s = 0.0;
    }
    const Quaternion q0 = quaternion_from_euler(0.02, -0.03, 0.4);
    const double wl = 2.0 * kPi * lin_hz;
    const double wa = 2.0 * kPi * ang_hz;
    const sensing_support::TruthSource truth = [&](std::uint64_t t_us, SensorTruth& out) {
        if (t_us > end_us) {
            return false;
        }
        const double t = 1e-6 * static_cast<double>(t_us);
        // Vibration starts after the stationary initialization (from 10 s).
        const double on = t >= 10.0 ? 1.0 : 0.0;
        const double a = on * ang_amp_rad;
        const double tx = a * std::sin(wa * t);
        const double ty = a * (std::cos(wa * t) - 1.0);
        const double dtx = a * wa * std::cos(wa * t);
        const double dty = -a * wa * std::sin(wa * t);
        const Quaternion qx = quaternion_from_rotation_vector({tx, 0.0, 0.0});
        const Quaternion qy = quaternion_from_rotation_vector({0.0, ty, 0.0});
        out = SensorTruth{};
        out.timestamp_us = t_us;
        out.body_to_world = multiply(q0, multiply(qx, qy));
        // omega_body = Ry^T (dtx X) + dty Y   (exact for this composition)
        out.body_rate_rad_s = add(rotate_inverse(qy, {dtx, 0.0, 0.0}), Vector3{0.0, dty, 0.0});
        out.pivot_accel_world_m_s2 = {on * lin_amp_m_s2 * std::sin(wl * t), 0.0, 0.0};
        return true;  // lever arm is zero in this setup: angular acceleration not needed
    };
    const sensing_support::SensorLog log = sensing_support::simulate_sensors(s.sim, truth);
    s.run.evaluation_start_us = 15000000;
    if (mag_off_after_init) {
        s.run.mag_off_from_us = 15000000;
    }
    return sensing_support::run_estimation(s.run, log, truth);
}

void test_vibration() {
    std::printf("C1. Linear vibration of the gimbal centre along world X (no sensor DLPF: pessimistic)\n");
    for (const double hz : {5.0, 50.0}) {
        for (const double amp : {0.0, 0.5, 2.0, 5.0}) {
            const sensing_support::EstimationRunResult r = run_vibration(amp, hz, 0.0, 50.0, false);
            std::printf(
                "  %4.0f Hz %4.1f m/s2: max tilt %.2f deg, max total %.2f deg, accel updates %u rejected magnitude %u "
                "gate %u, invalid %u\n",
                hz, amp, r.max_tilt_deg, r.max_total_deg, r.diagnostics.accel_updates,
                r.diagnostics.accel_rejected_magnitude, r.diagnostics.accel_rejected_gate, r.invalid_after_start);
            CHECK(r.initialized && r.invalid_after_start == 0);
            // With the scatter-based accelerometer noise, vibration is averaged,
            // not gated selectively.
            CHECK(r.max_tilt_deg < 0.5);
        }
    }
    {
        // The same 5 Hz, 2 m/s2 case with the S3 estimator (both S9 time constants 0).
        const sensing_support::EstimationRunResult r = run_vibration(2.0, 5.0, 0.0, 50.0, false, true);
        std::printf("     5 Hz  2.0 m/s2, S3 behaviour: max tilt %.2f deg while Valid (invalid %u), accel rejected gate %u\n",
                    r.max_tilt_deg, r.invalid_after_start, r.diagnostics.accel_rejected_gate);
        CHECK(r.max_tilt_deg > 2.0 && r.invalid_after_start == 0);  // overconfident: the defect S9 removes
    }
    std::printf("C2. Two-axis angular vibration (coning) at 50 Hz, magnetometer off after 15 s: heading drift\n");
    double baseline = 0.0;
    double previous = 0.0;
    for (const double amp_deg : {0.0, 0.05, 0.1, 0.2}) {
        const sensing_support::EstimationRunResult r = run_vibration(0.0, 5.0, amp_deg * kDeg, 50.0, true);
        const double a = amp_deg * kDeg;
        const double classic = 0.5 * a * a * 2.0 * kPi * 50.0 / kDeg * 60.0;  // 0.5 a^2 w, deg/min
        if (amp_deg == 0.0) {
            baseline = r.heading_drift_deg_per_min;
        }
        const double change = std::fabs(r.heading_drift_deg_per_min - baseline);
        std::printf(
            "  %.2f deg: heading drift %6.2f deg/min (change %5.2f; 0.5 a^2 w = %5.2f), max tilt %.2f deg, "
            "invalid %u\n",
            amp_deg, r.heading_drift_deg_per_min, change, classic, r.max_tilt_deg, r.invalid_after_start);
        CHECK(r.initialized);
        CHECK(r.max_tilt_deg < 1.0);  // accelerometer updates continue (low-passed rate gate)
        if (amp_deg == 0.0) {
            CHECK(std::fabs(r.heading_drift_deg_per_min) < 2.0);
        }
        // Coning drift grows with the amplitude (a real effect of the model).
        CHECK(change >= previous - 0.1);
        previous = change;
        if (amp_deg == 0.2) {
            CHECK(change > 1.0);
        }
    }
    {
        const sensing_support::EstimationRunResult r = run_vibration(0.0, 5.0, 0.2 * kDeg, 50.0, true, true);
        std::printf("  0.20 deg, S3 behaviour: max tilt %.2f deg, accel rejected rate %u, invalid %u\n", r.max_tilt_deg,
                    r.diagnostics.accel_rejected_rate, r.invalid_after_start);
        CHECK(r.max_tilt_deg > 2.0);  // no tilt correction while the instantaneous rate exceeds the gate
    }
}

// ---------------------------------------------------------------------------
// D. Degraded data
// ---------------------------------------------------------------------------

void test_imu_sample_loss() {
    std::printf("D1. IMU sample loss and bus errors (magnetometer on), 60 s with slews\n");
    const double cases[][2] = {{0.005, 0.002}, {0.05, 0.02}, {0.2, 0.05}, {0.4, 0.1}};
    for (const auto& cs : cases) {
        const std::uint64_t end_us = 60000000;
        sensing_support::Level2Setup s = sensing_support::make_level2_setup(51, 0, end_us);
        s.sim.imu_schedule.drop_probability = cs[0];
        s.sim.imu_schedule.bus_error_probability = cs[1];
        PiecewiseRotation traj(quaternion_from_euler(0.02, -0.03, 0.4));
        traj.rest(12.0).slew({0, 0, 1}, 60.0 * kDeg, 30.0 * kDeg, 60.0 * kDeg).rest(5.0);
        traj.slew({0, 1, 0}, 20.0 * kDeg, 20.0 * kDeg, 40.0 * kDeg).rest(5.0);
        traj.slew({0, 0, 1}, -90.0 * kDeg, 30.0 * kDeg, 60.0 * kDeg).rest(40.0);
        const sensing_support::TruthSource truth = [&](std::uint64_t t, SensorTruth& out) {
            if (t > end_us) {
                return false;
            }
            out = traj.at_us(t);
            return true;
        };
        const sensing_support::SensorLog log = sensing_support::simulate_sensors(s.sim, truth);
        s.run.evaluation_start_us = 12000000;
        const sensing_support::EstimationRunResult r = sensing_support::run_estimation(s.run, log, truth);
        if (r.diagnostics.reinitializations == 0) {
            std::printf("  drop %4.1f %% bus error %4.1f %%: max error %.2f deg (rms %.2f), gaps %u, bus errors %u, "
                        "reinit 0, invalid %u\n",
                        100.0 * cs[0], 100.0 * cs[1], r.max_total_deg, r.rms_total_deg, r.imu_counters.gaps,
                        r.imu_counters.bus_errors, r.invalid_after_start);
        } else {
            // A gyro gap longer than max_gyro_interval_us re-initializes: the
            // world frame is redefined, so errors against the first alignment
            // are meaningless (S8 sees an Unavailable estimate: reference reset).
            std::printf("  drop %4.1f %% bus error %4.1f %%: re-initialized %u times (gyro gaps > %.0f ms), gaps %u\n",
                        100.0 * cs[0], 100.0 * cs[1], r.diagnostics.reinitializations,
                        static_cast<double>(s.run.estimator.max_gyro_interval_us) * 1e-3, r.imu_counters.gaps);
        }
        CHECK(r.initialized);
        if (cs[0] <= 0.2) {
            CHECK(r.diagnostics.reinitializations == 0 && r.max_total_deg < 2.0);
        }
    }
}

void test_camera_rate_and_latency() {
    std::printf("D2. Camera rate and latency (S8 pointing information during the nudge trajectory)\n");
    const std::uint64_t cases[][2] = {{50000, 100000}, {100000, 100000}, {200000, 100000},
                                      {50000, 200000}, {50000, 300000}, {100000, 300000}};
    double prev_naive = 0.0;
    for (const auto& cs : cases) {
        sensing_support::VisualScenarioConfig c;
        PiecewiseRotation tr(quaternion_from_rotation_vector({0.0, 0.0, -30.0 * kDeg}));
        tr.rest(16.0);
        tr.slew({0, 0, 1}, 30.0 * kDeg, 40.0 * kDeg, 80.0 * kDeg);
        tr.rest(2.0);
        tr.slew({0, 0, 1}, 20.0 * kDeg, 100.0 * kDeg, 600.0 * kDeg);
        tr.slew({0, 0, 1}, -20.0 * kDeg, 30.0 * kDeg, 60.0 * kDeg);
        tr.rest(3.0);
        c.trajectory = tr;
        c.frame_period_us = cs[0];
        c.latency_us = cs[1];
        const sensing_support::VisualScenarioResult r = sensing_support::run_visual_scenario(c);
        std::printf(
            "  %4.1f fps, latency %3.0f ms: valid %5.1f %%, max error %.2f deg, raw late ray %5.2f deg, holding %u, "
            "losses %u\n",
            1e6 / static_cast<double>(cs[0]), static_cast<double>(cs[1]) * 1e-3, 100.0 * r.valid / r.outputs,
            r.max_err_deg, r.max_naive_err_deg, r.holding, r.diag.losses);
        CHECK(r.harness_ok && r.consistent);
        CHECK(r.diag.losses == 0);
        prev_naive = std::fmax(prev_naive, r.max_naive_err_deg);
    }
    CHECK(prev_naive > 5.0);
}

}  // namespace

int main() {
    test_vision_envelope();
    test_magnetic_disturbance_estimator();
    test_magnetic_disturbance_during_occlusion();
    test_vibration();
    test_imu_sample_loss();
    test_camera_rate_and_latency();
    return finish("sensing.robustness");
}
