// S7 target detection and visual observation: parity with the simulator's own
// renderer/detector/camera, detection rate and accuracy over randomized
// synthetic frames, refusals (no target, two targets, border, low contrast,
// texture, occlusion, capacity), observation validity and error signs.
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <string>
#include <vector>

#include "adcs/camera_model.hpp"
#include "adcs/deterministic_random.hpp"
#include "adcs/image_frame.hpp"
#include "adcs/rotation_math.hpp"
#include "adcs/synthetic_image.hpp"
#include "adcs/target_detection.hpp"
#include "adcs/visual_observation.hpp"
#include "check.hpp"
#include "support/pgm_image.hpp"

using namespace adcs;

namespace {
constexpr double kDeg = kPi / 180.0;

struct DetectionGolden {
    double target[3];
    double u;
    double v;
    int area;
    double ray[3];
};

#include "golden_detection.inc"

DetectionWorkspace g_ws;  // ~20 kB: static, as on the ESP32

ImageFrame frame_over(std::vector<std::uint8_t>& px, std::uint16_t w, std::uint16_t h, std::uint64_t t = 1000,
                      std::uint32_t id = 1) {
    ImageFrame f;
    f.meta = {t, ClockDomain::Monotonic, DataSource::Simulated, SampleValidity::Valid, 0};
    f.frame_id = id;
    f.width = w;
    f.height = h;
    f.stride_bytes = w;
    f.pixels = px.data();
    return f;
}

TimeContext ctx(std::uint64_t now) { return {now, ClockDomain::Monotonic, 0, 500000}; }

// The simulator's render_virtual_point rule, reproduced exactly (identity attitude).
std::vector<std::uint8_t> python_style_frame(const Vector3& target_body) {
    std::vector<std::uint8_t> px(160 * 120, 255);
    const double focal = 160.0 / (2.0 * std::tan(100.0 * kDeg / 2.0));
    const double x = (160.0 - 1.0) / 2.0 - focal * target_body.y / target_body.x;
    const double y = (120.0 - 1.0) / 2.0 - focal * target_body.z / target_body.x;
    if (4.0 <= x && x < 156.0 && 4.0 <= y && y < 116.0) {
        for (int row = static_cast<int>(y) - 4; row < static_cast<int>(y) + 5; ++row) {
            for (int col = static_cast<int>(x) - 4; col < static_cast<int>(x) + 5; ++col) {
                if ((col - x) * (col - x) + (row - y) * (row - y) <= 3.5 * 3.5) {
                    px[static_cast<std::size_t>(row * 160 + col)] = 0;
                }
            }
        }
    }
    return px;
}

void test_parity_with_simulator() {
    const CameraModel cam = camera_from_fov(160, 120, 100.0 * kDeg);
    int n = 0;
    for (const DetectionGolden& g : kDetectionGolden) {
        std::vector<std::uint8_t> px = python_style_frame({g.target[0], g.target[1], g.target[2]});
        const TargetDetection d = detect_target(frame_over(px, 160, 120), DetectionConfig{}, g_ws);
        CHECK(d.status == TargetStatus::Detected);
        CHECK(std::fabs(d.u_px - g.u) < 1e-12 && std::fabs(d.v_px - g.v) < 1e-12);
        CHECK(static_cast<int>(d.area_px) == g.area);
        Vector3 ray;
        CHECK(pixel_to_body_ray(cam, d.u_px, d.v_px, ray));
        CHECK(norm(sub(ray, {g.ray[0], g.ray[1], g.ray[2]})) < 1e-12);
        ++n;
    }
    CHECK(n == 20);
}

struct RandomFrame {
    SyntheticScene scene;
    Quaternion attitude;
};

RandomFrame random_frame(DeterministicRandom& r, const CameraModel& cam, bool with_target = true) {
    RandomFrame rf;
    rf.attitude = quaternion_from_euler(r.uniform(-0.1, 0.1), r.uniform(-0.1, 0.1), r.uniform(-0.1, 0.1));
    // Target somewhere inside the field of view (margin of a few dot radii).
    const double half_h = std::atan((cam.intrinsics.width / 2.0 - 20.0) / cam.intrinsics.fx);
    const double half_v = std::atan((cam.intrinsics.height / 2.0 - 20.0) / cam.intrinsics.fy);
    const Vector3 in_body{1.0, std::tan(r.uniform(-half_h, half_h)), std::tan(r.uniform(-half_v, half_v))};
    rf.scene.target_direction_world = rotate(rf.attitude, in_body);
    if (!with_target) {
        rf.scene.target_direction_world = scale(rf.scene.target_direction_world, -1.0);  // behind the camera
    }
    rf.scene.target_angular_radius_rad = r.uniform(0.6, 1.5) * kDeg;
    rf.scene.background_level = r.uniform(150.0, 230.0);
    rf.scene.target_level = r.uniform(10.0, 60.0);
    rf.scene.gradient_u = r.uniform(-0.15, 0.15);
    rf.scene.gradient_v = r.uniform(-0.15, 0.15);
    rf.scene.vignetting = r.uniform(0.0, 0.3);
    rf.scene.noise_std = r.uniform(0.0, 8.0);
    return rf;
}

// Hand-made images with exactly known levels, components and centroids.
void test_exact_constructed_images() {
    // (a) Levels: 30 % of the pixels at 100, 70 % at 200, a 3x3 dot at 0.
    //     B = median = 200, D = 0 (darkest min_area/2 = 2 pixels), T = 100.
    {
        std::vector<std::uint8_t> px(100 * 50, 200);
        for (int v = 0; v < 15; ++v) {
            for (int u = 0; u < 100; ++u) {
                px[static_cast<std::size_t>(v * 100 + u)] = 100;
            }
        }
        for (int v = 30; v < 33; ++v) {
            for (int u = 40; u < 43; ++u) {
                px[static_cast<std::size_t>(v * 100 + u)] = 0;
            }
        }
        const TargetDetection d = detect_target(frame_over(px, 100, 50), DetectionConfig{}, g_ws);
        CHECK(d.background_level == 200.0 && d.dark_level == 0.0 && d.threshold == 100.0);
        CHECK(d.status == TargetStatus::Detected && d.area_px == 9);
        CHECK(std::fabs(d.u_px - 41.0) < 1e-12 && std::fabs(d.v_px - 31.0) < 1e-12);
    }
    // (b) Weighted centroid: columns at 0 / 50 / 90 inside the blob, T = 100,
    //     weights 100 / 50 / 10 -> u = (100*10 + 50*11 + 10*12) / 160.
    {
        std::vector<std::uint8_t> px(40 * 40, 200);
        const std::uint8_t cols[3] = {0, 50, 90};
        for (int v = 20; v < 23; ++v) {
            for (int k = 0; k < 3; ++k) {
                px[static_cast<std::size_t>(v * 40 + 10 + k)] = cols[k];
            }
        }
        const TargetDetection d = detect_target(frame_over(px, 40, 40), DetectionConfig{}, g_ws);
        CHECK(d.status == TargetStatus::Detected && d.threshold == 100.0);
        CHECK(std::fabs(d.u_px - (100.0 * 10 + 50.0 * 11 + 10.0 * 12) / 160.0) < 1e-12);
        CHECK(std::fabs(d.v_px - 21.0) < 1e-12);
    }
    // (c) 8-connectivity: a 5x5 checkerboard of dark pixels touches only
    //     diagonally -> ONE component of 13 pixels.
    {
        std::vector<std::uint8_t> px(40 * 40, 200);
        for (int v = 0; v < 5; ++v) {
            for (int u = 0; u < 5; ++u) {
                if ((u + v) % 2 == 0) {
                    px[static_cast<std::size_t>((10 + v) * 40 + 10 + u)] = 0;
                }
            }
        }
        DetectionConfig loose;
        loose.min_fill = 0.0;
        const TargetDetection d = detect_target(frame_over(px, 40, 40), loose, g_ws);
        CHECK(d.components == 1);
        CHECK(d.status == TargetStatus::Detected && d.area_px == 13);
        CHECK(std::fabs(d.u_px - 12.0) < 1e-12 && std::fabs(d.v_px - 12.0) < 1e-12);
    }
    // (d) Union of labels: a "U" (two bars joined at the bottom) starts as two
    //     runs with different labels that merge later; nothing may be lost.
    {
        std::vector<std::uint8_t> px(40 * 40, 200);
        for (int v = 10; v < 16; ++v) {
            px[static_cast<std::size_t>(v * 40 + 10)] = 0;
            px[static_cast<std::size_t>(v * 40 + 11)] = 0;
            px[static_cast<std::size_t>(v * 40 + 14)] = 0;
            px[static_cast<std::size_t>(v * 40 + 15)] = 0;
        }
        for (int u = 10; u < 16; ++u) {
            px[static_cast<std::size_t>(16 * 40 + u)] = 0;
        }
        DetectionConfig loose;
        loose.min_fill = 0.0;
        const TargetDetection d = detect_target(frame_over(px, 40, 40), loose, g_ws);
        CHECK(d.components == 1 && d.area_px == 30);
        // Centroid: 24 bar pixels at u = 10,11,14,15 (rows 10..15) + 6 bottom pixels.
        const double u_expected = (6.0 * (10 + 11 + 14 + 15) + (10 + 11 + 12 + 13 + 14 + 15)) / 30.0;
        const double v_expected = (4.0 * (10 + 11 + 12 + 13 + 14 + 15) + 6.0 * 16) / 30.0;
        CHECK(std::fabs(d.u_px - u_expected) < 1e-12 && std::fabs(d.v_px - v_expected) < 1e-12);
    }
}

void test_detection_rate_and_accuracy() {
    const CameraModel cam = camera_from_fov(320, 240, 60.0 * kDeg);
    std::vector<std::uint8_t> px(320 * 240);
    DeterministicRandom r(7);
    int detected = 0;
    double sum2 = 0.0;
    double worst_px = 0.0;
    double worst_angle = 0.0;
    const int frames = 1000;
    for (int i = 0; i < frames; ++i) {
        const RandomFrame rf = random_frame(r, cam);
        ImageFrame f;
        const RenderInfo info = render_synthetic_frame(cam, rf.attitude, rf.scene, r, px.data(), px.size(), f);
        CHECK(info.result == RenderResult::Ok);
        f.meta = {1000, ClockDomain::Monotonic, DataSource::Simulated, SampleValidity::Valid, 0};
        Vector3 boresight;
        (void)boresight_body(cam, boresight);
        const VisualObservation o = observe_target(f, ctx(1000), cam, boresight, DetectionConfig{}, g_ws);
        if (o.status != TargetStatus::Detected) {
            continue;
        }
        ++detected;
        const double e = std::hypot(o.u_px - info.target_u, o.v_px - info.target_v);
        sum2 += e * e;
        worst_px = std::fmax(worst_px, e);
        const Vector3 truth_body = rotate_inverse(rf.attitude, rf.scene.target_direction_world);
        Vector3 tb;
        (void)try_normalize(truth_body, tb);
        worst_angle = std::fmax(worst_angle, std::acos(std::fmin(1.0, dot(o.direction_body, tb))));
    }
    const double rate = static_cast<double>(detected) / frames;
    std::printf("synthetic 320x240, 60 deg: detected %d of %d (%.1f %%), centroid rms %.3f px, max %.3f px, max ray "
                "error %.4f deg\n",
                detected, frames, 100.0 * rate, std::sqrt(sum2 / detected), worst_px, worst_angle / kDeg);
    CHECK(rate >= 0.995);  // Level 4 asks > 98 % on the real demonstration
    CHECK(std::sqrt(sum2 / detected) < 0.2);
    CHECK(worst_px < 0.6);
    CHECK(worst_angle < 0.1 * kDeg);
}

void test_no_false_detections() {
    const CameraModel cam = camera_from_fov(320, 240, 60.0 * kDeg);
    std::vector<std::uint8_t> px(320 * 240);
    DeterministicRandom r(8);
    // Strong gradients, vignetting and noise without any dot: the result must
    // never be Detected (or Ambiguous); LowContrast, NotFound and
    // TooManyCandidates are all "no target".
    int detected = 0;
    int by_status[6] = {0, 0, 0, 0, 0, 0};
    for (int i = 0; i < 300; ++i) {
        const RandomFrame rf = random_frame(r, cam, false);
        ImageFrame f;
        (void)render_synthetic_frame(cam, rf.attitude, rf.scene, r, px.data(), px.size(), f);
        const TargetDetection d = detect_target(f, DetectionConfig{}, g_ws);
        detected += d.status == TargetStatus::Detected ? 1 : 0;
        ++by_status[static_cast<int>(d.status)];
        CHECK(d.status == TargetStatus::LowContrast || d.status == TargetStatus::NotFound ||
              d.status == TargetStatus::TooManyCandidates);
    }
    std::printf("300 frames without a dot: Detected %d, NotFound %d, LowContrast %d, TooManyCandidates %d\n",
                by_status[0], by_status[1], by_status[3], by_status[4]);
    CHECK(detected == 0);
    // The same frames WITHOUT the local-contrast check would produce false
    // detections: the check is what prevents them.
    DeterministicRandom r2(8);
    DetectionConfig weak;
    weak.min_local_contrast = 1.0;
    int weak_detected = 0;
    for (int i = 0; i < 300; ++i) {
        const RandomFrame rf = random_frame(r2, cam, false);
        ImageFrame f;
        (void)render_synthetic_frame(cam, rf.attitude, rf.scene, r2, px.data(), px.size(), f);
        weak_detected += detect_target(f, weak, g_ws).status == TargetStatus::Detected ? 1 : 0;
    }
    std::printf("same frames with min_local_contrast = 1: Detected %d (false)\n", weak_detected);
    CHECK(weak_detected > 0);
}

void test_refusals() {
    const CameraModel cam = camera_from_fov(320, 240, 60.0 * kDeg);
    std::vector<std::uint8_t> px(320 * 240);
    DeterministicRandom r(9);
    SyntheticScene s;
    s.target_direction_world = {1.0, 0.0, 0.0};
    s.target_angular_radius_rad = 1.0 * kDeg;
    ImageFrame f;
    // Two dots of equal size: Ambiguous, never a guess.
    SyntheticScene two = s;
    two.distractors[0] = {true, 60.0, 60.0, cam.intrinsics.fx * std::tan(1.0 * kDeg), 20.0};
    (void)render_synthetic_frame(cam, Quaternion::identity(), two, r, px.data(), px.size(), f);
    CHECK(detect_target(f, DetectionConfig{}, g_ws).status == TargetStatus::Ambiguous);
    // A smaller dark spot (shadow) does not prevent the detection.
    SyntheticScene shadow = s;
    shadow.distractors[0] = {true, 60.0, 60.0, 2.5, 20.0};
    (void)render_synthetic_frame(cam, Quaternion::identity(), shadow, r, px.data(), px.size(), f);
    const TargetDetection d = detect_target(f, DetectionConfig{}, g_ws);
    CHECK(d.status == TargetStatus::Detected && std::fabs(d.u_px - cam.intrinsics.cx) < 0.1);
    CHECK(d.candidates == 2 && d.confidence < 1.0 && d.confidence > 0.3);
    // Dot cut by the image border: refused (centroid would be biased).
    SyntheticScene edge = s;
    edge.target_direction_world = {1.0, -std::tan(29.99 * kDeg), 0.0};
    (void)render_synthetic_frame(cam, Quaternion::identity(), edge, r, px.data(), px.size(), f);
    CHECK(detect_target(f, DetectionConfig{}, g_ws).status == TargetStatus::NotFound);
    DetectionConfig allow = DetectionConfig{};
    allow.reject_border_contact = false;
    CHECK(detect_target(f, allow, g_ws).status == TargetStatus::Detected);
    // Low contrast (faded print / glare).
    SyntheticScene faded = s;
    faded.background_level = 120.0;
    faded.target_level = 95.0;
    (void)render_synthetic_frame(cam, Quaternion::identity(), faded, r, px.data(), px.size(), f);
    CHECK(detect_target(f, DetectionConfig{}, g_ws).status == TargetStatus::LowContrast);
    // Camera covered by a hand (dark occluder over everything): no detection.
    SyntheticScene covered = s;
    covered.occluder = {true, 0.0, 0.0, 319.0, 239.0, 30.0};
    covered.noise_std = 3.0;
    (void)render_synthetic_frame(cam, Quaternion::identity(), covered, r, px.data(), px.size(), f);
    CHECK(detect_target(f, DetectionConfig{}, g_ws).status != TargetStatus::Detected);
    // Large dark object (more than 4 % of the image) is not a target.
    SyntheticScene big = s;
    big.target_angular_radius_rad = 8.0 * kDeg;
    (void)render_synthetic_frame(cam, Quaternion::identity(), big, r, px.data(), px.size(), f);
    CHECK(detect_target(f, DetectionConfig{}, g_ws).status == TargetStatus::NotFound);
    // Capacity: more separate dark spots than the workspace holds.
    std::vector<std::uint8_t> many(320 * 240, 200);
    for (int k = 0; k < 300; ++k) {
        const int u = 2 + (k % 50) * 6;
        const int v = 2 + (k / 50) * 6;
        many[static_cast<std::size_t>(v * 320 + u)] = 0;
        many[static_cast<std::size_t>(v * 320 + u + 1)] = 0;
    }
    CHECK(detect_target(frame_over(many, 320, 240), DetectionConfig{}, g_ws).status == TargetStatus::TooManyCandidates);
    // Too many runs in one row.
    std::vector<std::uint8_t> stripes(640 * 8, 200);
    for (int u = 0; u < 640; u += 2) {
        stripes[static_cast<std::size_t>(3 * 640 + u)] = 0;
    }
    CHECK(detect_target(frame_over(stripes, 640, 8), DetectionConfig{}, g_ws).status ==
          TargetStatus::TooManyCandidates);
    // Invalid frame and invalid configuration.
    ImageFrame bad = frame_over(px, 320, 240);
    bad.pixels = nullptr;
    CHECK(detect_target(bad, DetectionConfig{}, g_ws).status == TargetStatus::InvalidFrame);
    DetectionConfig bad_cfg;
    bad_cfg.threshold_fraction = 1.0;
    CHECK(!detection_config_ok(bad_cfg));
    CHECK(detect_target(frame_over(px, 320, 240), bad_cfg, g_ws).status == TargetStatus::InvalidFrame);
}

void test_observation_semantics() {
    const CameraModel cam = camera_from_fov(320, 240, 60.0 * kDeg);
    std::vector<std::uint8_t> px(320 * 240);
    DeterministicRandom r(10);
    SyntheticScene s;
    s.target_angular_radius_rad = 1.0 * kDeg;
    Vector3 boresight;
    CHECK(boresight_body(cam, boresight) && norm(sub(boresight, {1, 0, 0})) < 1e-15);
    // Target 10 deg to the LEFT (+Y) and 5 deg UP (+Z) of the boresight.
    s.target_direction_world = {std::cos(5 * kDeg) * std::cos(10 * kDeg), std::cos(5 * kDeg) * std::sin(10 * kDeg),
                                std::sin(5 * kDeg)};
    ImageFrame f;
    (void)render_synthetic_frame(cam, Quaternion::identity(), s, r, px.data(), px.size(), f);
    f.meta = {123456, ClockDomain::Monotonic, DataSource::Simulated, SampleValidity::Valid, 2};
    f.frame_id = 77;
    const TimeContext c{150000, ClockDomain::Monotonic, 2, 100000};
    const VisualObservation o = observe_target(f, c, cam, boresight, DetectionConfig{}, g_ws);
    CHECK(o.meta.validity == SampleValidity::Valid && o.status == TargetStatus::Detected);
    CHECK(o.meta.timestamp_us == 123456 && o.meta.epoch == 2 && o.frame_id == 77);  // capture time kept
    CHECK(o.u_px < cam.intrinsics.cx && o.v_px < cam.intrinsics.cy);  // left and up in the image
    CHECK(std::fabs(o.azimuth_error_rad - 10 * kDeg) < 0.02 * kDeg);
    CHECK(std::fabs(o.elevation_error_rad - 5 * kDeg) < 0.02 * kDeg);
    CHECK(std::fabs(o.angle_to_reference_rad - std::acos(std::cos(5 * kDeg) * std::cos(10 * kDeg))) < 0.02 * kDeg);
    CHECK(check_visual_observation(o, c) == DataCheck::Usable);
    CHECK(check_visual_observation(o, {123456 + 200000, ClockDomain::Monotonic, 2, 100000}) == DataCheck::Stale);
    // Phase 7: relative to a pixel set-point placed exactly where the dot is, the error is ~0.
    Vector3 setpoint;
    CHECK(reference_from_pixel(cam, o.u_px, o.v_px, setpoint));
    const VisualObservation o2 = observe_target(f, c, cam, setpoint, DetectionConfig{}, g_ws);
    CHECK(std::fabs(o2.azimuth_error_rad) < 1e-12 && std::fabs(o2.elevation_error_rad) < 1e-12);
    // Lost target: Unavailable with its reason, values not a centred zero claim.
    SyntheticScene none = s;
    none.target_direction_world = {-1.0, 0.0, 0.0};
    (void)render_synthetic_frame(cam, Quaternion::identity(), none, r, px.data(), px.size(), f);
    f.meta = {123456, ClockDomain::Monotonic, DataSource::Simulated, SampleValidity::Valid, 2};
    const VisualObservation lost = observe_target(f, c, cam, boresight, DetectionConfig{}, g_ws);
    CHECK(lost.meta.validity == SampleValidity::Unavailable && lost.status != TargetStatus::Detected);
    CHECK(check_visual_observation(lost, c) == DataCheck::Unavailable);
    // Frame problems: Invalid.
    ImageFrame g = f;
    g.meta.timestamp_us = 999999;  // future
    CHECK(observe_target(g, c, cam, boresight, DetectionConfig{}, g_ws).meta.validity == SampleValidity::Invalid);
    g = f;
    g.meta.validity = SampleValidity::Unavailable;
    CHECK(observe_target(g, c, cam, boresight, DetectionConfig{}, g_ws).meta.validity == SampleValidity::Unavailable);
    const CameraModel other = camera_from_fov(160, 120, 60.0 * kDeg);  // size mismatch
    CHECK(observe_target(f, c, other, boresight, DetectionConfig{}, g_ws).status == TargetStatus::InvalidFrame);
    CHECK(observe_target(f, c, cam, {0, 0, 0}, DetectionConfig{}, g_ws).meta.validity == SampleValidity::Invalid);
}

void test_pgm_round_trip_and_detection() {
    using sensing_support::GrayImage;
    const CameraModel cam = camera_from_fov(320, 240, 60.0 * kDeg);
    GrayImage img;
    img.width = 320;
    img.height = 240;
    img.pixels.assign(320 * 240, 0);
    SyntheticScene s;
    s.target_direction_world = {1.0, -0.1, 0.05};
    s.target_angular_radius_rad = 1.0 * kDeg;
    DeterministicRandom r(12);
    ImageFrame f;
    const RenderInfo info = render_synthetic_frame(cam, Quaternion::identity(), s, r, img.pixels.data(), img.pixels.size(), f);
    CHECK(sensing_support::write_pgm("sensing_test.pgm", img));
    GrayImage back;
    std::string error;
    CHECK(sensing_support::read_pgm("sensing_test.pgm", back, error));
    CHECK(back.width == 320 && back.height == 240 && back.pixels == img.pixels);
    const TargetDetection d = detect_target(frame_over(back.pixels, 320, 240), DetectionConfig{}, g_ws);
    CHECK(d.status == TargetStatus::Detected && std::hypot(d.u_px - info.target_u, d.v_px - info.target_v) < 0.1);
    std::remove("sensing_test.pgm");
    // Malformed files are refused.
    const char* bad[] = {"P2\n2 2\n255\n0 0 0 0\n", "P5\n2 2\n65535\n", "P5\n1 2\n255\nab", "P5\n4 4\n255\nabc"};
    for (const char* text : bad) {
        std::FILE* fp = std::fopen("sensing_bad.pgm", "wb");
        std::fputs(text, fp);
        std::fclose(fp);
        CHECK(!sensing_support::read_pgm("sensing_bad.pgm", back, error));
        std::remove("sensing_bad.pgm");
    }
    // Comments in the header are allowed.
    std::FILE* fp = std::fopen("sensing_comment.pgm", "wb");
    std::fputs("P5\n# made by a camera\n2 2\n255\n", fp);
    std::fputs("abcd", fp);
    std::fclose(fp);
    CHECK(sensing_support::read_pgm("sensing_comment.pgm", back, error) && back.pixels[3] == 'd');
    std::remove("sensing_comment.pgm");
}

void test_host_throughput_informational() {
    const CameraModel cam = camera_from_fov(320, 240, 60.0 * kDeg);
    std::vector<std::uint8_t> px(320 * 240);
    DeterministicRandom r(11);
    SyntheticScene s;
    s.target_direction_world = {1.0, 0.1, 0.05};
    s.target_angular_radius_rad = 1.0 * kDeg;
    s.noise_std = 4.0;
    ImageFrame f;
    (void)render_synthetic_frame(cam, Quaternion::identity(), s, r, px.data(), px.size(), f);
    const auto t0 = std::chrono::steady_clock::now();
    int ok = 0;
    for (int i = 0; i < 200; ++i) {
        ok += detect_target(f, DetectionConfig{}, g_ws).status == TargetStatus::Detected ? 1 : 0;
    }
    const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count() / 200.0;
    std::printf("host detection time, 320x240: %.3f ms per frame (PC, not the ESP32-S3)\n", ms);
    CHECK(ok == 200);
}
}  // namespace

int main() {
    test_parity_with_simulator();
    test_exact_constructed_images();
    test_detection_rate_and_accuracy();
    test_no_false_detections();
    test_refusals();
    test_observation_semantics();
    test_pgm_round_trip_and_detection();
    test_host_throughput_informational();
    return finish("sensing.target_detection");
}
