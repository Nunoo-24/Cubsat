// S6 image contract: frame shape and S1 metadata checks, stride-aware pixel
// access, frame-sequence monitoring (gaps, duplicates, ordering, rate), camera
// model (parity with the simulator's camera, distortion round trip, refusals)
// and the synthetic image source.
#include <cmath>
#include <cstdint>
#include <limits>
#include <vector>

#include "adcs/camera_model.hpp"
#include "adcs/deterministic_random.hpp"
#include "adcs/image_frame.hpp"
#include "adcs/rotation_math.hpp"
#include "adcs/sample_validation.hpp"
#include "adcs/synthetic_image.hpp"
#include "check.hpp"

using namespace adcs;

namespace {
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
constexpr double kDeg = kPi / 180.0;

struct CameraGolden {
    int width;
    int height;
    double hfov_deg;
    double u;
    double v;
    double ray[3];
};

#include "golden_camera.inc"

ImageFrame frame_over(const std::uint8_t* px, std::uint16_t w, std::uint16_t h, std::uint32_t stride,
                      std::uint64_t t = 1000, std::uint32_t id = 0) {
    ImageFrame f;
    f.meta = {t, ClockDomain::Monotonic, DataSource::Simulated, SampleValidity::Valid, 0};
    f.frame_id = id;
    f.width = w;
    f.height = h;
    f.stride_bytes = stride;
    f.pixels = px;
    return f;
}

TimeContext ctx(std::uint64_t now) { return {now, ClockDomain::Monotonic, 0, 200000}; }

void test_frame_shape_and_metadata() {
    std::vector<std::uint8_t> buf(16 * 8, 100);
    ImageFrame f = frame_over(buf.data(), 16, 8, 16);
    CHECK(check_frame_shape(f) == FrameShape::Ok);
    CHECK(check_image_frame(f, ctx(1000)) == DataCheck::Usable);
    ImageFrame g = f;
    g.pixels = nullptr;
    CHECK(check_frame_shape(g) == FrameShape::NullPixels);
    CHECK(check_image_frame(g, ctx(1000)) == DataCheck::InvalidData);
    g = f;
    g.format = static_cast<PixelFormat>(9);
    CHECK(check_frame_shape(g) == FrameShape::UnknownFormat);
    g = f;
    g.width = 1;
    CHECK(check_frame_shape(g) == FrameShape::BadDimensions);
    g = f;
    g.height = static_cast<std::uint16_t>(kMaxImageHeight + 1);
    CHECK(check_frame_shape(g) == FrameShape::BadDimensions);
    g = f;
    g.stride_bytes = 15;
    CHECK(check_frame_shape(g) == FrameShape::BadStride);
    // S1 ordering: Unavailable first, then shape, then clock, future, stale.
    g = f;
    g.meta.validity = SampleValidity::Unavailable;
    g.pixels = nullptr;
    CHECK(check_image_frame(g, ctx(1000)) == DataCheck::Unavailable);
    g = f;
    g.meta.epoch = 3;
    CHECK(check_image_frame(g, ctx(1000)) == DataCheck::ClockMismatch);
    CHECK(check_image_frame(f, ctx(999)) == DataCheck::FutureTimestamp);
    CHECK(check_image_frame(f, ctx(1000 + 200001)) == DataCheck::Stale);
    // Stride-aware access: a padded buffer (stride 20) with a marker pixel.
    std::vector<std::uint8_t> padded(20 * 8, 7);
    padded[3 * 20 + 5] = 250;
    const ImageFrame p = frame_over(padded.data(), 16, 8, 20);
    CHECK(pixel(p, 5, 3) == 250 && pixel(p, 4, 3) == 7);
}

void test_frame_sequence_monitor() {
    std::vector<std::uint8_t> buf(16 * 8, 100);
    FrameSequenceMonitor m;
    CHECK(m.measured_rate_hz() == 0.0);
    // 20 frames at 50 ms with ids 0..19, then a gap of two frames.
    for (std::uint32_t i = 0; i < 20; ++i) {
        const std::uint64_t t = 1000 + 50000ull * i;
        CHECK(m.observe(frame_over(buf.data(), 16, 8, 16, t, i), ctx(t)) == FrameEvent::Accepted);
    }
    CHECK(std::fabs(m.measured_rate_hz() - 20.0) < 1e-9);
    std::uint64_t t = 1000 + 50000ull * 22;
    CHECK(m.observe(frame_over(buf.data(), 16, 8, 16, t, 22), ctx(t)) == FrameEvent::AcceptedGap);
    CHECK(m.stats().frames_missed == 2 && m.stats().max_interval_us == 150000);
    CHECK(m.observe(frame_over(buf.data(), 16, 8, 16, t + 10, 22), ctx(t + 10)) == FrameEvent::Duplicate);
    CHECK(m.observe(frame_over(buf.data(), 16, 8, 16, t + 20, 21), ctx(t + 20)) == FrameEvent::OutOfOrder);
    CHECK(m.observe(frame_over(buf.data(), 16, 8, 16, t, 23), ctx(t)) == FrameEvent::OutOfOrder);  // same time
    ImageFrame bad = frame_over(buf.data(), 16, 8, 16, t + 50000, 23);
    bad.pixels = nullptr;
    CHECK(m.observe(bad, ctx(t + 50000)) == FrameEvent::Rejected);
    const FrameSequenceStats& s = m.stats();
    CHECK(s.accepted == 21 && s.duplicates == 1 && s.out_of_order == 2 && s.rejected == 1);
    m.reset();
    CHECK(m.stats().accepted == 0);
}

void test_camera_parity_with_simulator() {
    int n = 0;
    for (const CameraGolden& g : kCameraGolden) {
        const CameraModel m =
            camera_from_fov(static_cast<std::uint16_t>(g.width), static_cast<std::uint16_t>(g.height), g.hfov_deg * kDeg);
        Vector3 ray;
        CHECK(pixel_to_body_ray(m, g.u, g.v, ray));
        CHECK(norm(sub(ray, {g.ray[0], g.ray[1], g.ray[2]})) < 1e-12);
        double u = 0.0;
        double v = 0.0;
        CHECK(body_ray_to_pixel(m, ray, u, v));
        CHECK(std::fabs(u - g.u) < 1e-9 && std::fabs(v - g.v) < 1e-9);
        ++n;
    }
    CHECK(n == 30);
    // Conventions: image right = body -Y, image down = body -Z, centre = +X.
    const CameraModel m = camera_from_fov(160, 120, 100.0 * kDeg);
    Vector3 r;
    CHECK(pixel_to_body_ray(m, m.intrinsics.cx, m.intrinsics.cy, r) && norm(sub(r, {1, 0, 0})) < 1e-15);
    CHECK(pixel_to_body_ray(m, 150.0, m.intrinsics.cy, r) && r.y < 0.0 && std::fabs(r.z) < 1e-15);
    CHECK(pixel_to_body_ray(m, m.intrinsics.cx, 110.0, r) && r.z < 0.0 && std::fabs(r.y) < 1e-15);
    // Horizontal field of view: the image edges are +-hfov/2 away from the axis.
    CHECK(pixel_to_body_ray(m, -0.5, m.intrinsics.cy, r));
    CHECK(std::fabs(std::atan2(r.y, r.x) - 50.0 * kDeg) < 1e-12);
}

void test_distortion_round_trip_and_refusals() {
    CameraModel m = camera_from_fov(320, 240, 66.0 * kDeg);
    m.intrinsics.k1 = -0.25;
    m.intrinsics.k2 = 0.08;
    m.intrinsics.cx += 3.2;
    m.intrinsics.fy *= 1.01;
    m.camera_to_body = multiply(nominal_camera_to_body(), quaternion_from_rotation_vector({0.01, -0.02, 0.005}));
    DeterministicRandom r(5);
    for (int i = 0; i < 500; ++i) {
        const double u = r.uniform(0.0, 319.0);
        const double v = r.uniform(0.0, 239.0);
        Vector3 ray;
        CHECK(pixel_to_body_ray(m, u, v, ray));
        CHECK(std::fabs(norm(ray) - 1.0) < 1e-15);
        double u2 = 0.0;
        double v2 = 0.0;
        CHECK(body_ray_to_pixel(m, ray, u2, v2));
        CHECK(std::fabs(u2 - u) < 1e-6 && std::fabs(v2 - v) < 1e-6);
    }
    // Brown radial model value: x_d = x (1 + k1 r^2 + k2 r^4) at x = 0.5, y = 0.
    {
        CameraModel b = camera_from_fov(320, 240, 66.0 * kDeg);
        b.intrinsics.k1 = 0.1;
        b.intrinsics.k2 = 0.05;
        double bu = 0.0;
        double bv = 0.0;
        CHECK(camera_ray_to_pixel(b, {0.5, 0.0, 1.0}, bu, bv));
        CHECK(std::fabs(bu - (b.intrinsics.cx + b.intrinsics.fx * 0.5 * (1.0 + 0.1 * 0.25 + 0.05 * 0.0625))) < 1e-12);
        CHECK(std::fabs(bv - b.intrinsics.cy) < 1e-12);
    }
    // Behind the camera, non-finite input, invalid model.
    double u = 0.0;
    double v = 0.0;
    CHECK(!body_ray_to_pixel(m, {-1.0, 0.0, 0.0}, u, v));
    CHECK(!body_ray_to_pixel(m, {kNaN, 0.0, 0.0}, u, v));
    Vector3 ray;
    CHECK(!pixel_to_body_ray(m, kNaN, 10.0, ray));
    CameraModel bad = m;
    bad.intrinsics.fx = 0.0;
    CHECK(!camera_model_ok(bad) && !pixel_to_body_ray(bad, 10.0, 10.0, ray));
    bad = m;
    bad.camera_to_body = Quaternion{};
    CHECK(!camera_model_ok(bad));
    // Strong barrel distortion far outside the image does not converge: refused.
    CameraModel strong = camera_from_fov(320, 240, 66.0 * kDeg);
    strong.intrinsics.k1 = -0.9;
    CHECK(!pixel_to_body_ray(strong, 5000.0, 5000.0, ray));
    // Pincushion k1 = 0.5 at normalized x_d = 3: the fixed-point iteration
    // oscillates (|g'| > 1) although the factor stays positive: refused.
    CameraModel pin = camera_from_fov(320, 240, 66.0 * kDeg);
    pin.intrinsics.k1 = 0.5;
    CHECK(!pixel_to_body_ray(pin, pin.intrinsics.cx + 3.0 * pin.intrinsics.fx, pin.intrinsics.cy, ray));
    CHECK(pixel_to_body_ray(pin, pin.intrinsics.cx + 0.3 * pin.intrinsics.fx, pin.intrinsics.cy, ray));
    CHECK(inside_image(m, 0.0, 0.0) && inside_image(m, 319.0, 239.0) && !inside_image(m, 319.5, 10.0));
    CHECK(!inside_image(m, 2.0, 50.0, 3.0));
}

double dot_centroid_u(const std::vector<std::uint8_t>& px, int w, int h, double bg, double& v_out, double& area) {
    double sw = 0.0;
    double su = 0.0;
    double sv = 0.0;
    for (int y = 0; y < h; ++y) {
        for (int x = 0; x < w; ++x) {
            const double weight = bg - px[static_cast<std::size_t>(y * w + x)];
            if (weight > 0.5) {
                sw += weight;
                su += weight * x;
                sv += weight * y;
            }
        }
    }
    v_out = sv / sw;
    area = sw;
    return su / sw;
}

void test_synthetic_source() {
    const CameraModel m = camera_from_fov(320, 240, 60.0 * kDeg);
    std::vector<std::uint8_t> buf(320 * 240);
    SyntheticScene s;
    s.target_angular_radius_rad = 1.0 * kDeg;
    s.background_level = 200.0;
    s.target_level = 20.0;
    DeterministicRandom rng(1);
    // Body yawed by +5 deg and pitched down: the target at world +X appears to
    // the right (body -Y) and above the centre.
    const Quaternion q = quaternion_from_euler(0.0, 3.0 * kDeg, 5.0 * kDeg);
    ImageFrame f;
    RenderInfo info = render_synthetic_frame(m, q, s, rng, buf.data(), buf.size(), f);
    CHECK(info.result == RenderResult::Ok && info.target_in_front);
    CHECK(f.pixels == buf.data() && f.width == 320 && f.height == 240 && f.stride_bytes == 320);
    CHECK(check_frame_shape(f) == FrameShape::Ok);
    CHECK(info.target_u > m.intrinsics.cx && info.target_v < m.intrinsics.cy);
    // Expected projection of the true direction.
    double eu = 0.0;
    double ev = 0.0;
    CHECK(body_ray_to_pixel(m, rotate_inverse(q, {1, 0, 0}), eu, ev));
    CHECK(std::fabs(eu - info.target_u) < 1e-9 && std::fabs(ev - info.target_v) < 1e-9);
    // Noise-free anti-aliased dot: intensity centroid within 0.05 px of the projection,
    // darkened "area" close to pi r^2 (r = f tan(1 deg)).
    double cv = 0.0;
    double area = 0.0;
    const double cu = dot_centroid_u(buf, 320, 240, 200.0, cv, area);
    CHECK(std::fabs(cu - info.target_u) < 0.05 && std::fabs(cv - info.target_v) < 0.05);
    const double r_px = m.intrinsics.fx * std::tan(1.0 * kDeg);
    CHECK(std::fabs(area / 180.0 - kPi * r_px * r_px) < 0.1 * kPi * r_px * r_px);
    // Background untouched far from the dot.
    CHECK(buf[5] == 200 && buf[239 * 320 + 300] == 200);

    // Target behind the camera: plain background, still a valid frame.
    const Quaternion back = quaternion_from_euler(0.0, 0.0, kPi);
    info = render_synthetic_frame(m, back, s, rng, buf.data(), buf.size(), f);
    CHECK(info.result == RenderResult::Ok && !info.target_in_front);
    bool all_bg = true;
    for (const std::uint8_t p : buf) {
        all_bg = all_bg && p == 200;
    }
    CHECK(all_bg);

    // Occluder, distractor, gradient, vignetting, noise.
    SyntheticScene x = s;
    x.occluder = {true, 0.0, 0.0, 319.0, 119.0, 40.0};  // covers the top half (where the dot is)
    x.distractors[0] = {true, 50.0, 200.0, 4.0, 10.0};
    x.gradient_u = 0.1;
    x.vignetting = 0.2;
    info = render_synthetic_frame(m, q, x, rng, buf.data(), buf.size(), f);
    CHECK(info.result == RenderResult::Ok);
    CHECK(buf[static_cast<std::size_t>(std::lround(info.target_v)) * 320 + static_cast<std::size_t>(std::lround(info.target_u))] == 40);
    CHECK(buf[200 * 320 + 50] == 10);
    // Corner (319, 239): (200 + 0.1 * 319) * (1 - 0.2) = 185.52 -> 186 (gradient and vignetting).
    CHECK(buf[239 * 320 + 319] == 186);
    SyntheticScene n = s;
    n.noise_std = 5.0;
    DeterministicRandom r1(9);
    DeterministicRandom r2(9);
    std::vector<std::uint8_t> b2(320 * 240);
    ImageFrame f2;
    (void)render_synthetic_frame(m, back, n, r1, buf.data(), buf.size(), f);
    (void)render_synthetic_frame(m, back, n, r2, b2.data(), b2.size(), f2);
    CHECK(buf == b2);  // reproducible with the same seed
    double s1 = 0.0;
    double s2 = 0.0;
    for (const std::uint8_t p : buf) {
        s1 += p - 200.0;
        s2 += (p - 200.0) * (p - 200.0);
    }
    const double count = static_cast<double>(buf.size());
    const double mean = s1 / count;
    CHECK(std::fabs(mean) < 0.1 && std::fabs(std::sqrt(s2 / count) - 5.0) < 0.2);

    // Refusals: small buffer, invalid attitude, invalid scene.
    CHECK(render_synthetic_frame(m, q, s, rng, buf.data(), 100, f).result == RenderResult::InvalidInput);
    CHECK(render_synthetic_frame(m, Quaternion{}, s, rng, buf.data(), buf.size(), f).result == RenderResult::InvalidInput);
    SyntheticScene bad = s;
    bad.target_angular_radius_rad = 0.0;
    CHECK(render_synthetic_frame(m, q, bad, rng, buf.data(), buf.size(), f).result == RenderResult::InvalidInput);
    bad = s;
    bad.background_level = 300.0;
    CHECK(render_synthetic_frame(m, q, bad, rng, buf.data(), buf.size(), f).result == RenderResult::InvalidInput);
    bad = s;
    bad.supersampling = 0;
    CHECK(render_synthetic_frame(m, q, bad, rng, buf.data(), buf.size(), f).result == RenderResult::InvalidInput);
}
}  // namespace

int main() {
    test_frame_shape_and_metadata();
    test_frame_sequence_monitor();
    test_camera_parity_with_simulator();
    test_distortion_round_trip_and_refusals();
    test_synthetic_source();
    return finish("sensing.image_contract");
}
