#pragma once

// Synthetic camera image source (S6, Sensing-owned). SIMULATION ONLY.
//
// Renders what the cube camera would see of a black dot on a light poster:
// the dot is a disk of given ANGULAR radius around a world direction, projected
// through the CameraModel (perspective and distortion included) at the true
// attitude q_WB supplied by the simulation. Anti-aliased by supersampling so
// that sub-pixel centroids are meaningful. Optional illumination gradient,
// vignetting, Gaussian noise, a rectangular occluder (hand / cover) and dark
// distractor disks (shadows, a second dot).
//
// The caller owns the pixel buffer (no allocation); the returned ImageFrame
// borrows it under the image_frame.hpp ownership rules. Truth (q_WB, target
// direction) enters only here, never the detector.

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>

#include "adcs/camera_model.hpp"
#include "adcs/data_types.hpp"
#include "adcs/deterministic_random.hpp"
#include "adcs/image_frame.hpp"
#include "adcs/rotation_math.hpp"

namespace adcs {

struct PixelRect {
    bool enabled = false;
    double u0 = 0.0;  // inclusive pixel-centre bounds
    double v0 = 0.0;
    double u1 = 0.0;
    double v1 = 0.0;
    double level = 0.0;  // grey level inside
};

struct PixelDisk {
    bool enabled = false;
    double u = 0.0;
    double v = 0.0;
    double radius_px = 0.0;
    double level = 0.0;
};

inline constexpr std::size_t kMaxDistractors = 4;

struct SyntheticScene {
    Vector3 target_direction_world{1.0, 0.0, 0.0};  // direction of the dot centre
    double target_angular_radius_rad = 0.0;         // > 0
    double background_level = 200.0;                // 0..255
    double target_level = 20.0;                     // 0..255
    double gradient_u = 0.0;                        // background change per pixel to the right
    double gradient_v = 0.0;                        // background change per pixel downwards
    double vignetting = 0.0;                        // fractional darkening at the image corners, 0..1
    double noise_std = 0.0;                         // Gaussian noise, grey levels
    PixelRect occluder;
    std::array<PixelDisk, kMaxDistractors> distractors{};
    int supersampling = 4;                          // samples per pixel axis, 1..8
};

enum class RenderResult : std::uint8_t {
    Ok,              // rendered (the dot may or may not be visible)
    InvalidInput,    // bad model, scene, attitude or buffer
};

struct RenderInfo {
    RenderResult result = RenderResult::InvalidInput;
    bool target_in_front = false;   // dot centre in front of the camera
    double target_u = 0.0;          // projected dot centre (pixels), meaningful if in front
    double target_v = 0.0;
};

namespace synthetic_detail {

[[nodiscard]] inline bool scene_ok(const SyntheticScene& s) noexcept {
    auto level_ok = [](double l) { return l >= 0.0 && l <= 255.0; };
    Vector3 u;
    bool ok = try_normalize(s.target_direction_world, u) && s.target_angular_radius_rad > 0.0 &&
              s.target_angular_radius_rad < 0.5 && level_ok(s.background_level) && level_ok(s.target_level) &&
              std::isfinite(s.gradient_u) && std::isfinite(s.gradient_v) && s.vignetting >= 0.0 &&
              s.vignetting <= 1.0 && s.noise_std >= 0.0 && std::isfinite(s.noise_std) && s.supersampling >= 1 &&
              s.supersampling <= 8;
    ok = ok && (!s.occluder.enabled || level_ok(s.occluder.level));
    for (const PixelDisk& d : s.distractors) {
        ok = ok && (!d.enabled || (level_ok(d.level) && d.radius_px > 0.0 && std::isfinite(d.u) && std::isfinite(d.v)));
    }
    return ok;
}

}  // namespace synthetic_detail

// Renders one Gray8 frame into `buffer` (stride = width) and fills `frame`
// (pixels, size, format; meta/frame_id are left for the caller to set).
// `buffer_size` must be at least width * height.
[[nodiscard]] inline RenderInfo render_synthetic_frame(const CameraModel& model, const Quaternion& body_to_world,
                                                       const SyntheticScene& scene, DeterministicRandom& rng,
                                                       std::uint8_t* buffer, std::size_t buffer_size,
                                                       ImageFrame& frame) noexcept {
    RenderInfo info;
    const std::uint32_t w = model.intrinsics.width;
    const std::uint32_t h = model.intrinsics.height;
    if (!camera_model_ok(model) || !is_unit_quaternion(body_to_world) || !synthetic_detail::scene_ok(scene) ||
        buffer == nullptr || buffer_size < static_cast<std::size_t>(w) * h || w > kMaxImageWidth ||
        h > kMaxImageHeight) {
        return info;
    }
    Vector3 target_world;
    (void)try_normalize(scene.target_direction_world, target_world);
    const Vector3 target_cam = rotate_inverse(model.camera_to_body, rotate_inverse(body_to_world, target_world));
    const double cos_radius = std::cos(scene.target_angular_radius_rad);
    info.target_in_front = target_cam.z > 0.0;
    // Bounding box of the dot in pixels (generous: projected rim points).
    double box_u0 = 1.0;
    double box_u1 = 0.0;
    double box_v0 = 1.0;
    double box_v1 = 0.0;
    if (info.target_in_front && camera_ray_to_pixel(model, target_cam, info.target_u, info.target_v)) {
        const double r_px = std::fmax(model.intrinsics.fx, model.intrinsics.fy) *
                            std::tan(scene.target_angular_radius_rad) / std::fmax(target_cam.z, 0.2);
        const double margin = 3.0 * r_px + 3.0;
        box_u0 = info.target_u - margin;
        box_u1 = info.target_u + margin;
        box_v0 = info.target_v - margin;
        box_v1 = info.target_v + margin;
    }
    const int ss = scene.supersampling;
    const double inv_ss = 1.0 / static_cast<double>(ss);
    const double half_w = (static_cast<double>(w) - 1.0) / 2.0;
    const double half_h = (static_cast<double>(h) - 1.0) / 2.0;
    const double corner2 = half_w * half_w + half_h * half_h;
    for (std::uint32_t v = 0; v < h; ++v) {
        for (std::uint32_t u = 0; u < w; ++u) {
            const double ud = static_cast<double>(u);
            const double vd = static_cast<double>(v);
            double level = scene.background_level + scene.gradient_u * ud + scene.gradient_v * vd;
            if (scene.vignetting > 0.0) {
                const double du = ud - half_w;
                const double dv = vd - half_h;
                level *= 1.0 - scene.vignetting * (du * du + dv * dv) / corner2;
            }
            // Dot coverage by supersampling on the sphere (exact disk in angle).
            if (ud >= box_u0 && ud <= box_u1 && vd >= box_v0 && vd <= box_v1) {
                int inside = 0;
                for (int sy = 0; sy < ss; ++sy) {
                    for (int sx = 0; sx < ss; ++sx) {
                        const double su = ud - 0.5 + (static_cast<double>(sx) + 0.5) * inv_ss;
                        const double sv = vd - 0.5 + (static_cast<double>(sy) + 0.5) * inv_ss;
                        Vector3 ray;
                        if (pixel_to_camera_ray(model, su, sv, ray) && dot(ray, target_cam) / norm(target_cam) >= cos_radius) {
                            ++inside;
                        }
                    }
                }
                const double c = static_cast<double>(inside) * inv_ss * inv_ss;
                level = level * (1.0 - c) + scene.target_level * c;
            }
            for (const PixelDisk& d : scene.distractors) {
                if (d.enabled) {
                    const double du = ud - d.u;
                    const double dv = vd - d.v;
                    if (du * du + dv * dv <= d.radius_px * d.radius_px) {
                        level = d.level;
                    }
                }
            }
            if (scene.occluder.enabled && ud >= scene.occluder.u0 && ud <= scene.occluder.u1 &&
                vd >= scene.occluder.v0 && vd <= scene.occluder.v1) {
                level = scene.occluder.level;
            }
            if (scene.noise_std > 0.0) {
                level += scene.noise_std * rng.standard_normal();
            }
            level = std::round(level);
            level = level < 0.0 ? 0.0 : (level > 255.0 ? 255.0 : level);
            buffer[static_cast<std::size_t>(v) * w + u] = static_cast<std::uint8_t>(level);
        }
    }
    frame.pixels = buffer;
    frame.width = static_cast<std::uint16_t>(w);
    frame.height = static_cast<std::uint16_t>(h);
    frame.stride_bytes = w;
    frame.format = PixelFormat::Gray8;
    info.result = RenderResult::Ok;
    return info;
}

}  // namespace adcs
