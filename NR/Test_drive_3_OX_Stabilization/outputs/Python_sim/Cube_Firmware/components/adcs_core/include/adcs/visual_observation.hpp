#pragma once

// Visual observation (S7, Sensing-owned): frame -> detected dot -> unit ray in
// body axes -> signed angular error relative to a reference ray.
//
// Contract (handoff "VisualObservation": target found/validity, capture instant
// and signed angular error; a lost target is distinct from a centred target):
//   * meta.timestamp_us is the frame's CAPTURE instant (not "now"): S8 uses it
//     to compensate the camera latency with the attitude history.
//   * meta.validity:
//       Valid       a target was detected and its ray computed
//       Unavailable no target measurement this frame (NotFound, Ambiguous,
//                   LowContrast, TooManyCandidates) -- never a zero error
//       Invalid     the frame itself was not usable, or the ray failed
//     `status` says which case it was.
//   * Errors are DIRECTION offsets, not control commands:
//       azimuth_error_rad   = azimuth(target) - azimuth(reference), wrapped,
//                             azimuth = atan2(Y, X) about body +Z;
//                             positive: target toward body +Y (left)
//       elevation_error_rad = elevation(target) - elevation(reference),
//                             elevation = atan2(Z, hypot(X, Y));
//                             positive: target toward body +Z (up)
//     With the project frame a positive azimuth error is removed by a positive
//     rotation about +Z, a positive elevation error by a NEGATIVE rotation about
//     +Y (positive pitch moves +X toward -Z). Control (C9) owns the law.
//   * reference_body: the camera boresight for "centre the dot" (Phase 6), or
//     the ray of a Ground Station pixel set-point (Phase 7).
// A single point gives two angular degrees of freedom; rotation about the line
// of sight is not observed (contract v0.2).

#include <cmath>
#include <cstdint>

#include "adcs/camera_model.hpp"
#include "adcs/data_types.hpp"
#include "adcs/image_frame.hpp"
#include "adcs/rotation_math.hpp"
#include "adcs/sample_validation.hpp"
#include "adcs/target_detection.hpp"

namespace adcs {

struct VisualObservation {
    SampleMeta meta;                   // capture instant of the frame; validity as documented above
    std::uint32_t frame_id = 0;
    TargetStatus status = TargetStatus::InvalidFrame;
    double u_px = 0.0;                 // dot centroid (valid when meta.validity == Valid)
    double v_px = 0.0;
    Vector3 direction_body;            // unit ray to the dot
    double azimuth_error_rad = 0.0;
    double elevation_error_rad = 0.0;
    double angle_to_reference_rad = 0.0;  // total angle between dot ray and reference
    double confidence = 0.0;           // heuristic from the detector
    std::uint32_t area_px = 0;
};

[[nodiscard]] inline double azimuth_of(const Vector3& d) noexcept { return std::atan2(d.y, d.x); }

[[nodiscard]] inline double elevation_of(const Vector3& d) noexcept {
    return std::atan2(d.z, std::sqrt(d.x * d.x + d.y * d.y));
}

// The camera boresight in body axes (ray through the principal point).
[[nodiscard]] inline bool boresight_body(const CameraModel& m, Vector3& ray) noexcept {
    return pixel_to_body_ray(m, m.intrinsics.cx, m.intrinsics.cy, ray);
}

// Reference ray for a pixel set-point (Phase 7: "place the dot at (u, v)").
[[nodiscard]] inline bool reference_from_pixel(const CameraModel& m, double u, double v, Vector3& ray) noexcept {
    return pixel_to_body_ray(m, u, v, ray);
}

[[nodiscard]] inline VisualObservation observe_target(const ImageFrame& frame, const TimeContext& ctx,
                                                      const CameraModel& camera, const Vector3& reference_body,
                                                      const DetectionConfig& config,
                                                      DetectionWorkspace& workspace) noexcept {
    VisualObservation out;
    out.meta = frame.meta;
    out.frame_id = frame.frame_id;
    const DataCheck check = check_image_frame(frame, ctx);
    if (check == DataCheck::Unavailable) {
        out.meta.validity = SampleValidity::Unavailable;
        return out;
    }
    Vector3 reference;
    if (check != DataCheck::Usable || !camera_model_ok(camera) || !try_normalize(reference_body, reference) ||
        frame.width != camera.intrinsics.width || frame.height != camera.intrinsics.height) {
        out.status = TargetStatus::InvalidFrame;
        out.meta.validity = SampleValidity::Invalid;
        return out;
    }
    const TargetDetection d = detect_target(frame, config, workspace);
    out.status = d.status;
    if (d.status == TargetStatus::InvalidFrame) {
        out.meta.validity = SampleValidity::Invalid;
        return out;
    }
    if (d.status != TargetStatus::Detected) {
        out.meta.validity = SampleValidity::Unavailable;
        return out;
    }
    Vector3 ray;
    if (!pixel_to_body_ray(camera, d.u_px, d.v_px, ray)) {
        out.status = TargetStatus::InvalidFrame;
        out.meta.validity = SampleValidity::Invalid;
        return out;
    }
    out.meta.validity = SampleValidity::Valid;
    out.u_px = d.u_px;
    out.v_px = d.v_px;
    out.direction_body = ray;
    out.azimuth_error_rad = wrap_angle(azimuth_of(ray) - azimuth_of(reference));
    out.elevation_error_rad = elevation_of(ray) - elevation_of(reference);
    const double c = dot(ray, reference);
    out.angle_to_reference_rad = std::atan2(norm(cross(ray, reference)), c);
    out.confidence = d.confidence;
    out.area_px = d.area_px;
    return out;
}

// S1-style check for consumers: representation (unit ray, finite errors) plus
// the ordered metadata/time checks.
[[nodiscard]] inline DataCheck check_visual_observation(const VisualObservation& o, const TimeContext& ctx) noexcept {
    const bool ok = o.status == TargetStatus::Detected && is_finite(o.direction_body) &&
                    std::fabs(norm(o.direction_body) - 1.0) <= 1e-9 && std::isfinite(o.azimuth_error_rad) &&
                    std::isfinite(o.elevation_error_rad);
    return classify_sample(o.meta, ok, ctx);
}

}  // namespace adcs
