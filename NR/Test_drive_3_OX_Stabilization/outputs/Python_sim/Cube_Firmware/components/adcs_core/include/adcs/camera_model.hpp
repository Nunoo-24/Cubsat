#pragma once

// Camera model (S6, Sensing-owned): pinhole intrinsics with optional radial
// distortion and the camera-to-body rotation. Pure functions, no allocation.
//
// Frames
//   pixel  (u, v): u right, v down, pixel centres at integers (image_frame.hpp)
//   camera (x, y, z): x right, y down, z forward along the optical axis
//   body   (X, Y, Z): X camera-forward, Y left, Z up (project convention)
// q_BC (camera_to_body) rotates camera-frame vectors into body axes. The
// NOMINAL mounting maps camera z -> body +X, camera x -> body -Y,
// camera y -> body -Z. This reproduces the simulator's virtual camera
// (Simulator/pointing3d.py ray_from_pixel). The real mounting must be measured.
//
// Distortion: Brown radial model on normalized coordinates,
//   x_d = x (1 + k1 r^2 + k2 r^4),  r^2 = x^2 + y^2.
// Parameters come from a camera calibration (e.g. OpenCV calibrateCamera on
// checkerboard images); until then they are zero and the FOV-derived focal
// length is an assumption, not a calibration.

#include <cmath>
#include <cstdint>

#include "adcs/data_types.hpp"
#include "adcs/rotation_math.hpp"
#include "adcs/sample_validation.hpp"

namespace adcs {

struct CameraIntrinsics {
    std::uint16_t width = 0;   // pixels
    std::uint16_t height = 0;  // pixels
    double fx = 0.0;           // focal lengths, pixels
    double fy = 0.0;
    double cx = 0.0;           // principal point, pixels
    double cy = 0.0;
    double k1 = 0.0;           // radial distortion
    double k2 = 0.0;
};

struct CameraModel {
    CameraIntrinsics intrinsics;
    Quaternion camera_to_body = Quaternion::identity();  // q_BC
};

// q_BC of the nominal mounting described above.
[[nodiscard]] inline Quaternion nominal_camera_to_body() noexcept {
    Matrix3 r;  // columns: camera x, y, z expressed in body axes
    r.m[0][2] = 1.0;   // camera z -> body +X
    r.m[1][0] = -1.0;  // camera x -> body -Y
    r.m[2][1] = -1.0;  // camera y -> body -Z
    Quaternion q;
    (void)try_quaternion_from_rotation_matrix(r, q);
    return q;
}

// Pinhole model from a horizontal field of view, square pixels, principal point
// at the image centre ((w-1)/2, (h-1)/2), no distortion, nominal mounting.
[[nodiscard]] inline CameraModel camera_from_fov(std::uint16_t width, std::uint16_t height,
                                                 double horizontal_fov_rad) noexcept {
    CameraModel m;
    m.intrinsics.width = width;
    m.intrinsics.height = height;
    const double f = static_cast<double>(width) / (2.0 * std::tan(horizontal_fov_rad / 2.0));
    m.intrinsics.fx = f;
    m.intrinsics.fy = f;
    m.intrinsics.cx = (static_cast<double>(width) - 1.0) / 2.0;
    m.intrinsics.cy = (static_cast<double>(height) - 1.0) / 2.0;
    m.camera_to_body = nominal_camera_to_body();
    return m;
}

[[nodiscard]] inline bool camera_model_ok(const CameraModel& m) noexcept {
    const CameraIntrinsics& k = m.intrinsics;
    return k.width >= 2 && k.height >= 2 && k.fx > 0.0 && k.fy > 0.0 && std::isfinite(k.fx) && std::isfinite(k.fy) &&
           std::isfinite(k.cx) && std::isfinite(k.cy) && std::isfinite(k.k1) && std::isfinite(k.k2) &&
           is_unit_quaternion(m.camera_to_body);
}

namespace camera_detail {

[[nodiscard]] inline double distortion_factor(const CameraIntrinsics& k, double r2) noexcept {
    return 1.0 + k.k1 * r2 + k.k2 * r2 * r2;
}

}  // namespace camera_detail

// Pixel -> unit ray in CAMERA axes. Undistortion is iterative; returns false
// when it does not converge (pixel far outside the calibrated region) or the
// model is invalid. Pixels outside the image are allowed (sub-pixel centroids
// near the border, reference set-points).
[[nodiscard]] inline bool pixel_to_camera_ray(const CameraModel& m, double u, double v, Vector3& ray) noexcept {
    if (!camera_model_ok(m) || !std::isfinite(u) || !std::isfinite(v)) {
        return false;
    }
    const CameraIntrinsics& k = m.intrinsics;
    const double xd = (u - k.cx) / k.fx;
    const double yd = (v - k.cy) / k.fy;
    double x = xd;
    double y = yd;
    if (k.k1 != 0.0 || k.k2 != 0.0) {
        bool converged = false;
        for (int i = 0; i < 50; ++i) {
            const double f = camera_detail::distortion_factor(k, x * x + y * y);
            if (!(f > 0.1) || !std::isfinite(f)) {
                return false;
            }
            const double nx = xd / f;
            const double ny = yd / f;
            const double change = std::fabs(nx - x) + std::fabs(ny - y);
            x = nx;
            y = ny;
            if (change < 1e-12) {
                converged = true;
                break;
            }
        }
        const double f = camera_detail::distortion_factor(k, x * x + y * y);
        if (!converged || std::fabs(x * f - xd) + std::fabs(y * f - yd) > 1e-9) {
            return false;
        }
    }
    return try_normalize(Vector3{x, y, 1.0}, ray);
}

[[nodiscard]] inline bool pixel_to_body_ray(const CameraModel& m, double u, double v, Vector3& ray_body) noexcept {
    Vector3 c;
    if (!pixel_to_camera_ray(m, u, v, c)) {
        return false;
    }
    ray_body = rotate(m.camera_to_body, c);
    return true;
}

// Unit/non-unit direction in CAMERA axes -> pixel. False when the direction is
// not in front of the camera (z <= 1e-9) or not finite. The pixel may lie
// outside the image; callers decide whether that is acceptable.
[[nodiscard]] inline bool camera_ray_to_pixel(const CameraModel& m, const Vector3& c, double& u, double& v) noexcept {
    if (!camera_model_ok(m) || !is_finite(c) || !(c.z > 1e-9)) {
        return false;
    }
    const CameraIntrinsics& k = m.intrinsics;
    const double x = c.x / c.z;
    const double y = c.y / c.z;
    const double f = camera_detail::distortion_factor(k, x * x + y * y);
    u = k.cx + k.fx * x * f;
    v = k.cy + k.fy * y * f;
    return std::isfinite(u) && std::isfinite(v);
}

[[nodiscard]] inline bool body_ray_to_pixel(const CameraModel& m, const Vector3& ray_body, double& u,
                                            double& v) noexcept {
    return camera_ray_to_pixel(m, rotate_inverse(m.camera_to_body, ray_body), u, v);
}

// True when (u, v) lies inside the image area spanned by pixel centres,
// shrunk by `margin` pixels.
[[nodiscard]] inline bool inside_image(const CameraModel& m, double u, double v, double margin = 0.0) noexcept {
    return u >= margin && v >= margin && u <= static_cast<double>(m.intrinsics.width) - 1.0 - margin &&
           v <= static_cast<double>(m.intrinsics.height) - 1.0 - margin;
}

}  // namespace adcs
