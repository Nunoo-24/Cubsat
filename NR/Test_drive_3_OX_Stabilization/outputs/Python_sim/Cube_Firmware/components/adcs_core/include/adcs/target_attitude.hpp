#pragma once

#include "adcs/rotation_math.hpp"
#include <algorithm>

namespace adcs {

// Signed cube-face / origin-axis selector shared by Ground Station control
// intent and the Cube's local attitude controller.
enum class SignedAxis : std::uint8_t { PosX, NegX, PosY, NegY, PosZ, NegZ };

[[nodiscard]] constexpr Vector3 axis_vector(SignedAxis axis) noexcept {
    switch (axis) {
        case SignedAxis::PosX: return {1.0, 0.0, 0.0};
        case SignedAxis::NegX: return {-1.0, 0.0, 0.0};
        case SignedAxis::PosY: return {0.0, 1.0, 0.0};
        case SignedAxis::NegY: return {0.0, -1.0, 0.0};
        case SignedAxis::PosZ: return {0.0, 0.0, 1.0};
        case SignedAxis::NegZ: return {0.0, 0.0, -1.0};
    }
    return {};
}

// Align one signed body face with one signed world/origin axis. The shortest
// world-frame correction keeps the free twist nearest the present attitude,
// exactly as the Ground Station preview does. This only computes a reference;
// it neither authorizes nor applies actuator output.
[[nodiscard]] inline bool target_attitude_for_face(
    const Quaternion& current_body_to_world, SignedAxis body_face,
    SignedAxis world_axis, Quaternion& out) noexcept {
    Quaternion current{};
    if (!try_normalize(current_body_to_world, current)) return false;

    const Vector3 body_normal = axis_vector(body_face);
    const Vector3 desired_world = axis_vector(world_axis);
    if (norm(body_normal) != 1.0 || norm(desired_world) != 1.0) return false;

    const Vector3 face_world = rotate(current, body_normal);
    const double cosine = std::clamp(dot(face_world, desired_world), -1.0, 1.0);
    const Vector3 turn_axis = cross(face_world, desired_world);
    const double sine = norm(turn_axis);
    Quaternion correction{};
    if (sine < 1e-12) {
        if (cosine >= 0.0) {
            correction = Quaternion::identity();
        } else {
            // Deterministically resolve the 180 degree tie with the coordinate
            // axis least parallel to the source vector.
            const Vector3 basis = std::fabs(face_world.x) <= std::fabs(face_world.y) &&
                                  std::fabs(face_world.x) <= std::fabs(face_world.z)
                ? Vector3{1.0, 0.0, 0.0}
                : std::fabs(face_world.y) <= std::fabs(face_world.z)
                    ? Vector3{0.0, 1.0, 0.0} : Vector3{0.0, 0.0, 1.0};
            Vector3 axis{};
            if (!try_normalize(cross(face_world, basis), axis)) return false;
            correction = {0.0, axis.x, axis.y, axis.z};
        }
    } else {
        const Quaternion raw{1.0 + cosine, turn_axis.x, turn_axis.y, turn_axis.z};
        if (!try_normalize(raw, correction)) return false;
    }

    Quaternion target{};
    if (!try_normalize(multiply(correction, current), target)) return false;
    if (quaternion_dot(target, current) < 0.0)
        target = {-target.w, -target.x, -target.y, -target.z};
    out = target;
    return true;
}

// Recovery reference requested for the +Ox experiment: align body +Y with
// world/origin +OZ using the same shortest-correction rule. The free twist is
// kept as close as possible to the current attitude.
[[nodiscard]] inline bool target_attitude_for_recovery(
    const Quaternion& current_body_to_world, Quaternion& out) noexcept {
    return target_attitude_for_face(current_body_to_world, SignedAxis::PosY,
                                    SignedAxis::PosZ, out);
}

}  // namespace adcs
