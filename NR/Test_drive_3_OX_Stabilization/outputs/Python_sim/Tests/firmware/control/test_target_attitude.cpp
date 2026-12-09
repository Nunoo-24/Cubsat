#include "adcs/target_attitude.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <limits>

int main() {
    using namespace adcs;
    int failures = 0;
    auto check = [&](bool condition, const char* expression) {
        if (!condition) {
            std::fprintf(stderr, "failed: %s\n", expression);
            ++failures;
        }
    };

    constexpr std::array<SignedAxis, 6> axes{
        SignedAxis::PosX, SignedAxis::NegX, SignedAxis::PosY,
        SignedAxis::NegY, SignedAxis::PosZ, SignedAxis::NegZ};
    const Quaternion current = quaternion_from_euler(0.37, -0.61, 1.12);
    for (const auto face : axes) {
        for (const auto target_axis : axes) {
            Quaternion target{};
            check(target_attitude_for_face(current, face, target_axis, target),
                  "all signed face/origin pairs produce target");
            const Vector3 observed = rotate(target, axis_vector(face));
            check(dot(observed, axis_vector(target_axis)) > 1.0 - 1e-12,
                  "target attitude aligns selected signed face");
            check(quaternion_dot(target, current) >= -1e-12,
                  "target quaternion sign stays nearest current attitude");
        }
    }

    Quaternion identity_target{};
    check(target_attitude_for_face(Quaternion::identity(), SignedAxis::PosX,
                                   SignedAxis::PosX, identity_target),
          "already aligned case accepted");
    check(rotation_angle_between(identity_target, Quaternion::identity()) < 1e-12,
          "already aligned case is a no-op");

    Quaternion flipped_target{};
    check(target_attitude_for_face(Quaternion::identity(), SignedAxis::PosX,
                                   SignedAxis::NegX, flipped_target),
          "antiparallel case accepted deterministically");
    check(dot(rotate(flipped_target, axis_vector(SignedAxis::PosX)),
              axis_vector(SignedAxis::NegX)) > 1.0 - 1e-12,
          "antiparallel face is aligned");

    Quaternion recovery_target{};
    check(target_attitude_for_recovery(current, recovery_target),
          "recovery target is constructed");
    check(dot(rotate(recovery_target, axis_vector(SignedAxis::PosY)),
              axis_vector(SignedAxis::PosZ)) > 1.0 - 1e-12,
          "recovery target aligns body +Y with world +Z");
    const double required_recovery_turn = std::acos(std::clamp(
        dot(rotate(current, axis_vector(SignedAxis::PosY)),
            axis_vector(SignedAxis::PosZ)), -1.0, 1.0));
    check(std::abs(rotation_angle_between(current, recovery_target) -
                   required_recovery_turn) < 1e-12,
          "recovery target preserves minimum attitude change");

    Quaternion unchanged{0.5, 0.5, 0.5, 0.5};
    const auto before = unchanged;
    check(!target_attitude_for_face({0.0, 0.0, 0.0, 0.0}, SignedAxis::PosX,
                                    SignedAxis::PosZ, unchanged),
          "zero current quaternion rejected");
    check(quaternion_dot(unchanged, before) == quaternion_dot(before, before),
          "failure leaves output untouched");
    check(!target_attitude_for_face(Quaternion::identity(),
                                    static_cast<SignedAxis>(255), SignedAxis::PosZ, unchanged),
          "invalid face enum rejected");
    check(!target_attitude_for_face(Quaternion::identity(), SignedAxis::PosX,
                                    static_cast<SignedAxis>(255), unchanged),
          "invalid target enum rejected");
    const double nan = std::numeric_limits<double>::quiet_NaN();
    check(!target_attitude_for_face({nan, 0.0, 0.0, 0.0}, SignedAxis::PosX,
                                    SignedAxis::PosZ, unchanged),
          "non-finite current quaternion rejected");
    return failures ? 1 : 0;
}
