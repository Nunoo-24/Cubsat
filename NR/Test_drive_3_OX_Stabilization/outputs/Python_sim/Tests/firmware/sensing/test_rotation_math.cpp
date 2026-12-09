// S2 rotation helpers: parity with the simulator's Python rotation functions
// (golden vectors) plus algebraic properties and explicit failure cases.
#include <cmath>
#include <cstddef>
#include <limits>

#include "adcs/rotation_math.hpp"
#include "check.hpp"

using namespace adcs;

namespace {
struct RotationGolden {
    double q[4];
    double v[3];
    double rotated[3];
    double inverse_rotated[3];
};
struct EulerGolden {
    double rpy[3];
    double q[4];
    double rpy_back[3];
};

#include "golden_rotation.inc"

constexpr double kTol = 1e-12;

bool near(const Vector3& a, const Vector3& b, double tol = kTol) { return norm(sub(a, b)) <= tol; }
bool near_q(const Quaternion& a, const Quaternion& b, double tol = kTol) {
    return std::fabs(a.w - b.w) <= tol && std::fabs(a.x - b.x) <= tol && std::fabs(a.y - b.y) <= tol &&
           std::fabs(a.z - b.z) <= tol;
}
Quaternion about(double angle, const Vector3& axis) { return quaternion_from_rotation_vector(scale(axis, angle)); }

void test_golden_rotation_parity() {
    int n = 0;
    for (const RotationGolden& g : kRotationGolden) {
        const Quaternion q{g.q[0], g.q[1], g.q[2], g.q[3]};
        const Vector3 v{g.v[0], g.v[1], g.v[2]};
        CHECK(near(rotate(q, v), {g.rotated[0], g.rotated[1], g.rotated[2]}));
        CHECK(near(rotate_inverse(q, v), {g.inverse_rotated[0], g.inverse_rotated[1], g.inverse_rotated[2]}));
        CHECK(near(mul(to_rotation_matrix(q), v), {g.rotated[0], g.rotated[1], g.rotated[2]}));
        ++n;
    }
    CHECK(n >= 20);
    // Hamilton composition with general quaternions: (a b) applied to v equals a(b(v)).
    const std::size_t count = sizeof(kRotationGolden) / sizeof(kRotationGolden[0]);
    for (std::size_t i = 0; i + 1 < count; ++i) {
        const RotationGolden& ga = kRotationGolden[i];
        const RotationGolden& gb = kRotationGolden[i + 1];
        const Quaternion a{ga.q[0], ga.q[1], ga.q[2], ga.q[3]};
        const Quaternion b{gb.q[0], gb.q[1], gb.q[2], gb.q[3]};
        const Vector3 v{ga.v[0], ga.v[1], ga.v[2]};
        CHECK(near(rotate(multiply(a, b), v), rotate(a, rotate(b, v))));
        CHECK(std::fabs(quaternion_norm(multiply(a, b)) - 1.0) <= 1e-15);
    }
}

void test_golden_euler_parity() {
    for (const EulerGolden& g : kEulerGolden) {
        const Quaternion q = quaternion_from_euler(g.rpy[0], g.rpy[1], g.rpy[2]);
        CHECK(near_q(q, {g.q[0], g.q[1], g.q[2], g.q[3]}));
        const EulerAngles e = euler_from_quaternion(q);
        CHECK(std::fabs(e.roll_rad - g.rpy_back[0]) <= 1e-11);
        CHECK(std::fabs(e.pitch_rad - g.rpy_back[1]) <= 1e-11);
        CHECK(std::fabs(e.yaw_rad - g.rpy_back[2]) <= 1e-11);
    }
}

void test_conventions() {
    // +90 deg about world/body Z maps body +X to world +Y (right-handed, Z up).
    const Quaternion qz = about(kPi / 2.0, {0.0, 0.0, 1.0});
    CHECK(near(rotate(qz, {1.0, 0.0, 0.0}), {0.0, 1.0, 0.0}));
    // Positive pitch moves body +X toward world -Z (Docs/dynamics/THREE_AXIS.md).
    const Quaternion qy = quaternion_from_euler(0.0, 0.3, 0.0);
    CHECK(rotate(qy, {1.0, 0.0, 0.0}).z < 0.0);
    // Hamilton product composes body-fixed rotations on the right.
    const Quaternion a = about(0.4, {0.0, 0.0, 1.0});
    const Quaternion b = about(-0.7, {1.0, 0.0, 0.0});
    const Vector3 v{0.3, -1.2, 2.0};
    CHECK(near(rotate(multiply(a, b), v), rotate(a, rotate(b, v))));
    CHECK(near(rotate_inverse(a, rotate(a, v)), v));
    // q and -q are the same rotation.
    const Quaternion na{-a.w, -a.x, -a.y, -a.z};
    CHECK(near(rotate(na, v), rotate(a, v)));
    CHECK(rotation_angle_between(a, na) <= 1e-12);
}

void test_vector_and_matrix() {
    const Vector3 a{1.0, 2.0, 3.0};
    const Vector3 b{-2.0, 0.5, 4.0};
    CHECK(near(cross(a, b), mul(skew(a), b)));
    CHECK(std::fabs(dot(cross(a, b), a)) <= kTol);
    CHECK(std::fabs(determinant(Matrix3::identity()) - 1.0) <= kTol);
    const Matrix3 r = to_rotation_matrix(about(1.1, {0.6, 0.0, 0.8}));
    CHECK(std::fabs(determinant(r) - 1.0) <= 1e-12);
    const Matrix3 rtr = mul(transpose(r), r);
    for (std::size_t i = 0; i < 3; ++i) {
        for (std::size_t j = 0; j < 3; ++j) {
            CHECK(std::fabs(rtr.m[i][j] - (i == j ? 1.0 : 0.0)) <= 1e-12);
        }
    }
    Vector3 u;
    CHECK(try_normalize(Vector3{3.0, 0.0, 4.0}, u) && near(u, {0.6, 0.0, 0.8}));
    const Vector3 keep = u;
    CHECK(!try_normalize(Vector3{0.0, 0.0, 0.0}, u));
    CHECK(!try_normalize(Vector3{std::numeric_limits<double>::quiet_NaN(), 1.0, 0.0}, u));
    CHECK(near(u, keep));  // unchanged on failure
    Vector3 c;
    set_component(c, 0, 1.0);
    set_component(c, 1, 2.0);
    set_component(c, 2, 3.0);
    CHECK(component(c, 0) == 1.0 && component(c, 1) == 2.0 && component(c, 2) == 3.0);
}

void test_quaternion_normalization() {
    Quaternion out = Quaternion::identity();
    CHECK(!try_normalize(Quaternion{}, out));  // zero is never turned into a pose
    CHECK(near_q(out, Quaternion::identity()));
    CHECK(!try_normalize(Quaternion{std::numeric_limits<double>::infinity(), 0.0, 0.0, 0.0}, out));
    CHECK(try_normalize(Quaternion{2.0, 0.0, 0.0, 0.0}, out) && near_q(out, Quaternion::identity()));
}

void test_matrix_quaternion_roundtrip_all_branches() {
    // Angles near pi about each axis exercise every Shepperd branch.
    const Vector3 axes[] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}, {0.48, -0.6, 0.64}};
    const double angles[] = {0.0, 0.3, 2.0, 3.1, kPi};
    for (const Vector3& axis : axes) {
        for (const double angle : angles) {
            const Quaternion q = about(angle, axis);
            Quaternion back;
            CHECK(try_quaternion_from_rotation_matrix(to_rotation_matrix(q), back));
            CHECK(rotation_angle_between(q, back) <= 1e-9);
            CHECK(back.w >= 0.0);
        }
    }
    Matrix3 bad = Matrix3::identity();
    bad.m[1][1] = std::numeric_limits<double>::quiet_NaN();
    Quaternion out;
    CHECK(!try_quaternion_from_rotation_matrix(bad, out));
}

void test_exp_log() {
    const Vector3 rvs[] = {{0.0, 0.0, 0.0}, {1e-9, -2e-9, 3e-9}, {0.3, -0.2, 0.1}, {0.0, 3.0, 0.0}, {-1.0, 1.0, 2.0}};
    for (const Vector3& rv : rvs) {
        const Quaternion q = quaternion_from_rotation_vector(rv);
        CHECK(std::fabs(quaternion_norm(q) - 1.0) <= 1e-15);
        if (norm(rv) < kPi) {
            CHECK(near(rotation_vector_from_quaternion(q), rv, 1e-12));
        }
    }
    // The logarithm returns the shortest rotation (angle <= pi).
    const Vector3 long_way = rotation_vector_from_quaternion(about(1.5 * kPi, {0.0, 0.0, 1.0}));
    CHECK(near(long_way, {0.0, 0.0, -0.5 * kPi}, 1e-12));
    CHECK(std::fabs(rotation_angle_between(Quaternion::identity(), about(0.25, {1, 0, 0})) - 0.25) <= 1e-12);
}

void test_slerp() {
    const Quaternion a = about(0.2, {0.0, 0.0, 1.0});
    const Quaternion b = about(1.0, {0.0, 0.0, 1.0});
    CHECK(rotation_angle_between(slerp(a, b, 0.0), a) <= 1e-12);
    CHECK(rotation_angle_between(slerp(a, b, 1.0), b) <= 1e-12);
    CHECK(rotation_angle_between(slerp(a, b, 0.5), about(0.6, {0.0, 0.0, 1.0})) <= 1e-12);
    // Shortest path also when b is given with the opposite sign.
    const Quaternion nb{-b.w, -b.x, -b.y, -b.z};
    CHECK(rotation_angle_between(slerp(a, nb, 0.5), about(0.6, {0.0, 0.0, 1.0})) <= 1e-12);
    // Nearly equal inputs use the normalized linear branch.
    const Quaternion c = about(0.2 + 1e-6, {0.0, 0.0, 1.0});
    CHECK(rotation_angle_between(slerp(a, c, 0.5), about(0.2 + 5e-7, {0.0, 0.0, 1.0})) <= 1e-12);
}

void test_wrap_angle() {
    CHECK(wrap_angle(kPi) == -kPi);
    CHECK(std::fabs(wrap_angle(3.0 * kPi + 0.1) - (-kPi + 0.1)) <= 1e-12);
    CHECK(std::fabs(wrap_angle(-kPi - 0.1) - (kPi - 0.1)) <= 1e-12);
    CHECK(wrap_angle(0.5) == 0.5);
    for (double a = -20.0; a < 20.0; a += 0.37) {
        const double w = wrap_angle(a);
        CHECK(w >= -kPi && w < kPi);
        CHECK(std::fabs(std::remainder(w - a, 2.0 * kPi)) <= 1e-12);
    }
    CHECK(std::isnan(wrap_angle(std::numeric_limits<double>::quiet_NaN())));
}
}  // namespace

int main() {
    test_golden_rotation_parity();
    test_golden_euler_parity();
    test_conventions();
    test_vector_and_matrix();
    test_quaternion_normalization();
    test_matrix_quaternion_roundtrip_all_branches();
    test_exp_log();
    test_slerp();
    test_wrap_angle();
    return finish("sensing.rotation_math");
}
