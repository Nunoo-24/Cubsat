// S3 fixed-size linear algebra: Cholesky solve/refusal, SPD inverse, symmetric
// eigen-decomposition, matrix square root and 3x3 inverse.
#include <cmath>
#include <cstddef>
#include <limits>

#include "adcs/deterministic_random.hpp"
#include "adcs/rotation_math.hpp"
#include "adcs/small_linear_algebra.hpp"
#include "check.hpp"

using namespace adcs;

namespace {
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

template <std::size_t N>
Mat<N, N> random_spd(DeterministicRandom& r) {
    Mat<N, N> a;
    for (std::size_t i = 0; i < N; ++i) {
        for (std::size_t j = 0; j < N; ++j) {
            a.m[i][j] = r.uniform(-1.0, 1.0);
        }
    }
    Mat<N, N> s = a * transpose(a);
    for (std::size_t i = 0; i < N; ++i) {
        s.m[i][i] += 0.5;
    }
    return s;
}

void test_cholesky_solve() {
    DeterministicRandom r(1);
    for (int trial = 0; trial < 50; ++trial) {
        const Mat<9, 9> a = random_spd<9>(r);
        Vec<9> x_true{};
        for (double& v : x_true) {
            v = r.uniform(-2.0, 2.0);
        }
        const Vec<9> b = a * x_true;
        Vec<9> x{};
        CHECK(cholesky_solve(a, b, x));
        double err = 0.0;
        for (std::size_t i = 0; i < 9; ++i) {
            err = std::fmax(err, std::fabs(x[i] - x_true[i]));
        }
        CHECK(err < 1e-9);
    }
}

void test_cholesky_refuses_non_spd() {
    Mat<3, 3> indefinite = Mat<3, 3>::identity();
    indefinite.m[2][2] = -1.0;
    Vec<3> x{7.0, 7.0, 7.0};
    CHECK(!cholesky_solve(indefinite, Vec<3>{1, 1, 1}, x));
    CHECK(x[0] == 7.0);  // untouched on failure
    Mat<3, 3> singular;
    singular.m[0][0] = 1.0;
    singular.m[1][1] = 1.0;  // rank 2
    CHECK(!cholesky_solve(singular, Vec<3>{1, 1, 1}, x));
    Mat<3, 3> zero;
    CHECK(!cholesky_solve(zero, Vec<3>{1, 1, 1}, x));
    // Numerically singular: a pivot below the relative tolerance (1e-13) is refused,
    // although it is positive.
    Mat<3, 3> tiny = Mat<3, 3>::identity();
    tiny.m[2][2] = 1e-15;
    CHECK(!cholesky_solve(tiny, Vec<3>{1, 1, 1}, x));
    tiny.m[2][2] = 1e-12;  // above the tolerance: accepted
    CHECK(cholesky_solve(tiny, Vec<3>{1, 1, 1}, x));
    Mat<3, 3> nan = Mat<3, 3>::identity();
    nan.m[1][1] = kNaN;
    CHECK(!cholesky_solve(nan, Vec<3>{1, 1, 1}, x));
    Mat<3, 3> inv;
    CHECK(!spd_inverse(indefinite, inv));
}

void test_spd_inverse() {
    DeterministicRandom r(2);
    const Mat<6, 6> a = random_spd<6>(r);
    Mat<6, 6> inv;
    CHECK(spd_inverse(a, inv));
    const Mat<6, 6> id = a * inv;
    for (std::size_t i = 0; i < 6; ++i) {
        for (std::size_t j = 0; j < 6; ++j) {
            CHECK(std::fabs(id.m[i][j] - (i == j ? 1.0 : 0.0)) < 1e-10);
            CHECK(inv.m[i][j] == inv.m[j][i]);
        }
    }
}

void test_symmetric_eigen() {
    DeterministicRandom r(3);
    for (int trial = 0; trial < 200; ++trial) {
        // Build A = V diag(d) V^T from a random rotation and known eigenvalues.
        const Quaternion q = quaternion_from_rotation_vector({r.uniform(-3, 3), r.uniform(-3, 3), r.uniform(-3, 3)});
        const Matrix3 v = to_rotation_matrix(q);
        double d[3] = {r.uniform(-5, 5), r.uniform(-5, 5), r.uniform(-5, 5)};
        if (trial % 10 == 0) {
            d[1] = d[0];  // repeated eigenvalue
        }
        const Matrix3 a = mul(v, mul(Matrix3::diagonal({d[0], d[1], d[2]}), transpose(v)));
        SymmetricEigen3 e;
        CHECK(symmetric_eigen3(a, e));
        CHECK(e.values.x <= e.values.y && e.values.y <= e.values.z);
        const double sorted_lo = std::fmin(d[0], std::fmin(d[1], d[2]));
        const double sorted_hi = std::fmax(d[0], std::fmax(d[1], d[2]));
        CHECK(std::fabs(e.values.x - sorted_lo) < 1e-10 && std::fabs(e.values.z - sorted_hi) < 1e-10);
        // Reconstruction and orthonormal eigenvectors.
        const Matrix3 back = eigen_compose(e, e.values);
        const Matrix3 vtv = mul(transpose(e.vectors), e.vectors);
        for (std::size_t i = 0; i < 3; ++i) {
            for (std::size_t j = 0; j < 3; ++j) {
                CHECK(std::fabs(back.m[i][j] - a.m[i][j]) < 1e-10);
                CHECK(std::fabs(vtv.m[i][j] - (i == j ? 1.0 : 0.0)) < 1e-12);
            }
        }
    }
    Matrix3 bad = Matrix3::identity();
    bad.m[0][2] = kNaN;
    SymmetricEigen3 e;
    CHECK(!symmetric_eigen3(bad, e));
    // Diagonal input needs no rotation.
    CHECK(symmetric_eigen3(Matrix3::diagonal({3.0, 1.0, 2.0}), e));
    CHECK(e.values.x == 1.0 && e.values.y == 2.0 && e.values.z == 3.0);
}

void test_sqrt_and_inverse3() {
    const Quaternion q = quaternion_from_rotation_vector({0.3, -0.5, 0.8});
    const Matrix3 v = to_rotation_matrix(q);
    const Matrix3 a = mul(v, mul(Matrix3::diagonal({4.0, 9.0, 0.25}), transpose(v)));
    Matrix3 root;
    CHECK(symmetric_sqrt3(a, root));
    const Matrix3 sq = mul(root, root);
    for (std::size_t i = 0; i < 3; ++i) {
        for (std::size_t j = 0; j < 3; ++j) {
            CHECK(std::fabs(sq.m[i][j] - a.m[i][j]) < 1e-12);
            CHECK(std::fabs(root.m[i][j] - root.m[j][i]) < 1e-12);
        }
    }
    CHECK(!symmetric_sqrt3(Matrix3::diagonal({1.0, -1.0, 1.0}), root));
    CHECK(!symmetric_sqrt3(Matrix3::diagonal({1.0, 0.0, 1.0}), root));
    Matrix3 inv;
    CHECK(inverse3(a, inv));
    const Matrix3 id = mul(a, inv);
    for (std::size_t i = 0; i < 3; ++i) {
        for (std::size_t j = 0; j < 3; ++j) {
            CHECK(std::fabs(id.m[i][j] - (i == j ? 1.0 : 0.0)) < 1e-12);
        }
    }
    Matrix3 singular = Matrix3::identity();
    singular.m[2][2] = 0.0;
    CHECK(!inverse3(singular, inv));
    CHECK(!inverse3(Matrix3{}, inv));
}
}  // namespace

int main() {
    test_cholesky_solve();
    test_cholesky_refuses_non_spd();
    test_spd_inverse();
    test_symmetric_eigen();
    test_sqrt_and_inverse3();
    return finish("sensing.linear_algebra");
}
