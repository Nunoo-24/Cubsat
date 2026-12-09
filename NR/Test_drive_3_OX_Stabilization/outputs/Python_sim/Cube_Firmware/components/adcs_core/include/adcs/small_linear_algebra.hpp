#pragma once

// Fixed-size linear algebra for the Sensing algorithms (S3+).
//
//   * Mat<R, C>: row-major double matrix on the stack (no heap).
//   * cholesky_solve: solves A x = b for a symmetric positive-definite A and
//     REFUSES (returns false) a matrix that is not numerically SPD.
//   * symmetric_eigen3: Jacobi eigen-decomposition of a symmetric 3x3 matrix.
//   * symmetric_sqrt3 / spd_inverse3: built from the eigen-decomposition.
// Pure C++17, deterministic, no allocation.

#include <array>
#include <cmath>
#include <cstddef>

#include "adcs/rotation_math.hpp"

namespace adcs {

template <std::size_t R, std::size_t C>
struct Mat {
    std::array<std::array<double, C>, R> m{};

    [[nodiscard]] static constexpr Mat identity() noexcept {
        static_assert(R == C, "identity requires a square matrix");
        Mat r;
        for (std::size_t i = 0; i < R; ++i) {
            r.m[i][i] = 1.0;
        }
        return r;
    }
};

template <std::size_t N>
using Vec = std::array<double, N>;

template <std::size_t R, std::size_t K, std::size_t C>
[[nodiscard]] constexpr Mat<R, C> operator*(const Mat<R, K>& a, const Mat<K, C>& b) noexcept {
    Mat<R, C> r;
    for (std::size_t i = 0; i < R; ++i) {
        for (std::size_t j = 0; j < C; ++j) {
            double s = 0.0;
            for (std::size_t k = 0; k < K; ++k) {
                s += a.m[i][k] * b.m[k][j];
            }
            r.m[i][j] = s;
        }
    }
    return r;
}

template <std::size_t R, std::size_t C>
[[nodiscard]] constexpr Vec<R> operator*(const Mat<R, C>& a, const Vec<C>& v) noexcept {
    Vec<R> r{};
    for (std::size_t i = 0; i < R; ++i) {
        double s = 0.0;
        for (std::size_t k = 0; k < C; ++k) {
            s += a.m[i][k] * v[k];
        }
        r[i] = s;
    }
    return r;
}

template <std::size_t R, std::size_t C>
[[nodiscard]] constexpr Mat<C, R> transpose(const Mat<R, C>& a) noexcept {
    Mat<C, R> r;
    for (std::size_t i = 0; i < R; ++i) {
        for (std::size_t j = 0; j < C; ++j) {
            r.m[j][i] = a.m[i][j];
        }
    }
    return r;
}

template <std::size_t R, std::size_t C>
[[nodiscard]] constexpr Mat<R, C> operator+(const Mat<R, C>& a, const Mat<R, C>& b) noexcept {
    Mat<R, C> r;
    for (std::size_t i = 0; i < R; ++i) {
        for (std::size_t j = 0; j < C; ++j) {
            r.m[i][j] = a.m[i][j] + b.m[i][j];
        }
    }
    return r;
}

template <std::size_t R, std::size_t C>
[[nodiscard]] constexpr Mat<R, C> operator-(const Mat<R, C>& a, const Mat<R, C>& b) noexcept {
    Mat<R, C> r;
    for (std::size_t i = 0; i < R; ++i) {
        for (std::size_t j = 0; j < C; ++j) {
            r.m[i][j] = a.m[i][j] - b.m[i][j];
        }
    }
    return r;
}

template <std::size_t N>
constexpr void symmetrize(Mat<N, N>& a) noexcept {
    for (std::size_t i = 0; i < N; ++i) {
        for (std::size_t j = i + 1; j < N; ++j) {
            const double s = 0.5 * (a.m[i][j] + a.m[j][i]);
            a.m[i][j] = s;
            a.m[j][i] = s;
        }
    }
}

template <std::size_t R, std::size_t C>
[[nodiscard]] inline bool is_finite(const Mat<R, C>& a) noexcept {
    for (const auto& row : a.m) {
        for (const double v : row) {
            if (!std::isfinite(v)) {
                return false;
            }
        }
    }
    return true;
}

// Conversions between the 3x3 types.
[[nodiscard]] constexpr Mat<3, 3> to_mat(const Matrix3& a) noexcept {
    Mat<3, 3> r;
    r.m = a.m;
    return r;
}
[[nodiscard]] constexpr Matrix3 to_matrix3(const Mat<3, 3>& a) noexcept {
    Matrix3 r;
    r.m = a.m;
    return r;
}

// Cholesky factorization A = L L^T. Returns false when A is not symmetric
// positive definite within a relative tolerance (a pivot <= tolerance * scale,
// where scale is the largest diagonal entry, or a non-finite value).
template <std::size_t N>
[[nodiscard]] inline bool cholesky(const Mat<N, N>& a, Mat<N, N>& lower, double relative_tolerance = 1e-13) noexcept {
    double scale = 0.0;
    for (std::size_t i = 0; i < N; ++i) {
        if (!std::isfinite(a.m[i][i])) {
            return false;
        }
        scale = std::fmax(scale, std::fabs(a.m[i][i]));
    }
    if (!(scale > 0.0)) {
        return false;
    }
    Mat<N, N> l;
    for (std::size_t i = 0; i < N; ++i) {
        for (std::size_t j = 0; j <= i; ++j) {
            double s = a.m[i][j];
            for (std::size_t k = 0; k < j; ++k) {
                s -= l.m[i][k] * l.m[j][k];
            }
            if (i == j) {
                if (!std::isfinite(s) || s <= relative_tolerance * scale) {
                    return false;
                }
                l.m[i][i] = std::sqrt(s);
            } else {
                l.m[i][j] = s / l.m[j][j];
                if (!std::isfinite(l.m[i][j])) {
                    return false;
                }
            }
        }
    }
    lower = l;
    return true;
}

// Solves A x = b for SPD A. `x` is untouched on failure.
template <std::size_t N>
[[nodiscard]] inline bool cholesky_solve(const Mat<N, N>& a, const Vec<N>& b, Vec<N>& x,
                                         double relative_tolerance = 1e-13) noexcept {
    Mat<N, N> l;
    if (!cholesky(a, l, relative_tolerance)) {
        return false;
    }
    Vec<N> y{};
    for (std::size_t i = 0; i < N; ++i) {
        double s = b[i];
        for (std::size_t k = 0; k < i; ++k) {
            s -= l.m[i][k] * y[k];
        }
        y[i] = s / l.m[i][i];
    }
    Vec<N> r{};
    for (std::size_t ii = N; ii-- > 0;) {
        double s = y[ii];
        for (std::size_t k = ii + 1; k < N; ++k) {
            s -= l.m[k][ii] * r[k];
        }
        r[ii] = s / l.m[ii][ii];
    }
    for (const double v : r) {
        if (!std::isfinite(v)) {
            return false;
        }
    }
    x = r;
    return true;
}

// Inverse of an SPD matrix via Cholesky (columns of the identity).
template <std::size_t N>
[[nodiscard]] inline bool spd_inverse(const Mat<N, N>& a, Mat<N, N>& inverse) noexcept {
    Mat<N, N> l;
    if (!cholesky(a, l)) {
        return false;
    }
    Mat<N, N> inv;
    for (std::size_t c = 0; c < N; ++c) {
        Vec<N> e{};
        e[c] = 1.0;
        Vec<N> x{};
        if (!cholesky_solve(a, e, x)) {
            return false;
        }
        for (std::size_t r = 0; r < N; ++r) {
            inv.m[r][c] = x[r];
        }
    }
    symmetrize(inv);
    inverse = inv;
    return true;
}

// Eigen-decomposition of a symmetric 3x3 matrix by cyclic Jacobi rotations:
// a = V diag(values) V^T, columns of V are unit eigenvectors, values ascending.
struct SymmetricEigen3 {
    Vector3 values;
    Matrix3 vectors;  // column j is the eigenvector of values[j]
};

[[nodiscard]] inline bool symmetric_eigen3(const Matrix3& input, SymmetricEigen3& out) noexcept {
    if (!is_finite(input)) {
        return false;
    }
    Matrix3 a = input;
    // Use the symmetric part only.
    for (std::size_t i = 0; i < 3; ++i) {
        for (std::size_t j = i + 1; j < 3; ++j) {
            const double s = 0.5 * (a.m[i][j] + a.m[j][i]);
            a.m[i][j] = s;
            a.m[j][i] = s;
        }
    }
    Matrix3 v = Matrix3::identity();
    for (int sweep = 0; sweep < 64; ++sweep) {
        const double off = a.m[0][1] * a.m[0][1] + a.m[0][2] * a.m[0][2] + a.m[1][2] * a.m[1][2];
        const double diag = a.m[0][0] * a.m[0][0] + a.m[1][1] * a.m[1][1] + a.m[2][2] * a.m[2][2];
        if (off <= 1e-30 * diag || off == 0.0) {
            break;
        }
        for (std::size_t p = 0; p < 2; ++p) {
            for (std::size_t q = p + 1; q < 3; ++q) {
                if (a.m[p][q] == 0.0) {
                    continue;
                }
                const double theta = (a.m[q][q] - a.m[p][p]) / (2.0 * a.m[p][q]);
                const double t = (theta >= 0.0 ? 1.0 : -1.0) / (std::fabs(theta) + std::sqrt(theta * theta + 1.0));
                const double c = 1.0 / std::sqrt(t * t + 1.0);
                const double s = t * c;
                // a <- J^T a J with J the rotation in plane (p, q).
                for (std::size_t k = 0; k < 3; ++k) {
                    const double akp = a.m[k][p];
                    const double akq = a.m[k][q];
                    a.m[k][p] = c * akp - s * akq;
                    a.m[k][q] = s * akp + c * akq;
                }
                for (std::size_t k = 0; k < 3; ++k) {
                    const double apk = a.m[p][k];
                    const double aqk = a.m[q][k];
                    a.m[p][k] = c * apk - s * aqk;
                    a.m[q][k] = s * apk + c * aqk;
                }
                for (std::size_t k = 0; k < 3; ++k) {
                    const double vkp = v.m[k][p];
                    const double vkq = v.m[k][q];
                    v.m[k][p] = c * vkp - s * vkq;
                    v.m[k][q] = s * vkp + c * vkq;
                }
            }
        }
    }
    // Sort ascending (selection sort on three entries, swapping columns of V).
    double d[3] = {a.m[0][0], a.m[1][1], a.m[2][2]};
    for (std::size_t i = 0; i < 2; ++i) {
        std::size_t min_index = i;
        for (std::size_t j = i + 1; j < 3; ++j) {
            if (d[j] < d[min_index]) {
                min_index = j;
            }
        }
        if (min_index != i) {
            const double tmp = d[i];
            d[i] = d[min_index];
            d[min_index] = tmp;
            for (std::size_t k = 0; k < 3; ++k) {
                const double vt = v.m[k][i];
                v.m[k][i] = v.m[k][min_index];
                v.m[k][min_index] = vt;
            }
        }
    }
    if (!std::isfinite(d[0]) || !std::isfinite(d[1]) || !std::isfinite(d[2]) || !is_finite(v)) {
        return false;
    }
    out.values = {d[0], d[1], d[2]};
    out.vectors = v;
    return true;
}

// V diag(f(values)) V^T
[[nodiscard]] inline Matrix3 eigen_compose(const SymmetricEigen3& e, const Vector3& f) noexcept {
    Matrix3 r;
    const double fv[3] = {f.x, f.y, f.z};
    for (std::size_t i = 0; i < 3; ++i) {
        for (std::size_t j = 0; j < 3; ++j) {
            double s = 0.0;
            for (std::size_t k = 0; k < 3; ++k) {
                s += e.vectors.m[i][k] * fv[k] * e.vectors.m[j][k];
            }
            r.m[i][j] = s;
        }
    }
    return r;
}

// Symmetric square root of an SPD 3x3 matrix; false when an eigenvalue <= 0.
[[nodiscard]] inline bool symmetric_sqrt3(const Matrix3& a, Matrix3& out) noexcept {
    SymmetricEigen3 e;
    if (!symmetric_eigen3(a, e) || !(e.values.x > 0.0)) {
        return false;
    }
    out = eigen_compose(e, {std::sqrt(e.values.x), std::sqrt(e.values.y), std::sqrt(e.values.z)});
    return true;
}

// General 3x3 inverse by the adjugate; false when |det| is tiny relative to the
// matrix scale.
[[nodiscard]] inline bool inverse3(const Matrix3& a, Matrix3& out) noexcept {
    if (!is_finite(a)) {
        return false;
    }
    double scale = 0.0;
    for (const auto& row : a.m) {
        for (const double v : row) {
            scale = std::fmax(scale, std::fabs(v));
        }
    }
    const double det = determinant(a);
    if (!(scale > 0.0) || !std::isfinite(det) || std::fabs(det) <= 1e-12 * scale * scale * scale) {
        return false;
    }
    Matrix3 r;
    r.m[0][0] = (a.m[1][1] * a.m[2][2] - a.m[1][2] * a.m[2][1]) / det;
    r.m[0][1] = (a.m[0][2] * a.m[2][1] - a.m[0][1] * a.m[2][2]) / det;
    r.m[0][2] = (a.m[0][1] * a.m[1][2] - a.m[0][2] * a.m[1][1]) / det;
    r.m[1][0] = (a.m[1][2] * a.m[2][0] - a.m[1][0] * a.m[2][2]) / det;
    r.m[1][1] = (a.m[0][0] * a.m[2][2] - a.m[0][2] * a.m[2][0]) / det;
    r.m[1][2] = (a.m[0][2] * a.m[1][0] - a.m[0][0] * a.m[1][2]) / det;
    r.m[2][0] = (a.m[1][0] * a.m[2][1] - a.m[1][1] * a.m[2][0]) / det;
    r.m[2][1] = (a.m[0][1] * a.m[2][0] - a.m[0][0] * a.m[2][1]) / det;
    r.m[2][2] = (a.m[0][0] * a.m[1][1] - a.m[0][1] * a.m[1][0]) / det;
    out = r;
    return true;
}

}  // namespace adcs
