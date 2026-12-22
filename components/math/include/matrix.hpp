#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <numeric>
#include <optional>
#include <type_traits>
#include <utility>

#include "vector2d.hpp"
#include "vector3d.hpp"

namespace espp {
/**
 * @brief A small fixed-size matrix, stored row-major, with the linear algebra
 *        that kinematics needs: products, transpose, determinant, inverse and
 *        linear solves.
 *
 * Sizes are template parameters, so nothing allocates and every size is
 * checked at compile time. It is meant for the small systems of robot
 * kinematics (2x2 to about 6x6), not for large ones.
 *
 * A column vector is a Matrix<T, N, 1> (ColumnVector<T, N>); 2x2 and 3x3
 * matrices also multiply Vector2d and Vector3d directly.
 *
 * \section matrix_ex1 Example
 * \snippet math_example.cpp matrix example
 */
template <typename T, size_t R, size_t C> class Matrix {
  static_assert(R > 0 && C > 0, "a Matrix needs at least one row and one column");

public:
  /// @brief The zero matrix.
  constexpr Matrix() = default;

  /**
   * @brief A matrix from its elements, row by row.
   * @param row_major The R * C elements: row 0, then row 1, and so on.
   */
  explicit constexpr Matrix(const std::array<T, R * C> &row_major)
      : values_(row_major) {}

  /// @brief The zero matrix.
  static constexpr Matrix zero() { return Matrix(); }

  /// @brief The identity matrix.
  static constexpr Matrix identity() requires(R == C) {
    Matrix m;
    for (size_t i = 0; i < R; i++) {
      m(i, i) = T(1);
    }
    return m;
  }

  /// @brief The number of rows.
  static constexpr size_t rows() { return R; }
  /// @brief The number of columns.
  static constexpr size_t cols() { return C; }

  /**
   * @brief An element.
   * @param r The row, from 0. Not range-checked.
   * @param c The column, from 0. Not range-checked.
   * @return A mutable reference to the element.
   */
  constexpr T &operator()(size_t r, size_t c) { return values_[r * C + c]; }

  /**
   * @brief An element.
   * @param r The row, from 0. Not range-checked.
   * @param c The column, from 0. Not range-checked.
   * @return The element.
   */
  constexpr const T &operator()(size_t r, size_t c) const { return values_[r * C + c]; }

  /// @brief The elements, row by row.
  constexpr const std::array<T, R * C> &data() const { return values_; }

  /// Element-wise equality.
  constexpr bool operator==(const Matrix &) const = default;

  /// @brief The element-wise sum.
  constexpr Matrix operator+(const Matrix &rhs) const {
    Matrix m;
    for (size_t i = 0; i < R * C; i++) {
      m.values_[i] = values_[i] + rhs.values_[i];
    }
    return m;
  }

  /// @brief The element-wise difference.
  constexpr Matrix operator-(const Matrix &rhs) const { return *this + (-rhs); }

  /// @brief The matrix negated.
  constexpr Matrix operator-() const { return *this * T(-1); }

  /// @brief The matrix times a scalar.
  constexpr Matrix operator*(T s) const {
    Matrix m;
    for (size_t i = 0; i < R * C; i++) {
      m.values_[i] = values_[i] * s;
    }
    return m;
  }

  /// @brief The matrix product.
  template <size_t K> constexpr Matrix<T, R, K> operator*(const Matrix<T, C, K> &rhs) const {
    Matrix<T, R, K> m;
    for (size_t r = 0; r < R; r++) {
      for (size_t k = 0; k < K; k++) {
        T sum{0};
        for (size_t c = 0; c < C; c++) {
          sum += (*this)(r, c) * rhs(c, k);
        }
        m(r, k) = sum;
      }
    }
    return m;
  }

  /// @brief A 2x2 matrix times a Vector2d.
  constexpr Vector2d<T> operator*(const Vector2d<T> &v) const requires(R == 2 && C == 2) {
    return Vector2d<T>((*this)(0, 0) * v.x() + (*this)(0, 1) * v.y(),
                       (*this)(1, 0) * v.x() + (*this)(1, 1) * v.y());
  }

  /// @brief A 3x3 matrix times a Vector3d.
  constexpr Vector3d<T> operator*(const Vector3d<T> &v) const requires(R == 3 && C == 3) {
    return Vector3d<T>((*this)(0, 0) * v.x() + (*this)(0, 1) * v.y() + (*this)(0, 2) * v.z(),
                       (*this)(1, 0) * v.x() + (*this)(1, 1) * v.y() + (*this)(1, 2) * v.z(),
                       (*this)(2, 0) * v.x() + (*this)(2, 1) * v.y() + (*this)(2, 2) * v.z());
  }

  /// @brief The transpose.
  constexpr Matrix<T, C, R> transposed() const {
    Matrix<T, C, R> m;
    for (size_t r = 0; r < R; r++) {
      for (size_t c = 0; c < C; c++) {
        m(c, r) = (*this)(r, c);
      }
    }
    return m;
  }

  /// @brief The largest absolute value of an element (0 for the zero matrix).
  T max_abs() const {
    return std::accumulate(values_.begin(), values_.end(), T{0},
                           [](T m, T v) { return std::max(m, static_cast<T>(std::abs(v))); });
  }

  /// Whether every element is finite.
  bool is_finite() const requires std::is_floating_point_v<T> {
    return std::all_of(values_.begin(), values_.end(), [](T v) { return std::isfinite(v); });
  }

  /**
   * @brief Whether this matrix is within a tolerance of another, per element.
   * @param other The other matrix.
   * @param tolerance The largest difference allowed in each element.
   * @return True if every element differs by at most \p tolerance.
   */
  bool is_near(const Matrix &other, T tolerance) const {
    for (size_t i = 0; i < R * C; i++) {
      if (!(std::abs(values_[i] - other.values_[i]) <= tolerance)) {
        return false;
      }
    }
    return true;
  }

  /**
   * @brief The determinant.
   * @return det(this): closed form up to 3x3, from an LU factorization above.
   */
  T determinant() const requires(R == C && std::is_floating_point_v<T>) {
    const Matrix &m = *this;
    if constexpr (R == 1) {
      return m(0, 0);
    } else if constexpr (R == 2) {
      return m(0, 0) * m(1, 1) - m(0, 1) * m(1, 0);
    } else if constexpr (R == 3) {
      return m(0, 0) * (m(1, 1) * m(2, 2) - m(1, 2) * m(2, 1)) -
             m(0, 1) * (m(1, 0) * m(2, 2) - m(1, 2) * m(2, 0)) +
             m(0, 2) * (m(1, 0) * m(2, 1) - m(1, 1) * m(2, 0));
    } else {
      Matrix lu = m;
      std::array<size_t, R> perm{};
      int sign = 1;
      if (!lu.lu_decompose(perm, sign, T(0))) {
        return T(0);
      }
      T det = T(sign);
      for (size_t i = 0; i < R; i++) {
        det *= lu(i, i);
      }
      return det;
    }
  }

  /**
   * @brief Solve this * x = b by LU factorization with partial pivoting.
   * @param b The right-hand side.
   * @param tolerance A pivot whose magnitude is at most tolerance times the
   *        largest element of this matrix counts as zero. The default is a few
   *        machine epsilons.
   * @return x, or nullopt if the matrix is singular (to the tolerance) or an
   *         element is not finite.
   */
  template <size_t K>
  std::optional<Matrix<T, R, K>> solve(const Matrix<T, R, K> &b,
                                       T tolerance = T(R) * std::numeric_limits<T>::epsilon()) const
      requires(R == C && std::is_floating_point_v<T>) {
    if (!is_finite() || !b.is_finite()) {
      return std::nullopt;
    }
    Matrix lu = *this;
    std::array<size_t, R> perm{};
    int sign = 1;
    if (!lu.lu_decompose(perm, sign, tolerance * max_abs())) {
      return std::nullopt;
    }
    Matrix<T, R, K> x;
    for (size_t k = 0; k < K; k++) {
      // forward substitution (L has a unit diagonal), then back substitution
      std::array<T, R> y{};
      for (size_t i = 0; i < R; i++) {
        T v = b(perm[i], k);
        for (size_t j = 0; j < i; j++) {
          v -= lu(i, j) * y[j];
        }
        y[i] = v;
      }
      for (size_t i = R; i-- > 0;) {
        T v = y[i];
        for (size_t j = i + 1; j < R; j++) {
          v -= lu(i, j) * x(j, k);
        }
        x(i, k) = v / lu(i, i);
      }
    }
    return x;
  }

  /**
   * @brief The inverse.
   * @param tolerance As for solve().
   * @return The inverse, or nullopt if the matrix is singular (to the
   *         tolerance) or an element is not finite.
   */
  std::optional<Matrix> inverse(T tolerance = T(R) * std::numeric_limits<T>::epsilon()) const
      requires(R == C && std::is_floating_point_v<T>) {
    return solve(identity(), tolerance);
  }

  /**
   * @brief Solve this * x = b for a symmetric positive semi-definite matrix
   *        (such as a normal matrix J^T J), by elimination with symmetric
   *        (diagonal) pivoting.
   * @param b The right-hand side.
   * @param tolerance A pivot at most tolerance times the largest diagonal
   *        element counts as zero. With pivots taken from the diagonal, a
   *        direction the matrix cannot see shows as a pivot near zero (partial
   *        pivoting on an off-diagonal element could hide it), so this also
   *        tells whether the matrix is full rank. The default is 1e-12 in
   *        double and 64 machine epsilons (7.6e-6) in float, whose rounding
   *        would hide anything smaller: for a normal matrix J^T J, a ratio of
   *        J's singular values of about 1e-6 and 3e-3.
   * @return x, or nullopt if the matrix is (numerically) singular, not positive
   *         on its diagonal, or not finite.
   * @note Only the matrix's symmetric part is meaningful: it is not checked
   *       for symmetry.
   */
  std::optional<Matrix<T, R, 1>> solve_symmetric(const Matrix<T, R, 1> &b,
                                                 T tolerance = default_symmetric_tolerance()) const
      requires(R == C && std::is_floating_point_v<T>) {
    if (!is_finite() || !b.is_finite()) {
      return std::nullopt;
    }
    Matrix m = *this;
    std::array<T, R> rhs{};
    for (size_t i = 0; i < R; i++) {
      rhs[i] = b(i, 0);
    }
    T scale{0};
    for (size_t i = 0; i < R; i++) {
      scale = std::max(scale, m(i, i));
    }
    if (!(scale > T(0))) {
      return std::nullopt;
    }
    std::array<size_t, R> perm{};
    for (size_t i = 0; i < R; i++) {
      perm[i] = i;
    }
    for (size_t k = 0; k < R; k++) {
      size_t p = k;
      for (size_t r = k + 1; r < R; r++) {
        if (m(r, r) > m(p, p)) {
          p = r;
        }
      }
      if (!(m(p, p) > tolerance * scale)) {
        return std::nullopt;
      }
      if (p != k) {
        // swap row and column p and k, which keeps the matrix symmetric
        for (size_t c = 0; c < R; c++) {
          std::swap(m(k, c), m(p, c));
        }
        for (size_t r = 0; r < R; r++) {
          std::swap(m(r, k), m(r, p));
        }
        std::swap(rhs[k], rhs[p]);
        std::swap(perm[k], perm[p]);
      }
      for (size_t r = k + 1; r < R; r++) {
        const T f = m(r, k) / m(k, k);
        for (size_t c = k; c < R; c++) {
          m(r, c) -= f * m(k, c);
        }
        rhs[r] -= f * rhs[k];
      }
    }
    std::array<T, R> y{};
    for (size_t k = R; k-- > 0;) {
      T v = rhs[k];
      for (size_t c = k + 1; c < R; c++) {
        v -= m(k, c) * y[c];
      }
      y[k] = v / m(k, k);
    }
    Matrix<T, R, 1> x;
    for (size_t k = 0; k < R; k++) {
      x(perm[k], 0) = y[k];
    }
    return x;
  }

protected:
  template <typename, size_t, size_t> friend class Matrix;

  /// solve_symmetric()'s default: 1e-12, but never below T's own rounding.
  static constexpr T default_symmetric_tolerance() {
    return std::max(T(1e-12), T(64) * std::numeric_limits<T>::epsilon());
  }

  // In-place LU with partial pivoting: L (unit diagonal) below the diagonal,
  // U on and above it, rows permuted as perm. False if a pivot is <= min_pivot.
  bool lu_decompose(std::array<size_t, R> &perm, int &sign, T min_pivot) requires(R == C) {
    for (size_t i = 0; i < R; i++) {
      perm[i] = i;
    }
    sign = 1;
    for (size_t k = 0; k < R; k++) {
      size_t p = k;
      for (size_t r = k + 1; r < R; r++) {
        if (std::abs((*this)(r, k)) > std::abs((*this)(p, k))) {
          p = r;
        }
      }
      if (!(std::abs((*this)(p, k)) > min_pivot)) {
        return false;
      }
      if (p != k) {
        for (size_t c = 0; c < C; c++) {
          std::swap((*this)(k, c), (*this)(p, c));
        }
        std::swap(perm[k], perm[p]);
        sign = -sign;
      }
      for (size_t r = k + 1; r < R; r++) {
        const T f = (*this)(r, k) / (*this)(k, k);
        (*this)(r, k) = f;
        for (size_t c = k + 1; c < C; c++) {
          (*this)(r, c) -= f * (*this)(k, c);
        }
      }
    }
    return true;
  }

  std::array<T, R * C> values_{};
};

/// @brief A scalar times a matrix.
template <typename T, size_t R, size_t C>
constexpr Matrix<T, R, C> operator*(T s, const Matrix<T, R, C> &m) {
  return m * s;
}

/// A column vector: an N x 1 matrix.
template <typename T, size_t N> using ColumnVector = Matrix<T, N, 1>;

template <typename T> using Matrix2 = Matrix<T, 2, 2>; ///< A 2x2 matrix.
template <typename T> using Matrix3 = Matrix<T, 3, 3>; ///< A 3x3 matrix.
typedef Matrix<float, 2, 2> Matrix2f;                  ///< A 2x2 float matrix.
typedef Matrix<double, 2, 2> Matrix2f64;               ///< A 2x2 double matrix.
typedef Matrix<float, 3, 3> Matrix3f;                  ///< A 3x3 float matrix.
typedef Matrix<double, 3, 3> Matrix3f64;               ///< A 3x3 double matrix.

/**
 * @brief Damped least squares: the x that minimizes ||J x - b||^2 + lambda^2 ||x||^2.
 * @param jacobian J, R x C.
 * @param b The target, R x 1.
 * @param lambda The damping (>= 0). 0 gives the ordinary least-squares (or,
 *        for C > R, the minimum-norm) solution when J is full rank; a little
 *        damping keeps the step bounded near a singularity, which is what
 *        inverse kinematics needs there.
 * @return x, C x 1; nullopt if the system is not finite, or singular: J rank
 *         deficient and lambda = 0, or lambda too small to show beside J^T J
 *         in T. In float keep lambda above about 1e-3 of J's largest singular
 *         value (in double 1e-7) to always get an answer.
 * @details Solves (J^T J + lambda^2 I) x = J^T b when C <= R, and
 *          x = J^T (J J^T + lambda^2 I)^-1 b when C > R, so the system solved
 *          is always the smaller one.
 */
template <typename T, size_t R, size_t C>
std::optional<Matrix<T, C, 1>> damped_least_squares(const Matrix<T, R, C> &jacobian,
                                                    const Matrix<T, R, 1> &b,
                                                    T lambda) requires std::is_floating_point_v<T> {
  const T damping = lambda * lambda;
  if (!std::isfinite(damping)) {
    return std::nullopt;
  }
  const Matrix<T, C, R> jt = jacobian.transposed();
  if constexpr (C <= R) {
    Matrix<T, C, C> a = jt * jacobian;
    for (size_t i = 0; i < C; i++) {
      a(i, i) += damping;
    }
    return a.solve(jt * b);
  } else {
    Matrix<T, R, R> a = jacobian * jt;
    for (size_t i = 0; i < R; i++) {
      a(i, i) += damping;
    }
    const auto y = a.solve(b);
    if (!y) {
      return std::nullopt;
    }
    return jt * *y;
  }
}
} // namespace espp

#include "matrix_formatters.hpp"
