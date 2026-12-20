#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <type_traits>

namespace espp {
/**
 * @brief Container representing a 3 dimensional vector.
 *
 * Provides getters/setters, an index operator, and vector / scalar math
 * utilities (dot and cross products, normalization, angles between vectors).
 *
 * Nothing here assumes a frame or a handedness: Quaternion (quaternion.hpp)
 * rotates these vectors in a right-handed frame, but a Vector3d is just three
 * numbers.
 *
 * \section vector3d_ex1 Example
 * \snippet math_example.cpp vector3d example
 */
template <typename T> class Vector3d {
public:
  /// @brief The vector (0, 0, 0). Not explicit, so a Vector3d member of a
  ///        designated-initializer Config can be left out, or given as {}.
  constexpr Vector3d() = default;

  /**
   * @brief Constructor from the three values.
   * @param x The starting X value.
   * @param y The starting Y value.
   * @param z The starting Z value.
   */
  explicit constexpr Vector3d(T x, T y = 0, T z = 0)
      : values_{x, y, z} {}

  /**
   * @brief Constructor from an array of three values.
   * @param values The X, Y and Z values, in that order.
   */
  explicit constexpr Vector3d(const std::array<T, 3> &values)
      : values_(values) {}

  /// @brief The vector (0, 0, 0).
  static constexpr Vector3d zero() { return Vector3d(0, 0, 0); }
  /// @brief The unit vector along X.
  static constexpr Vector3d unit_x() { return Vector3d(1, 0, 0); }
  /// @brief The unit vector along Y.
  static constexpr Vector3d unit_y() { return Vector3d(0, 1, 0); }
  /// @brief The unit vector along Z.
  static constexpr Vector3d unit_z() { return Vector3d(0, 0, 1); }

  /**
   * @brief Getter for the x value.
   * @return The current x value.
   */
  constexpr const T &x() const { return values_[0]; }

  /**
   * @brief Setter for the x value.
   * @param v New value for \c x.
   */
  constexpr void x(T v) { values_[0] = v; }

  /**
   * @brief Getter for the y value.
   * @return The current y value.
   */
  constexpr const T &y() const { return values_[1]; }

  /**
   * @brief Setter for the y value.
   * @param v New value for \c y.
   */
  constexpr void y(T v) { values_[1] = v; }

  /**
   * @brief Getter for the z value.
   * @return The current z value.
   */
  constexpr const T &z() const { return values_[2]; }

  /**
   * @brief Setter for the z value.
   * @param v New value for \c z.
   */
  constexpr void z(T v) { values_[2] = v; }

  /**
   * @brief Index operator for vector elements.
   * @param index The index (0 = x, 1 = y, 2 = z). Not range-checked.
   * @return A mutable reference to the element.
   */
  constexpr T &operator[](size_t index) { return values_[index]; }

  /**
   * @brief Index operator for vector elements.
   * @param index The index (0 = x, 1 = y, 2 = z). Not range-checked.
   * @return The element.
   */
  constexpr const T &operator[](size_t index) const { return values_[index]; }

  /**
   * @brief The three values as an array.
   * @return {x, y, z}.
   */
  constexpr const std::array<T, 3> &to_array() const { return values_; }

  /**
   * @brief Equality operator: every element equal.
   * @param other The vector to compare against.
   * @return True if each element of this vector equals the other's.
   * @note For floating point vectors, is_near() is usually what you want.
   */
  constexpr bool operator==(const Vector3d &other) const = default;

  /**
   * @brief Returns vector magnitude squared: ||v||^2.
   * @return The magnitude squared.
   */
  constexpr T magnitude_squared() const { return dot(*this); }

  /**
   * @brief Returns vector magnitude: ||v||.
   * @return The magnitude. For a floating point vector, without overflow or
   *         underflow in between (std::hypot). For an integer vector, the square
   *         root truncated: Vector3i(1, 1, 1).magnitude() is 1.
   */
  T magnitude() const {
    if constexpr (std::is_floating_point_v<T>) {
      return std::hypot(x(), y(), z());
    } else {
      return static_cast<T>(std::sqrt(magnitude_squared()));
    }
  }

  /**
   * @brief Distance from this point to another.
   * @param other The other point.
   * @return ||this - other||, truncated for an integer vector (see magnitude()).
   */
  T distance(const Vector3d &other) const { return (*this - other).magnitude(); }

  /**
   * @brief Returns a unit vector in the direction of this one.
   * @return The normalized vector, or the zero vector if this vector is zero.
   */
  Vector3d normalized() const requires std::is_floating_point_v<T> {
    T m = magnitude();
    if (m == T(0)) {
      return zero();
    }
    if (std::isfinite(m) && m >= std::numeric_limits<T>::min()) {
      return *this / m;
    }
    // very large (the magnitude overflows) or very small (dividing by a
    // subnormal loses digits): scale by the largest part first
    const T s = std::max({std::abs(x()), std::abs(y()), std::abs(z())});
    const Vector3d v = *this / s;
    return v / v.magnitude();
  }

  /**
   * @brief Normalize this vector in place (the zero vector stays zero).
   * @return This vector.
   */
  Vector3d &normalize() requires std::is_floating_point_v<T> {
    *this = normalized();
    return *this;
  }

  /**
   * @brief Dot product with another vector.
   * @param other The other vector.
   * @return this . other
   */
  constexpr T dot(const Vector3d &other) const {
    return x() * other.x() + y() * other.y() + z() * other.z();
  }

  /**
   * @brief Cross product with another vector (right-handed: x cross y = z).
   * @param other The other vector.
   * @return this x other
   */
  constexpr Vector3d cross(const Vector3d &other) const {
    return Vector3d(y() * other.z() - z() * other.y(), z() * other.x() - x() * other.z(),
                    x() * other.y() - y() * other.x());
  }

  /**
   * @brief The unsigned angle between this vector and another.
   * @param other The other vector.
   * @return The angle in radians, in [0, pi]; 0 if either vector is zero.
   * @note Uses atan2 of the cross and dot products, which stays accurate for
   *       nearly parallel vectors (where acos of the dot product does not).
   */
  T angle(const Vector3d &other) const requires std::is_floating_point_v<T> {
    // unit vectors first, so very large or very small ones neither overflow nor
    // underflow in the products
    const Vector3d a = normalized();
    const Vector3d b = other.normalized();
    if (a.magnitude_squared() == T(0) || b.magnitude_squared() == T(0)) {
      return T(0);
    }
    return std::atan2(a.cross(b).magnitude(), a.dot(b));
  }

  /**
   * @brief The component of this vector along another.
   * @param onto The vector to project onto.
   * @return (this . u) u, with u = onto normalized; the zero vector if \p onto is zero.
   */
  Vector3d projected_onto(const Vector3d &onto) const requires std::is_floating_point_v<T> {
    // through the unit vector: very large or very small ones neither overflow
    // nor underflow
    const Vector3d u = onto.normalized();
    return u * dot(u);
  }

  /**
   * @brief Element-wise (Hadamard) product.
   * @param other The other vector.
   * @return (x * other.x, y * other.y, z * other.z).
   */
  constexpr Vector3d scaled(const Vector3d &other) const {
    return Vector3d(x() * other.x(), y() * other.y(), z() * other.z());
  }

  /**
   * @brief Whether this vector is within a tolerance of another, per element.
   * @param other The other vector.
   * @param tolerance The largest difference allowed in each element.
   * @return True if |this[i] - other[i]| <= tolerance for each i.
   */
  bool is_near(const Vector3d &other, T tolerance) const {
    return std::abs(x() - other.x()) <= tolerance && std::abs(y() - other.y()) <= tolerance &&
           std::abs(z() - other.z()) <= tolerance;
  }

  /**
   * @brief Negate the vector.
   * @return The negated vector.
   */
  constexpr Vector3d operator-() const { return Vector3d(-x(), -y(), -z()); }

  /**
   * @brief Vector addition.
   * @param rhs The vector to add.
   * @return The sum.
   */
  constexpr Vector3d operator+(const Vector3d &rhs) const {
    return Vector3d(x() + rhs.x(), y() + rhs.y(), z() + rhs.z());
  }

  /**
   * @brief Vector addition, in place.
   * @param rhs The vector to add.
   * @return This vector.
   */
  constexpr Vector3d &operator+=(const Vector3d &rhs) {
    *this = *this + rhs;
    return *this;
  }

  /**
   * @brief Vector subtraction.
   * @param rhs The vector to subtract.
   * @return The difference.
   */
  constexpr Vector3d operator-(const Vector3d &rhs) const {
    return Vector3d(x() - rhs.x(), y() - rhs.y(), z() - rhs.z());
  }

  /**
   * @brief Vector subtraction, in place.
   * @param rhs The vector to subtract.
   * @return This vector.
   */
  constexpr Vector3d &operator-=(const Vector3d &rhs) {
    *this = *this - rhs;
    return *this;
  }

  /**
   * @brief Scale by a scalar.
   * @param v The scalar.
   * @return The scaled vector.
   */
  constexpr Vector3d operator*(const T &v) const { return Vector3d(x() * v, y() * v, z() * v); }

  /**
   * @brief Scale by a scalar, in place.
   * @param v The scalar.
   * @return This vector.
   */
  constexpr Vector3d &operator*=(const T &v) {
    *this = *this * v;
    return *this;
  }

  /**
   * @brief Divide by a scalar.
   * @param v The scalar. Dividing by 0 returns the vector unchanged.
   * @return The divided vector.
   */
  constexpr Vector3d operator/(const T &v) const {
    if (v == T(0)) {
      return *this;
    }
    return Vector3d(x() / v, y() / v, z() / v);
  }

  /**
   * @brief Divide by a scalar, in place.
   * @param v The scalar. Dividing by 0 leaves the vector unchanged.
   * @return This vector.
   */
  constexpr Vector3d &operator/=(const T &v) {
    *this = *this / v;
    return *this;
  }

  /**
   * @brief Scale a vector by a scalar on the left: s * v.
   * @param s The scalar.
   * @param v The vector.
   * @return The scaled vector.
   */
  friend constexpr Vector3d operator*(const T &s, const Vector3d &v) { return v * s; }

protected:
  std::array<T, 3> values_{};
};

typedef Vector3d<float> Vector3f;    ///< Typedef for 32 bit floating point 3D vectors.
typedef Vector3d<double> Vector3f64; ///< Typedef for 64 bit floating point 3D vectors.
/// Typedef for integer 3D vectors. Their magnitude() and distance() truncate, and
/// dot() / magnitude_squared() overflow (undefined behaviour for int) past about
/// 26000 per part.
typedef Vector3d<int> Vector3i;
} // namespace espp

#include "vector3d_formatters.hpp"
