#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <type_traits>

#include "fast_math.hpp"

namespace espp {
/**
 * @brief Container representing a 2 dimensional vector.
 *
 * Provides getters/setters, an index operator, and vector / scalar math
 * utilities (dot and cross products, normalization, angles, rotation). Its
 * floating point math runs in the vector's own type: a Vector2d<double>
 * computes in double.
 *
 * \section vector_ex1 Example
 * \snippet math_example.cpp vector2d example
 */
template <typename T> class Vector2d {
public:
  /**
   * @brief Constructor for the vector (0, 0). Unlike the one from values, not
   *        explicit, so {} and a Config that leaves a Vector2d out compile.
   */
  constexpr Vector2d() = default;

  /**
   * @brief Constructor for the vector.
   * @param x The starting X value.
   * @param y The starting Y value.
   */
  explicit constexpr Vector2d(T x, T y = 0)
      : values_{x, y} {}

  /**
   * @brief Constructor from an array of two values.
   * @param values The X and Y values, in that order.
   */
  explicit constexpr Vector2d(const std::array<T, 2> &values)
      : values_(values) {}

  /**
   * @brief Vector copy constructor.
   * @param other Vector to copy.
   */
  constexpr Vector2d(const Vector2d &other) = default;

  /**
   * @brief Assignment operator
   * @param other Vector to assign to this vector.
   * @return This vector, updated to be a copy of \p other.
   */
  constexpr Vector2d &operator=(const Vector2d &other) = default;

  /// @brief The vector (0, 0).
  static constexpr Vector2d zero() { return Vector2d(0, 0); }
  /// @brief The unit vector along X.
  static constexpr Vector2d unit_x() { return Vector2d(1, 0); }
  /// @brief The unit vector along Y.
  static constexpr Vector2d unit_y() { return Vector2d(0, 1); }

  /**
   * @brief Returns the inverse magnitude of the vector.
   * @return The inverse magnitude.
   * @note This function is only available if T is a floating point value.
   * @details This function is more efficient than 1.0 / magnitude() as it
   *          uses a fast inverse square root (an approximation, good to about
   *          0.2%).
   */
  T inv_magnitude() const requires std::is_floating_point<T>::value {
    auto mag2 = magnitude_squared();
    if (mag2 == T(0)) {
      return T(0);
    }
    return fast_inv_sqrt(mag2);
  }

  /**
   * @brief Returns vector magnitude: ||v||.
   * @return The magnitude. For a floating point vector, without overflow or
   *         underflow in between (std::hypot). For an integer vector, the
   *         square root truncated: Vector2i(1, 1).magnitude() is 1.
   */
  T magnitude() const {
    if constexpr (std::is_floating_point_v<T>) {
      return std::hypot(x(), y());
    } else {
      return static_cast<T>(std::sqrt(static_cast<double>(magnitude_squared())));
    }
  }

  /**
   * @brief Returns vector magnitude squared: ||v||^2.
   * @return The magnitude squared.
   */
  constexpr T magnitude_squared() const { return dot(*this); }

  /**
   * @brief Distance from this point to another.
   * @param other The other point.
   * @return ||this - other||, truncated for an integer vector (see magnitude()).
   */
  T distance(const Vector2d &other) const { return (*this - other).magnitude(); }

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
   * @brief The two values as an array.
   * @return {x, y}.
   */
  constexpr const std::array<T, 2> &to_array() const { return values_; }

  /**
   * @brief Spaceship operator for comparing two vectors.
   * @param other The vector to compare against.
   * @return -1 if this vector is less than \p other, 0 if they are equal, 1 if
   *         this vector is greater than \p other (by x, then by y).
   */
  int operator<=>(const Vector2d &other) const {
    if (x() < other.x()) {
      return -1;
    } else if (x() > other.x()) {
      return 1;
    } else if (y() < other.y()) {
      return -1;
    } else if (y() > other.y()) {
      return 1;
    }
    return 0;
  }

  /**
   * @brief Equality operator for comparing two vectors.
   * @param other The vector to compare against.
   * @return True if the vectors are equal, false otherwise.
   * @note For floating point vectors, is_near() is usually what you want.
   */
  constexpr bool operator==(const Vector2d &other) const {
    return x() == other.x() && y() == other.y();
  }

  /**
   * @brief Whether this vector is within a tolerance of another, per element.
   * @param other The other vector.
   * @param tolerance The largest difference allowed in each element.
   * @return True if |this[i] - other[i]| <= tolerance for each i.
   */
  bool is_near(const Vector2d &other, T tolerance) const {
    return std::abs(x() - other.x()) <= tolerance && std::abs(y() - other.y()) <= tolerance;
  }

  /**
   * @brief Index operator for vector elements.
   * @param index The index (0 = x, 1 = y). Not range-checked.
   * @return A mutable reference to the element.
   */
  constexpr T &operator[](size_t index) { return values_[index]; }

  /**
   * @brief Index operator for vector elements.
   * @param index The index (0 = x, 1 = y). Not range-checked.
   * @return The element.
   */
  constexpr const T &operator[](size_t index) const { return values_[index]; }

  /**
   * @brief Negate the vector.
   * @return The new vector which is the negative.
   */
  constexpr Vector2d operator-() const { return Vector2d(-x(), -y()); }

  /**
   * @brief Return a new vector which is the provided vector subtracted from
   *        this vector.
   * @param rhs The vector to subtract from this vector.
   * @return Resultant vector subtraction.
   */
  constexpr Vector2d operator-(const Vector2d &rhs) const {
    return Vector2d(x() - rhs.x(), y() - rhs.y());
  }

  /**
   * @brief Return the provided vector subtracted from this vector.
   * @param rhs The vector to subtract from this vector.
   * @return Resultant vector subtraction.
   */
  constexpr Vector2d &operator-=(const Vector2d &rhs) {
    *this = *this - rhs;
    return *this;
  }

  /**
   * @brief Return a new vector, which is the addition of this vector and the
   *        provided vector.
   * @param rhs The vector to add to this vector.
   * @return Resultant vector addition.
   */
  constexpr Vector2d operator+(const Vector2d &rhs) const {
    return Vector2d(x() + rhs.x(), y() + rhs.y());
  }

  /**
   * @brief Return the vector added with the provided vector.
   * @param rhs The vector to add to this vector.
   * @return Resultant vector addition.
   */
  constexpr Vector2d &operator+=(const Vector2d &rhs) {
    *this = *this + rhs;
    return *this;
  }

  /**
   * @brief Return a scaled version of the vector, multiplied by the provided
   *        value.
   * @param v Value the vector should be multiplied by.
   * @return Resultant scaled vector.
   */
  constexpr Vector2d operator*(const T &v) const { return Vector2d(x() * v, y() * v); }

  /**
   * @brief Return the vector multiplied by the provided value.
   * @param v Value the vector should be scaled by.
   * @return Resultant scaled vector.
   */
  constexpr Vector2d &operator*=(const T &v) {
    *this = *this * v;
    return *this;
  }

  /**
   * @brief Return a scaled version of the vector, divided by the provided
   *        value.
   * @param v Value the vector should be divided by. Dividing by 0 returns the
   *          vector unchanged.
   * @return Resultant scaled vector.
   */
  constexpr Vector2d operator/(const T &v) const {
    if (v == T(0)) {
      return *this;
    }
    return Vector2d(x() / v, y() / v);
  }

  /**
   * @brief Return the vector divided by the provided value.
   * @param v Value the vector should be divided by. Dividing by 0 leaves the
   *          vector unchanged.
   * @return Resultant scaled vector.
   */
  constexpr Vector2d &operator/=(const T &v) {
    *this = *this / v;
    return *this;
  }

  /**
   * @brief Return a scaled version of the vector, divided by the provided
   *        vector value. Scales x and y independently.
   * @param v Vector values the vector should be divided by. An element of 0
   *          leaves that element unchanged.
   * @return Resultant scaled vector.
   */
  constexpr Vector2d operator/(const Vector2d &v) const {
    return Vector2d(v.x() != T(0) ? x() / v.x() : x(), v.y() != T(0) ? y() / v.y() : y());
  }

  /**
   * @brief Return the vector divided by the provided vector values.
   * @param v Vector of values the vector should be divided by. An element of
   *          0 leaves that element unchanged.
   * @return Resultant scaled vector.
   */
  constexpr Vector2d &operator/=(const Vector2d &v) {
    *this = *this / v;
    return *this;
  }

  /**
   * @brief Element-wise (Hadamard) product.
   * @param other The other vector.
   * @return (x * other.x, y * other.y).
   */
  constexpr Vector2d scaled(const Vector2d &other) const {
    return Vector2d(x() * other.x(), y() * other.y());
  }

  /**
   * @brief Dot product of this vector with another vector.
   * @param other The second vector
   * @return The dot product (x1*x2 + y1*y2)
   */
  constexpr T dot(const Vector2d &other) const { return x() * other.x() + y() * other.y(); }

  /**
   * @brief The 2D cross product: the z part of the 3D cross product of the
   *        two vectors with z = 0.
   * @param other The second vector.
   * @return x1*y2 - y1*x2: > 0 when \p other is counter-clockwise from this
   *         vector, 0 when they are parallel.
   */
  constexpr T cross(const Vector2d &other) const { return x() * other.y() - y() * other.x(); }

  /**
   * @brief This vector turned a quarter turn counter-clockwise.
   * @return (-y, x).
   */
  constexpr Vector2d perpendicular() const { return Vector2d(-y(), x()); }

  /**
   * @brief Angle between this vector and another vector.
   * @note This function is only available if T is a floating point value.
   * @param other The second vector
   * @return The angle between the two vectors in radians.
   *         Returns 0 if either vector is a zero vector.
   *         Returns a value in the range [0, pi].
   * @note Uses atan2 of the cross and dot products, which stays accurate for
   *       nearly parallel vectors (where acos of the dot product does not).
   */
  T angle(const Vector2d &other) const requires std::is_floating_point<T>::value {
    return std::abs(signed_angle(other));
  }

  /**
   * @brief Signed angle between this vector and another vector.
   * @note This function is only available if T is a floating point value.
   * @param other The second vector
   * @return The angle between the two vectors in radians.
   *         Returns 0 if either vector is a zero vector.
   *         Returns a value in the range [-pi, pi], > 0 when \p other is
   *         counter-clockwise from this vector.
   * @details The angle is calculated using atan2 of the cross product and dot
   *          product of the two vectors. This method is more numerically
   *          stable than acos(dot(v1, v2) / (||v1|| * ||v2||)) and produces
   *          a result in the range of [-pi, pi].
   */
  T signed_angle(const Vector2d &other) const requires std::is_floating_point<T>::value {
    // unit vectors first, so very large or very small ones neither overflow nor
    // underflow in the products
    const Vector2d a = normalized();
    const Vector2d b = other.normalized();
    if (a.magnitude_squared() == T(0) || b.magnitude_squared() == T(0)) {
      return T(0);
    }
    return std::atan2(a.cross(b), a.dot(b));
  }

  /**
   * @brief Return normalized (unit length) version of the vector.
   * @return The normalized vector, or the vector unchanged if it is zero. An
   *         integer vector is divided by its truncated magnitude.
   */
  Vector2d normalized() const {
    T m = magnitude();
    if (m == T(0)) {
      return *this;
    }
    if constexpr (std::is_floating_point_v<T>) {
      if (!(std::isfinite(m) && m >= std::numeric_limits<T>::min())) {
        // very large (the magnitude overflows) or very small (dividing by a
        // subnormal loses digits): scale by the largest part first
        const T s = std::max(std::abs(x()), std::abs(y()));
        const Vector2d v = *this / s;
        return v / v.magnitude();
      }
    }
    return *this / m;
  }

  /**
   * @brief Normalize this vector in place (the zero vector stays zero).
   * @return This vector.
   */
  Vector2d &normalize() {
    *this = normalized();
    return *this;
  }

  /**
   * @brief The component of this vector along another.
   * @param onto The vector to project onto.
   * @return (this . u) u, with u = onto normalized; the zero vector if \p onto is zero.
   */
  Vector2d projected_onto(const Vector2d &onto) const requires std::is_floating_point_v<T> {
    const Vector2d u = onto.normalized();
    return u * dot(u);
  }

  /**
   * @brief Rotate the vector by \p radians.
   * @note This function is only available if T is a floating point value.
   * @param radians Amount of rotation (in radians) to rotate the vector by,
   *        counter-clockwise.
   * @return Rotated vector.
   */
  template <class U = T,
            typename std::enable_if<std::is_floating_point<U>::value>::type * = nullptr>
  Vector2d rotated(T radians) const {
    if (radians != T(0)) {
      const T c = std::cos(radians);
      const T s = std::sin(radians);
      return Vector2d(x() * c - y() * s, x() * s + y() * c);
    }
    return *this;
  }

protected:
  std::array<T, 2> values_{};
};

typedef Vector2d<float> Vector2f;    ///< Typedef for 32 bit floating point 2D vectors.
typedef Vector2d<double> Vector2f64; ///< Typedef for 64 bit floating point 2D vectors.
typedef Vector2d<int> Vector2i;      ///< Typedef for integer 2D vectors.
typedef Vector2d<uint8_t> Vector2u8; ///< Typedef for 8 bit integer 2D vectors.

/**
 * @brief Operator overload for scaling a vector v by a factor f.
 * @param f Scaling factor.
 * @param v Vector to be scaled.
 * @return Scaled vector (v*f).
 */
template <typename T>
[[maybe_unused]] static espp::Vector2d<T> operator*(auto f, const espp::Vector2d<T> &v) {
  // swap the order so we can use the templated operator* function
  return v * (T)f;
}

} // namespace espp

#include "vector2d_formatters.hpp"
