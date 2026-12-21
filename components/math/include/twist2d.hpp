#pragma once

#include <cmath>
#include <type_traits>

namespace espp {
/**
 * @brief A planar body velocity (or, over a step, a body displacement), in the
 *        body's own frame.
 *
 * REP-103: x forward, y left, rotation counter-clockwise seen from above (about
 * +z, up). SI units: m/s and rad/s (or m and rad for a displacement).
 *
 * An aggregate: Twist2d{vx, vy, wz} and designated initializers both work.
 *
 * \section twist2d_ex1 Example
 * \snippet math_example.cpp pose2d example
 */
template <typename T> struct BasicTwist2d {
  static_assert(std::is_floating_point_v<T>, "BasicTwist2d needs a floating point type");

  T vx{0}; ///< forward, m/s (> 0 forward)
  T vy{0}; ///< sideways, m/s (> 0 to the left); 0 for a differential drive
  T wz{0}; ///< turn rate, rad/s (> 0 counter-clockwise, a left turn)

  /// Element-wise equality.
  constexpr bool operator==(const BasicTwist2d &) const = default;

  /// This twist times a scalar.
  constexpr BasicTwist2d operator*(T s) const { return {vx * s, vy * s, wz * s}; }

  /// The element-wise sum of two twists.
  constexpr BasicTwist2d operator+(const BasicTwist2d &rhs) const {
    return {vx + rhs.vx, vy + rhs.vy, wz + rhs.wz};
  }

  /// The element-wise difference of two twists.
  constexpr BasicTwist2d operator-(const BasicTwist2d &rhs) const {
    return {vx - rhs.vx, vy - rhs.vy, wz - rhs.wz};
  }

  /// The twist negated.
  constexpr BasicTwist2d operator-() const { return {-vx, -vy, -wz}; }

  /// Whether every element is finite.
  bool is_finite() const { return std::isfinite(vx) && std::isfinite(vy) && std::isfinite(wz); }

  /**
   * @brief Whether this twist is within a tolerance of another, per element.
   * @param other The other twist.
   * @param tolerance The largest difference allowed in each element.
   * @return True if each of vx, vy and wz differs by at most \p tolerance.
   */
  bool is_near(const BasicTwist2d &other, T tolerance) const {
    return std::abs(vx - other.vx) <= tolerance && std::abs(vy - other.vy) <= tolerance &&
           std::abs(wz - other.wz) <= tolerance;
  }

  /**
   * @brief The same twist in another floating point type.
   * @return The twist with each element cast to U.
   */
  template <typename U> constexpr BasicTwist2d<U> cast() const {
    return {static_cast<U>(vx), static_cast<U>(vy), static_cast<U>(wz)};
  }
};

/// A planar body velocity or displacement in float: what the drive kinematics
/// take and give.
using Twist2d = BasicTwist2d<float>;
/// A planar body velocity or displacement in double.
using Twist2f64 = BasicTwist2d<double>;
} // namespace espp

#include "twist2d_formatters.hpp"
