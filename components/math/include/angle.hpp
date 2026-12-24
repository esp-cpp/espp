#pragma once

#include <cmath>
#include <concepts>
#include <numbers>

namespace espp {
/**
 * @brief Wrap an angle to [-pi, pi].
 * @param angle Radians.
 * @return The same direction, in [-pi, pi] (std::remainder: exact, and an
 *         angle exactly halfway, an odd multiple of pi, goes to the nearer
 *         even multiple of 2 pi).
 *
 * @note deg_to_rad() and rad_to_deg() are in fast_math.hpp.
 *
 * \section angle_ex1 Example
 * \snippet math_example.cpp angle example
 */
template <std::floating_point T> T wrap_angle(T angle) {
  constexpr T pi = std::numbers::pi_v<T>, two_pi = T(2) * pi;
  // up to about a turn and a half std::remainder()'s answer is this, which is much
  // quicker on a microcontroller and as exact: the two are within a factor of 2
  if (std::abs(angle) <= pi)
    return angle;
  if (std::abs(angle) < T(9)) // < 3 pi
    return angle > 0 ? angle - two_pi : angle + two_pi;
  return std::remainder(angle, two_pi);
}

/**
 * @brief Wrap an angle to [0, 2 pi).
 * @param angle Radians.
 * @return The same direction, in [0, 2 pi).
 */
template <std::floating_point T> T wrap_angle_positive(T angle) {
  constexpr T two_pi = T(2) * std::numbers::pi_v<T>;
  T a = std::fmod(angle, two_pi);
  if (a < T(0)) {
    a += two_pi;
  }
  // a tiny negative angle wraps to 2 pi itself in floating point
  return a >= two_pi ? T(0) : a;
}

/**
 * @brief The shortest signed rotation from one angle to another.
 * @param from Radians.
 * @param to Radians.
 * @return to - from, wrapped to [-pi, pi]: > 0 when the shortest way from
 *         \p from to \p to is counter-clockwise.
 */
template <std::floating_point T> T angle_difference(T from, T to) { return wrap_angle(to - from); }

/**
 * @brief Unwrap an angle: the same direction, the nearest to a reference.
 * @param angle Radians, any range (for example a reading wrapped to [-pi, pi]).
 * @param reference Radians: the previous unwrapped angle, or the middle of a
 *        joint's travel.
 * @return angle + 2 pi k for the integer k that puts it within pi of \p reference.
 * @details Use it to follow a wrapped reading continuously (unwrap each sample
 *          against the last), or to read a joint whose travel crosses +-pi
 *          (unwrap against the middle of its travel, so the whole range reads
 *          without a jump).
 */
template <std::floating_point T> T unwrap_angle(T angle, T reference) {
  return reference + angle_difference(reference, angle);
}

} // namespace espp
