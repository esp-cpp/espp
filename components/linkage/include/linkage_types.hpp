#pragma once

#include <cmath>
#include <concepts>
#include <cstdint>
#include <limits>
#include <numbers>

namespace espp {
namespace linkage {
/// Which way a knee bends: the link after the knee turns counter-clockwise or
/// clockwise from the link before it.
enum class Bend : uint8_t {
  Ccw = 0, ///< the distal link turns counter-clockwise from the proximal one
  Cw = 1,  ///< the distal link turns clockwise from the proximal one
};

/// The side of a directed line a point is on.
enum class Side : uint8_t {
  Left = 0,  ///< counter-clockwise of the line's direction
  Right = 1, ///< clockwise of the line's direction
};

/// The moving links of a four-bar other than the crank.
enum class Link : uint8_t {
  Coupler = 0, ///< from the crank's pin to the joint
  Rocker = 1,  ///< from its own fixed pivot to the joint
};

/**
 * @brief A range of angles taken modulo 2 pi, so a range across +-pi works.
 *
 * An angle is inside when it is min plus a turn of 0 to (max - min), after
 * adding any number of whole turns. A range of a whole turn or more contains
 * every angle.
 */
template <std::floating_point T> struct AngleRange {
  T min{-std::numbers::pi_v<T>}; ///< rad
  T max{std::numbers::pi_v<T>};  ///< rad (>= min)

  /// Both finite and min <= max.
  bool is_valid() const { return std::isfinite(min) && std::isfinite(max) && min <= max; }
  /// Whether it is a whole turn or more, so contains every angle.
  bool whole_turn() const { return max - min >= 2 * std::numbers::pi_v<T>; }

  /**
   * @brief Whether an angle is inside the range.
   * @param angle Rad, any number of turns.
   * @param margin How far past either end still counts as inside, rad (less
   *        than 0: how far inside the ends it must be). A joint parked on its
   *        limit reads a little to either side of it, so check a measured
   *        angle with the settling error allowed there, a target with 0.
   * @return True inside. The ends are inside, to T's rounding (a few epsilon
   *         of the angles), so a limit is inside its own range however it was
   *         computed.
   */
  bool contains(T angle, T margin = T(0)) const {
    constexpr T two_pi = 2 * std::numbers::pi_v<T>;
    if (!std::isfinite(angle) || !std::isfinite(margin) || !is_valid())
      return false;
    const T slack = margin + T(8) * std::numeric_limits<T>::epsilon() *
                                 (two_pi + std::abs(angle) + std::abs(min));
    const T width = max - min + 2 * slack;
    if (width >= two_pi)
      return true;
    T offset = std::fmod(angle - (min - slack), two_pi);
    if (offset < 0)
      offset += two_pi;
    return offset <= width;
  }

  /**
   * @brief How far inside the range an angle is.
   * @param angle Rad, any number of turns.
   * @return The turn to the nearer end, rad: > 0 inside, < 0 outside; infinite
   *         for a range of a whole turn or more, NaN when the angle is not finite
   *         or the range is not valid.
   */
  T depth(T angle) const {
    constexpr T whole = 2 * std::numbers::pi_v<T>;
    if (!std::isfinite(angle) || !is_valid())
      return std::numeric_limits<T>::quiet_NaN();
    if (whole_turn())
      return std::numeric_limits<T>::infinity();
    // from the middle of the range, the shorter way round
    const T from_middle = std::remainder(angle - (min + max) / 2, whole);
    return (max - min) / 2 - std::abs(from_middle);
  }

  /// @brief The same range in another floating point type.
  template <std::floating_point U> constexpr AngleRange<U> cast() const {
    return {static_cast<U>(min), static_cast<U>(max)};
  }
};
} // namespace linkage
} // namespace espp
