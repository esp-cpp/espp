#pragma once

#include <cmath>
#include <concepts>
#include <numbers>

#include "angle.hpp"

namespace espp {
/**
 * @brief How a motor's angle maps to a linkage joint's angle, and the joint's
 *        travel.
 *
 *   link = offset + motor / gear        (motor = gear * (link - offset))
 *
 * negated for an inverted motor. The link angle is in the linkage's plane
 * (rad, counter-clockwise, as FiveBar's q); the motor angle is what its
 * controller reports (rad, multiturn, at the motor's shaft).
 *
 * A link angle is the same direction plus any number of whole turns, so
 * before it becomes a motor angle it is unwrapped to within half a turn of
 * wrap_center. Put wrap_center at mid-travel: the wrap is then half a turn
 * from both ends, and a joint near the end of its travel cannot come out a
 * whole turn away (as it does when angles are wrapped about 0 and the travel
 * crosses +-pi).
 *
 * Calibration (offset), the linkage's assembly branch (FiveBar::Config) and
 * where the workspace starts are separate settings.
 */
template <std::floating_point T = float> struct JointMap {
  T offset{0};                   ///< the link angle when the motor reads 0, rad
  T gear{1};                     ///< motor turns per link turn (> 0)
  bool invert{false};            ///< the motor's positive direction turns the link clockwise
  T wrap_center{0};              ///< mid-travel, rad: link angles are taken within pi of it
  T min{-std::numbers::pi_v<T>}; ///< the link's lowest angle, rad (wrap_center - pi or more)
  T max{std::numbers::pi_v<T>};  ///< the link's highest angle, rad (wrap_center + pi or less)

  /// Every value finite, gear > 0, and wrap_center - pi <= min <= wrap_center
  /// <= max <= wrap_center + pi.
  bool is_valid() const {
    constexpr T pi = std::numbers::pi_v<T>;
    return std::isfinite(offset) && std::isfinite(gear) && gear > 0 && std::isfinite(wrap_center) &&
           std::isfinite(min) && std::isfinite(max) && wrap_center - pi <= min &&
           min <= wrap_center && wrap_center <= max && max <= wrap_center + pi;
  }

  /// The link angle for a motor angle (not wrapped: a multiturn motor's
  /// angle gives a continuous link angle).
  T to_link(T motor) const { return offset + sign() * motor / gear; }

  /// A link angle taken within half a turn of wrap_center.
  T unwrap(T link) const { return unwrap_angle(link, wrap_center); }

  /// The motor angle for a link angle (any number of turns: it is unwrapped first).
  T to_motor(T link) const { return sign() * gear * (unwrap(link) - offset); }

  /// Whether a link angle (any number of turns) is inside [min, max].
  bool contains(T link) const {
    if (!std::isfinite(link))
      return false;
    const T u = unwrap(link);
    return min <= u && u <= max;
  }

protected:
  T sign() const { return invert ? T(-1) : T(1); }
};
} // namespace espp
