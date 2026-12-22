#pragma once

#include <cmath>
#include <concepts>
#include <limits>
#include <numbers>

#include "angle.hpp"
#include "linkage_types.hpp"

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

  /// The link's speed for a motor's (rad/s).
  T to_link_velocity(T motor) const { return sign() * motor / gear; }

  /// The motor's speed for a link's (rad/s).
  T to_motor_velocity(T link) const { return sign() * gear * link; }

  /// The torque at the link for a motor's (N m), through a gearbox with no losses.
  T to_link_torque(T motor) const { return sign() * gear * motor; }

  /// The motor torque that puts a torque on the link (N m), through a gearbox
  /// with no losses: FiveBar::joint_torques() to what the motor must give.
  T to_motor_torque(T link) const { return sign() * link / gear; }

  /**
   * @brief Whether a link angle is inside the travel, [min, max].
   * @param link The angle, rad, any number of turns.
   * @param margin How far past either end still counts as inside, rad: 0 for a
   *        target, the settling error allowed there for a measured angle.
   * @return True inside; the ends are inside to T's rounding, so an angle
   *         sent to the motor and read back at a limit still is.
   */
  bool contains(T link, T margin = T(0)) const {
    return linkage::AngleRange<T>{min, max}.contains(link, margin + rounding());
  }

  /// @brief The same map in another floating point type.
  template <std::floating_point U> constexpr JointMap<U> cast() const {
    return {.offset = static_cast<U>(offset),
            .gear = static_cast<U>(gear),
            .invert = invert,
            .wrap_center = static_cast<U>(wrap_center),
            .min = static_cast<U>(min),
            .max = static_cast<U>(max)};
  }

protected:
  T sign() const { return invert ? T(-1) : T(1); }
  /// What a link angle can pick up going to the motor and back.
  T rounding() const { return T(8) * std::numeric_limits<T>::epsilon() * std::abs(offset); }
};
} // namespace espp
