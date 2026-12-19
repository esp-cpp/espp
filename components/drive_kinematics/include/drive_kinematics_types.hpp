#pragma once

#include <cmath>
#include <numbers>

namespace espp {
/**
 * @brief A planar body velocity (or, over a step, a body displacement), in the
 *        body's own frame.
 *
 * REP-103: x forward, y left, rotation counter-clockwise seen from above (about
 * +z, up). SI units: m/s and rad/s (or m and rad for a displacement).
 */
struct Twist2d {
  float vx{0.0f}; ///< forward, m/s (> 0 forward)
  float vy{0.0f}; ///< sideways, m/s (> 0 to the left); 0 for a differential drive
  float wz{0.0f}; ///< turn rate, rad/s (> 0 counter-clockwise, a left turn)

  /// Element-wise equality.
  bool operator==(const Twist2d &) const = default;

  /// This twist times a scalar.
  Twist2d operator*(float s) const { return {vx * s, vy * s, wz * s}; }
};

/**
 * @brief A planar pose: where a body is in a fixed frame (e.g. ROS's odom frame,
 *        REP-105), with its heading.
 *
 * Double precision: a pose integrated over a long drive keeps its small steps.
 */
struct Pose2d {
  double x{0.0};   ///< m
  double y{0.0};   ///< m
  double yaw{0.0}; ///< rad, counter-clockwise from +x, wrapped to [-pi, pi]

  /// Element-wise equality.
  bool operator==(const Pose2d &) const = default;
};

/**
 * @brief Wrap an angle to [-pi, pi].
 * @param angle Radians.
 * @return The same direction, in [-pi, pi].
 */
inline double wrap_angle(double angle) { return std::remainder(angle, 2.0 * std::numbers::pi); }
} // namespace espp

#include "drive_kinematics_formatters.hpp"
