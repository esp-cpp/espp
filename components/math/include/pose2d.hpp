#pragma once

#include <cmath>
#include <type_traits>

#include "angle.hpp"
#include "twist2d.hpp"
#include "vector2d.hpp"

namespace espp {
/**
 * @brief A planar pose: where a body is in a frame (e.g. ROS's odom frame,
 *        REP-105), with its heading. Also a rigid 2D transform, from the
 *        body's frame to the frame it is in.
 *
 * REP-103: x forward, y left, yaw counter-clockwise from +x seen from above.
 * SI units: m and rad.
 *
 * An aggregate: Pose2d{x, y, yaw} and designated initializers both work.
 * Pose2d is the double version: a pose integrated over a long drive keeps its
 * small steps.
 *
 * Composition reads like frames: if \c a is B's pose in frame A and \c b is C's
 * pose in frame B, then a.compose(b) (or a * b) is C's pose in frame A, and
 * a.transform(p) takes a point p from B's frame to A's.
 *
 * \section pose2d_ex1 Example
 * \snippet math_example.cpp pose2d example
 */
template <typename T> struct BasicPose2d {
  static_assert(std::is_floating_point_v<T>, "BasicPose2d needs a floating point type");

  T x{0};   ///< m
  T y{0};   ///< m
  T yaw{0}; ///< rad, counter-clockwise from +x, wrapped to [-pi, pi]

  /// Element-wise equality.
  constexpr bool operator==(const BasicPose2d &) const = default;

  /// @brief The identity: the origin, facing +x.
  static constexpr BasicPose2d identity() { return {}; }

  /**
   * @brief A pose from a position and a heading.
   * @param translation The position, m.
   * @param yaw The heading, rad (wrapped to [-pi, pi]).
   * @return The pose.
   */
  static BasicPose2d from(const Vector2d<T> &translation, T yaw) {
    return {translation.x(), translation.y(), wrap_angle(yaw)};
  }

  /// @brief The position, as a vector.
  constexpr Vector2d<T> translation() const { return Vector2d<T>(x, y); }

  /// Whether every element is finite.
  bool is_finite() const { return std::isfinite(x) && std::isfinite(y) && std::isfinite(yaw); }

  /// @brief This pose with its yaw wrapped to [-pi, pi].
  BasicPose2d wrapped() const { return {x, y, wrap_angle(yaw)}; }

  /**
   * @brief Take a point from this pose's frame to the frame the pose is in.
   * @param point The point, in this pose's frame.
   * @return R(yaw) point + (x, y).
   */
  Vector2d<T> transform(const Vector2d<T> &point) const {
    const T c = std::cos(yaw), s = std::sin(yaw);
    return Vector2d<T>(x + c * point.x() - s * point.y(), y + s * point.x() + c * point.y());
  }

  /**
   * @brief Rotate a direction (a vector with no position, such as a velocity)
   *        from this pose's frame to the frame the pose is in.
   * @param direction The vector, in this pose's frame.
   * @return R(yaw) direction.
   */
  Vector2d<T> rotate(const Vector2d<T> &direction) const { return direction.rotated(yaw); }

  /**
   * @brief Compose two poses: \p rhs is given in this pose's frame.
   * @param rhs A pose in this pose's frame.
   * @return \p rhs in the frame this pose is in (yaw wrapped to [-pi, pi]).
   */
  BasicPose2d compose(const BasicPose2d &rhs) const {
    const Vector2d<T> p = transform(rhs.translation());
    return {p.x(), p.y(), wrap_angle(yaw + rhs.yaw)};
  }

  /// @brief compose(): \c a * \c b is \c b, given in \c a's frame, in the frame \c a is in.
  BasicPose2d operator*(const BasicPose2d &rhs) const { return compose(rhs); }

  /**
   * @brief The inverse transform: the frame this pose is in, seen from the pose.
   * @return The pose p with compose(p) == identity().
   */
  BasicPose2d inverse() const {
    const T c = std::cos(yaw), s = std::sin(yaw);
    return {-c * x - s * y, s * x - c * y, wrap_angle(-yaw)};
  }

  /**
   * @brief Another pose, seen from this one.
   * @param other A pose in the same frame as this one.
   * @return \p other in this pose's frame: inverse().compose(other).
   */
  BasicPose2d between(const BasicPose2d &other) const { return inverse().compose(other); }

  /**
   * @brief The SE(2) exponential: the pose reached by moving with a constant
   *        twist for unit time, from the identity.
   * @param d A body displacement: vx and vy in m, wz in rad (a velocity times
   *          a time step).
   * @return The end pose: a straight line, or an arc of constant curvature.
   */
  template <typename U> static BasicPose2d exp(const BasicTwist2d<U> &d) {
    const T vx = static_cast<T>(d.vx), vy = static_cast<T>(d.vy), th = static_cast<T>(d.wz);
    T dx, dy;
    if (std::abs(th) < T(1e-9)) {
      dx = vx;
      dy = vy;
    } else {
      // the chord of the arc. (1 - cos th) / th as 2 sin^2(th / 2) / th, which
      // keeps its precision for small turns
      const T s = std::sin(th) / th;
      const T h = std::sin(T(0.5) * th);
      const T c = T(2) * h * h / th;
      dx = s * vx - c * vy;
      dy = c * vx + s * vy;
    }
    return {dx, dy, wrap_angle(th)};
  }

  /**
   * @brief The SE(2) logarithm: the displacement that exp() maps to this pose.
   * @return The body displacement (m, m, rad) of the constant-twist path from
   *         the identity to this pose that turns by this pose's yaw (wrapped
   *         to [-pi, pi]).
   */
  BasicTwist2d<T> log() const {
    const T th = wrap_angle(yaw);
    if (std::abs(th) < T(1e-9)) {
      return {x, y, th};
    }
    // invert exp's [[s, -c], [c, s]], s = sin th / th, c = (1 - cos th) / th
    const T s = std::sin(th) / th;
    const T h = std::sin(T(0.5) * th);
    const T c = T(2) * h * h / th;
    const T det = s * s + c * c;
    return {(s * x + c * y) / det, (-c * x + s * y) / det, th};
  }

  /**
   * @brief Move by a body displacement, in this pose's frame: compose(exp(d)).
   * @param d The displacement over the step (vx and vy in m, wz in rad), in
   *          the body's frame at the start of the step.
   * @return The new pose.
   */
  template <typename U> BasicPose2d moved_by(const BasicTwist2d<U> &d) const {
    return compose(exp(d));
  }

  /**
   * @brief Whether this pose is within tolerances of another.
   * @param other The other pose.
   * @param tolerance The largest difference allowed in x and in y, m.
   * @param angle_tolerance The largest difference allowed in yaw (the shortest
   *        way round), rad.
   * @return True if both are within their tolerances.
   */
  bool is_near(const BasicPose2d &other, T tolerance, T angle_tolerance) const {
    return std::abs(x - other.x) <= tolerance && std::abs(y - other.y) <= tolerance &&
           std::abs(angle_difference(yaw, other.yaw)) <= angle_tolerance;
  }

  /**
   * @brief The same pose in another floating point type.
   * @return The pose with each element cast to U.
   */
  template <typename U> constexpr BasicPose2d<U> cast() const {
    return {static_cast<U>(x), static_cast<U>(y), static_cast<U>(yaw)};
  }
};

/// A planar pose in double: what odometry integrates.
using Pose2d = BasicPose2d<double>;
/// A planar pose in float.
using Pose2f = BasicPose2d<float>;
} // namespace espp

#include "pose2d_formatters.hpp"
