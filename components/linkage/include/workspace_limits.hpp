#pragma once

#include <cmath>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "detail/linkage_math.hpp"
#include "detail/outline.hpp"
#include "linkage_parts.hpp"
#include "linkage_types.hpp"
#include "vector2d.hpp"

/// The kinds of limit a Workspace is made of, as plain data. Each measures a
/// pose as a margin: how far inside the limit it is, < 0 outside, in the unit
/// given here.
namespace espp {
namespace linkage {
/// What refused a pose (see Workspace).
enum class Reason : uint8_t {
  Inside = 0,  ///< nothing: it is in the workspace
  Invalid = 1, ///< the linkage or the limits are not usable (Workspace::is_valid())
  NoPose = 2,  ///< the links cannot get there (or not with every joint error)
  Stops = 3,   ///< past the linkage's own stops: its knee ranges or its travel
  Limit = 4,   ///< outside one of the limits
};

/**
 * @brief A driven joint's travel. Margin: rad.
 *
 * For a joint whose stops do not depend on the other one. FiveBar's knee ranges
 * and FourBar's travel are checked without it.
 */
template <std::floating_point T> struct JointRange {
  size_t joint{0};       ///< 0 for q_a (or the crank), 1 for q_b
  AngleRange<T> range{}; ///< modulo 2 pi

  /// The joint exists and the range is valid.
  bool is_valid(size_t joints) const { return joint < joints && range.is_valid(); }
  /// @brief The same limit in another floating point type.
  template <std::floating_point U> JointRange<U> cast() const {
    return {.joint = joint, .range = range.template cast<U>()};
  }
};

/**
 * @brief The joint angles a five-bar may have together. Margin: rad.
 *
 * For stops that depend on the other joint, as a bench study or a collision
 * sweep in joint space finds: an outline in the plane of (q_a, q_b), convex or
 * not. Angles are taken within half a turn of its middle, so it may cross +-pi.
 */
template <std::floating_point T> struct JointRegion {
  std::vector<Vector2d<T>> outline{}; ///< corners (q_a, q_b), rad

  /// Two joints, and an outline that encloses an area.
  bool is_valid(size_t joints) const { return joints == 2 && detail::usable_outline(outline, 3); }
  /// @brief The same limit in another floating point type.
  template <std::floating_point U> JointRegion<U> cast() const {
    return {.outline = detail::cast_outline<U>(outline)};
  }
};

/**
 * @brief Where a point of the linkage may be, or may not. Margin: length.
 *
 * For the tool, usually: the region a collision sweep of the CAD found clear, or
 * a zone to keep out of. An outline in the linkage's plane, convex or not.
 */
template <std::floating_point T> struct PointRegion {
  Point point{Point::Tool};           ///< the point kept in it
  std::vector<Vector2d<T>> outline{}; ///< corners in the plane
  bool keep_out{false};               ///< keep the point outside it instead

  /// An outline that encloses an area.
  bool is_valid() const { return detail::usable_outline(outline, 3); }
  /// @brief The same limit in another floating point type.
  template <std::floating_point U> PointRegion<U> cast() const {
    return {.point = point, .outline = detail::cast_outline<U>(outline), .keep_out = keep_out};
  }
};

/**
 * @brief The side of a line through two points that a third stays on. Margin:
 *        length, from the line.
 *
 * For links that cannot pass through each other because a pin is in the way: a
 * five-bar whose cranks are crossed stays crossed while each knee keeps to its
 * side of the other crank. The sign matters, not only the distance: past the
 * pin a pose is clear of it again, and unreachable.
 */
template <std::floating_point T> struct PointSide {
  Point start{Point::PivotA}; ///< the line starts here
  Point end{Point::KneeA};    ///< and goes through here, on past both
  Point point{Point::KneeB};  ///< the point kept on one side of it
  Side side{Side::Left};      ///< that side, looking from `start` to `end`

  /// Three different points.
  bool is_valid() const { return start != end && point != start && point != end; }
  /// @brief The same limit in another floating point type.
  template <std::floating_point U> PointSide<U> cast() const {
    return {.start = start, .end = end, .point = point, .side = side};
  }
};

/**
 * @brief Two parts that must not touch. Margin: length, the gap between them.
 *
 * Usually with Limit::keep, the gap to leave. Parts that overlap in the model
 * have a margin < 0 by how far, or minus infinity when there is no telling
 * which way is out (see linkage::gap()).
 */
template <std::floating_point T> struct Clearance {
  Part<T> a{}; ///< one part
  Part<T> b{}; ///< the other, on another body

  /// Two usable parts on different bodies (on one, the gap never changes).
  bool is_valid() const { return a.is_valid() && b.is_valid() && a.body != b.body; }
  /// @brief The same limit in another floating point type.
  template <std::floating_point U> Clearance<U> cast() const {
    return {.a = a.template cast<U>(), .b = b.template cast<U>()};
  }
};

/**
 * @brief How far to stay from the singular poses, where the motors lose the tool
 *        or their speeds run away. Margin: a sine.
 *
 * Both are |sin| of an angle between two links, 0 where they line up and 1 where
 * they are square (see FiveBar::Singularity, FourBar::Singularity).
 */
template <std::floating_point T> struct Conditioning {
  /// At least this between the links that hold the joint: a five-bar's distal
  /// links, a four-bar's coupler and rocker. Low, a load on the tool can move it
  /// against the motors. 0.64 (40 degrees) is a usual design rule.
  T holding{0};
  /// At least this between each driven link and the next: a five-bar's arms (the
  /// lower of the two), a four-bar's crank and coupler. Low, the tool hardly
  /// moves for a turn of the motor, and a tool speed takes a fast one.
  T moving{0};

  /// Both from 0 to less than 1, and one of them more than 0.
  bool is_valid() const {
    return holding >= 0 && holding < 1 && moving >= 0 && moving < 1 && holding + moving > 0;
  }
  /// @brief The same limit in another floating point type.
  template <std::floating_point U> Conditioning<U> cast() const {
    return {.holding = static_cast<U>(holding), .moving = static_cast<U>(moving)};
  }
};

/**
 * @brief The joint torques a load may need, held still. Margin: torque.
 *
 * Near a singular pose the torque for a load grows without bound, or the drives'
 * brakes stop holding it: this keeps to the poses where they do.
 */
template <std::floating_point T> struct HoldingTorque {
  /// The force the tool applies, in the plane: to hold a weight m g pulling -v,
  /// (0, m g).
  Vector2d<T> force{};
  Vector2d<T> max{}; ///< the most each joint can hold, > 0 (x for a four-bar's crank)

  /// A finite force, not zero, and torques > 0.
  bool is_valid(size_t joints) const {
    return detail::finite(force) && force.magnitude_squared() > 0 && detail::positive(max.x()) &&
           (joints < 2 || detail::positive(max.y()));
  }
  /// @brief The same limit in another floating point type.
  template <std::floating_point U> HoldingTorque<U> cast() const {
    return {.force = Vector2d<U>(static_cast<U>(force.x()), static_cast<U>(force.y())),
            .max = Vector2d<U>(static_cast<U>(max.x()), static_cast<U>(max.y()))};
  }
};
} // namespace linkage
} // namespace espp
