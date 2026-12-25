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
  NoPose = 2,  ///< the links cannot get there (or not with every joint error), or a move there
               ///< cannot be followed closely enough
  Stops = 3,   ///< past the linkage's own stops: its knee ranges or its travel
  Limit = 4,   ///< outside one of the limits
  /// Nothing, but only for a move: it starts outside, never gets further out and
  /// ends still outside (Move::check; Workspace::check() of its last pose says of what).
  Returning = 5,
};

/**
 * @brief A driven joint's travel. Margin: rad.
 *
 * For a joint whose stops do not depend on the other one; a joint without stops
 * needs no limit. FiveBar's knee ranges and FourBar's travel are checked without it.
 */
template <std::floating_point T> struct JointRange {
  size_t joint{0};       ///< 0 for q_a (or the crank), 1 for q_b
  AngleRange<T> range{}; ///< modulo 2 pi, less than a whole turn: set it

  /// The joint exists, and the range is valid and leaves something out (one of a
  /// whole turn limits nothing: it was not set, or it is in degrees).
  bool is_valid(size_t joints) const {
    return joint < joints && range.is_valid() && !range.whole_turn();
  }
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

  /// Two joints, and an outline that goes round an area once, whose edges do not
  /// cross and which spans less than a whole turn of either joint (more is in degrees).
  bool is_valid(size_t joints) const {
    if (joints != 2 || !detail::usable_outline(outline, 3))
      return false;
    const auto box = detail::box_of(outline);
    return !AngleRange<T>{box.min.x(), box.max.x()}.whole_turn() &&
           !AngleRange<T>{box.min.y(), box.max.y()}.whole_turn();
  }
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
 *
 * Draw a zone to keep out of deep: over everything behind the thing in the way,
 * not only its thickness. The way out of a zone is taken to be the nearest, so a
 * machine pushed more than halfway through a thin one could come out of the far
 * side (see Workspace, "Getting back in").
 */
template <std::floating_point T> struct PointRegion {
  Point point{Point::Tool};           ///< the point kept in it
  std::vector<Vector2d<T>> outline{}; ///< corners in the plane
  bool keep_out{false};               ///< keep the point outside it instead

  /// An outline that goes round an area once, whose edges do not cross.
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
 *
 * Between two poses of a move that are checked the line turns as well. Keep one and a half
 * steps (see Workspace), and more when the third point is further from the two than they are
 * from each other: by as many times.
 */
template <std::floating_point T> struct PointSide {
  Point start{Point::PivotA}; ///< the line starts here
  Point end{Point::KneeA};    ///< and goes through here, on past both
  Point point{Point::KneeB};  ///< the point kept on one side of it
  Side side{Side::Left};      ///< that side, looking from `start` to `end`

  /// Three different points. (A workspace also refuses points that are always in
  /// one place, or on one link, on its linkage: nothing changes how far to a side
  /// they are. The side of some others, as the two knees and the joint, is the
  /// assembly's, so only a Limit::keep makes them a limit.)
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
 * have a margin < 0 by the shortest move that takes them apart, or minus infinity
 * when one is not convex (see linkage::gap()): then no move is allowed, not even out.
 * Where a machine may be found like that, give such a part as convex pieces, each in
 * a limit of its own.
 *
 * A pin without a Part::radius is a point, which is never in a line or another point: at most it
 * touches them. So against a bar without a radius, or another such pin, it limits nothing, and a
 * workspace does not take it unless there is something to keep. (To measure how far apart they
 * are, ask linkage::gap().)
 */
template <std::floating_point T> struct Clearance {
  Part<T> a{}; ///< one part
  Part<T> b{}; ///< the other, on another body

  /// Two usable parts on different bodies (on one, the gap never changes). (A workspace also
  /// refuses a point without a radius against a line or another point, unless there is a
  /// Limit::keep, which is not known here.)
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
 * they are square (see FiveBar::Singularity, FourBar::Singularity). Limit::keep adds to
 * both of them, also to one left at 0. The margin is the lower of the two: a machine
 * found too low in one may get as low in the other on its way back. Give them as two
 * limits for each to hold by itself.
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
 * brakes stop holding it: this keeps to the poses where they do. The margin is what the
 * joint that is nearer to its limit has to spare: a machine found with one joint over
 * may get the other as far over on its way back. Give them as two limits, the other
 * joint's `max` a large number in each, for both to hold by themselves.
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
