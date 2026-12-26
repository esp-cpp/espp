#pragma once

#include <algorithm>
#include <cmath>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <utility>
#include <vector>

#include "collision.hpp"
#include "detail/linkage_math.hpp"
#include "detail/outline.hpp"
#include "vector2d.hpp"

namespace espp {
namespace linkage {
/// What a part is fixed to.
enum class Body : uint8_t {
  Ground = 0,    ///< the plane: its origin and axes
  Tool = 1,      ///< moves with the tool and never turns: origin at the tool, the plane's axes
  ProximalA = 2, ///< a five-bar's arm A: from pivot A, x toward knee A
  DistalA = 3,   ///< from knee A, x toward the joint (it carries the tool)
  ProximalB = 4, ///< a five-bar's arm B: from pivot B, x toward knee B
  DistalB = 5,   ///< from knee B, x toward the joint
  Crank = 6,     ///< a four-bar's: from pivot A, x toward the crank's pin
  Coupler = 7,   ///< from the crank's pin, x toward the joint
  Rocker = 8,    ///< from pivot B, x toward the joint
};

/// A point of a linkage.
enum class Point : uint8_t {
  Tool = 0,     ///< the tool
  Joint = 1,    ///< a five-bar's shared joint, a four-bar's coupler to its rocker
  PivotA = 2,   ///< the fixed pivot of arm A or of the crank
  PivotB = 3,   ///< the fixed pivot of arm B or of the rocker
  KneeA = 4,    ///< a five-bar's
  KneeB = 5,    ///< a five-bar's
  CrankPin = 6, ///< a four-bar's: the crank to its coupler
};

/// Where a body is in the linkage's plane.
template <std::floating_point T> struct Frame {
  Vector2d<T> origin{};                     ///< its origin
  Vector2d<T> along{Vector2d<T>::unit_x()}; ///< its x axis, a unit vector (y is a quarter turn on)

  /// A point of the body, in the plane.
  Vector2d<T> to_plane(const Vector2d<T> &p) const { return origin + turn_to_plane(p); }
  /// A point of the plane, in the body.
  Vector2d<T> to_body(const Vector2d<T> &p) const { return turn_to_body(p - origin); }
  /// A direction of the body, in the plane.
  Vector2d<T> turn_to_plane(const Vector2d<T> &v) const {
    return along * v.x() + along.perpendicular() * v.y();
  }
  /// A direction of the plane, in the body.
  Vector2d<T> turn_to_body(const Vector2d<T> &v) const {
    return Vector2d<T>{along.dot(v), along.cross(v)};
  }
};

/**
 * @brief The shape of something fixed to a link, or to the ground, seen in the
 *        linkage's plane: what the solvers do not know about.
 *
 * One point is a pin (or a wheel), two a bar with round ends, three or more a
 * closed outline, convex or not, its corners in order either way round. `radius`
 * is added all round: a pin's radius, half a bar's width, a fillet, or a cable's
 * bulk. Give a shape that is not convex (dents of up to 1/100000 of its size do not
 * count: they are a file's rounding; nor do those its coordinates round by, in float
 * about 1 um for each metre from its body's origin) as a few that are, each in a limit
 * of its own: gap() then tells how far in a machine is that is found touching it, and
 * so whether a move takes it out. For one that is not convex it cannot.
 *
 * Give one part for each layer that matters: two parts that pass each other in
 * different planes should not be compared.
 */
template <std::floating_point T> struct Part {
  Body body{Body::Ground};            ///< what it is fixed to
  std::vector<Vector2d<T>> outline{}; ///< in that body's frame
  T radius{0};                        ///< added all round, >= 0

  /// Finite, with at least one point; an outline of three or more encloses an
  /// area, goes round it once and its edges do not cross.
  bool is_valid() const {
    return std::isfinite(radius) && radius >= 0 && linkage::detail::usable_outline(outline, 1);
  }

  /**
   * @brief A part given as drawn in one pose of the machine, as in its CAD.
   * @param body What it is fixed to.
   * @param frame Where that body is in the drawing (Workspace::frame(), of a
   *        workspace with no limits yet).
   * @param drawn The outline in the plane, in that pose.
   * @param radius Added all round.
   * @return The part. One that is convex but for the drawing's rounding, which is more
   *         a long way from its origin, is given its convex hull: nothing that was drawn
   *         is left out.
   */
  static Part from_drawing(Body body, const Frame<T> &frame, std::vector<Vector2d<T>> drawn,
                           T radius = T(0)) {
    if (linkage::detail::usable_outline(drawn, 3)) {
      const T rounding =
          T(8) * std::numeric_limits<T>::epsilon() * linkage::detail::reach_of(drawn);
      if (linkage::detail::is_convex(drawn, rounding))
        drawn = linkage::detail::hull_of(std::move(drawn));
    }
    std::transform(drawn.begin(), drawn.end(), drawn.begin(),
                   [&](const auto &p) { return frame.to_body(p); });
    return {.body = body, .outline = std::move(drawn), .radius = radius};
  }

  /// @brief The same part in another floating point type.
  template <std::floating_point U> Part<U> cast() const {
    return {.body = body,
            .outline = linkage::detail::cast_outline<U>(outline),
            .radius = static_cast<U>(radius)};
  }
};

/// What gap() can use about a part, worked out once: a circle round it, in its
/// body's frame, to skip parts that are far apart.
template <std::floating_point T> struct Bounds {
  Vector2d<T> centre{}; ///< in the body's frame
  /// Reaches every point of the part, its own radius included. Not a number when the part is not
  /// valid, or when this was not worked out.
  T radius{std::numeric_limits<T>::quiet_NaN()};
  bool convex{false}; ///< whether its outline is, but for the dents Part does not count

  /// Round a part.
  static Bounds of(const Part<T> &part) {
    if (!part.is_valid())
      return {.radius = std::numeric_limits<T>::quiet_NaN()};
    const auto [x_min, x_max] =
        std::minmax_element(part.outline.begin(), part.outline.end(),
                            [](const auto &a, const auto &b) { return a.x() < b.x(); });
    const auto [y_min, y_max] =
        std::minmax_element(part.outline.begin(), part.outline.end(),
                            [](const auto &a, const auto &b) { return a.y() < b.y(); });
    Bounds b{.centre = Vector2d<T>{(x_min->x() + x_max->x()) / 2, (y_min->y() + y_max->y()) / 2},
             .radius = 0};
    for (const auto &p : part.outline)
      b.radius = std::max(b.radius, p.distance(b.centre));
    b.radius += part.radius;
    // (turning a part into its body's frame rounds its corners, also a small one's)
    b.convex =
        linkage::detail::is_convex(part.outline, T(8) * std::numeric_limits<T>::epsilon() *
                                                     linkage::detail::reach_of(part.outline));
    return b;
  }
};

namespace detail {
/**
 * linkage::gap(), for two parts that are asked about in one pose after another, near
 * each other: the direction in the plane that they were apart along the last time is
 * kept, along which they usually still are, and that is quick to tell.
 */
template <std::floating_point T> class GapFinder {
public:
  /// As linkage::gap(). The parts and their bounds have to stay where they are, and
  /// `axis` is the direction kept: zero at first.
  GapFinder(const Part<T> &a, const Bounds<T> &bounds_a, const Part<T> &b,
            const Bounds<T> &bounds_b, T enough, T rounding, Vector2d<T> &axis)
      : a_(a)
      , b_(b)
      , bounds_a_(bounds_a)
      , bounds_b_(bounds_b)
      , enough_(std::max(enough, T(0)))
      , rounding_(rounding)
      , circles_(enough_ + bounds_a.radius + bounds_b.radius)
      , strip_(enough_ + a.radius + b.radius)
      , axis_(axis) {}

  /// The gap with their bodies here.
  T operator()(const Frame<T> &frame_a, const Frame<T> &frame_b) {
    const Vector2d<T> between =
        frame_b.to_plane(bounds_b_.centre) - frame_a.to_plane(bounds_a_.centre);
    const T distance_squared = between.magnitude_squared();
    if (!std::isfinite(distance_squared))
      return std::numeric_limits<T>::quiet_NaN();
    // the circles round them, then a strip between them: neither needs a root or a division
    if (distance_squared >= circles_ * circles_)
      return enough_;
    if (!(axis_.magnitude_squared() > 0))
      axis_ = between;
    if (apart_along(a_.outline, frame_a.turn_to_body(axis_), b_.outline,
                    frame_b.turn_to_body(axis_), axis_.dot(frame_b.origin - frame_a.origin),
                    strip_))
      return enough_;
    // they may still be, along another direction
    if (a_.outline.size() * b_.outline.size() >= kManyPairs) {
      if (const auto known = between_hulls(frame_a, frame_b))
        return *known;
    }
    return measure(frame_a, frame_b);
  }

protected:
  /// From how many pairs of their corners on it is quicker to ask collision first: measure() looks
  /// at each pair of edges. (On an ESP32-S3 6 corners each took a little longer so, 8 each 4/5 of
  /// the time and 20 each 1/4.)
  static constexpr size_t kManyPairs = 48;

  /// The gap as far as the hulls of the two tell, and the direction it is along: `enough` where
  /// those are that far apart, as what is in them is then too, whatever its shape, and that of
  /// two convex ones. Nothing for others, and where collision would not tell it well enough.
  std::optional<T> between_hulls(const Frame<T> &frame_a, const Frame<T> &frame_b) {
    // It stops at what it rounds by, which goes by how far the corners are from the origin of the
    // first one's body. So the one that is nearer to its own is the first. If that is too much as
    // well, a machine found outside a limit could seem to be further out than it is, and be let
    // go further.
    const T far_a = bounds_a_.centre.magnitude(), far_b = bounds_b_.centre.magnitude();
    const T sizes = bounds_a_.radius + bounds_b_.radius;
    const T between =
        frame_a.to_plane(bounds_a_.centre).distance(frame_b.to_plane(bounds_b_.centre));
    const T reach = 2 * std::min(far_a, far_b) + between + sizes;
    const T allowed = rounding_ > 0 ? rounding_ : length_tolerance(between + sizes);
    if (!(T(32) * std::numeric_limits<T>::epsilon() * reach <= allowed / 2))
      return std::nullopt;
    return far_a <= far_b ? between_hulls(a_, frame_a, b_, frame_b, T(1))
                          : between_hulls(b_, frame_b, a_, frame_a, T(-1));
  }
  /// The same with the first one given first: `side` is 1 when that is a, and -1 when it is b.
  std::optional<T> between_hulls(const Part<T> &first, const Frame<T> &frame_first,
                                 const Part<T> &second, const Frame<T> &frame_second,
                                 const T &side) {
    const collision::HullView2<T> hull_a{first.outline}, hull_b{second.outline};
    const collision::Frame2<T> at_a{frame_first.origin, frame_first.along},
        at_b{frame_second.origin, frame_second.along};
    collision::Hint<Vector2d<T>> hint{axis_ * side};
    if (!bounds_a_.convex || !bounds_b_.convex) {
      if (!collision::are_apart(hull_a, at_a, hull_b, at_b, strip_, hint))
        return std::nullopt;
      axis_ = hint.direction * side;
      return enough_;
    }
    const auto found =
        collision::signed_distance(hull_a, at_a, hull_b, at_b, {.enough = strip_}, hint);
    const bool is_far = found.distance >= strip_;
    if (!is_far && found.known != collision::Known::Exactly)
      return std::nullopt;
    axis_ = found.normal * side;
    return is_far ? enough_ : found.distance - a_.radius - b_.radius;
  }

  /// The gap itself, and the direction it is along.
  T measure(const Frame<T> &frame_a, const Frame<T> &frame_b) {
    // everything in a's frame: only b's points need moving
    const Frame<T> b_in_a{.origin = frame_a.to_body(frame_b.origin),
                          .along = frame_a.turn_to_body(frame_b.along)};
    const T apart = std::sqrt(b_in_a.origin.magnitude_squared());
    const T touching =
        std::max(rounding_, length_tolerance(apart + bounds_a_.radius + bounds_b_.radius));
    Vector2d<T> way;
    const T gap = outline_gap(
        a_.outline, b_.outline, [&](const Vector2d<T> &p) { return b_in_a.to_plane(p); },
        [&](const Vector2d<T> &p) { return b_in_a.to_body(p); }, touching,
        bounds_a_.convex && bounds_b_.convex, way);
    axis_ = frame_a.turn_to_plane(way);
    const T parts = gap - a_.radius - b_.radius;
    // what is added all round overlaps as the rest does: how far in, only for convex
    // ones. What counts as overlapping is what the caller says, if it does: a limit that
    // refuses a pose has to refuse the moves from it by the same measure.
    const T allowed = rounding_ > 0 ? rounding_ : touching;
    if (parts < -allowed && !(bounds_a_.convex && bounds_b_.convex))
      return -std::numeric_limits<T>::infinity();
    return parts;
  }

  const Part<T> &a_, &b_;
  const Bounds<T> &bounds_a_, &bounds_b_;
  T enough_, rounding_;
  T circles_; ///< how far apart the middles of the circles round them are enough
  T strip_;   ///< how wide a strip between the outlines is
  Vector2d<T> &axis_;
};
} // namespace detail

/**
 * @brief The gap between two parts.
 * @param a A part, and where its body is.
 * @param frame_a Where a's body is.
 * @param bounds_a Bounds::of(a), of the part as it is now.
 * @param b The other part.
 * @param frame_b Where b's body is.
 * @param bounds_b Bounds::of(b), of the part as it is now.
 * @param enough A gap of this or more need not be exact: some value from `enough`
 *        up to the gap comes back, sooner. Infinite for the exact gap.
 * @param rounding How far apart, or in each other, still counts as touching. 0 for
 *        what the parts themselves round by; with less than that, one that rests on
 *        another can come out as overlapping when one of them is not convex.
 * @return The distance between them, 0 when they touch, < 0 when they overlap: by
 *         how far, as the shortest move that takes them apart. Minus infinity when
 *         they overlap and one is not convex: there is no telling how far that is, or
 *         which way is out. Minus infinity as well when nothing can be told, so that no
 *         distance is taken to be kept: a part is not valid (Part::is_valid(): give one
 *         whose corners are all on a line its two ends), or a frame is not finite or not
 *         only a turn, by more than 0.5 mm for each metre, or the parts are over 1e9 or
 *         under 1e-9 of their unit in float.
 *
 * The parts may belong to different linkages, if their frames are in one plane.
 */
template <std::floating_point T>
T gap(const Part<T> &a, const Frame<T> &frame_a, const Bounds<T> &bounds_a, const Part<T> &b,
      const Frame<T> &frame_b, const Bounds<T> &bounds_b,
      T enough = std::numeric_limits<T>::infinity(), T rounding = T(0)) {
  constexpr T unknown = -std::numeric_limits<T>::infinity();
  const auto turns = [](const Frame<T> &frame) { // and does not stretch
    return std::abs(frame.along.magnitude_squared() - 1) <= T(1e-3);
  };
  // products of four lengths have to fit (but two points have none)
  const T reach = bounds_a.radius + bounds_b.radius, product = reach * reach * reach * reach;
  const bool fits =
      std::isfinite(product) && (product >= std::numeric_limits<T>::min() || reach == 0);
  if (a.outline.empty() || b.outline.empty() || !fits || !turns(frame_a) || !turns(frame_b))
    return unknown;
  Vector2d<T> axis;
  const T found =
      detail::GapFinder<T>(a, bounds_a, b, bounds_b, enough, rounding, axis)(frame_a, frame_b);
  return std::isfinite(found) ? found : unknown; // (a frame that is not, or a size that overflows)
}

/// @brief The gap between two parts, asked once: what Bounds::of() finds is not kept.
///        It allocates to find that, so in a loop keep the bounds and use the other one.
template <std::floating_point T>
T gap(const Part<T> &a, const Frame<T> &frame_a, const Part<T> &b, const Frame<T> &frame_b) {
  return gap(a, frame_a, Bounds<T>::of(a), b, frame_b, Bounds<T>::of(b));
}
} // namespace linkage
} // namespace espp
