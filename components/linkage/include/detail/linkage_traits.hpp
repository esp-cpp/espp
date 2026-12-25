#pragma once

// What a Workspace needs to know about each linkage, under one set of names. Not
// an interface of its own.

#include <algorithm>
#include <array>
#include <cmath>
#include <concepts>
#include <cstddef>
#include <limits>
#include <optional>

#include "detail/linkage_math.hpp"
#include "five_bar.hpp"
#include "four_bar.hpp"
#include "linkage_parts.hpp"
#include "vector2d.hpp"

namespace espp {
namespace linkage {
namespace detail {
/// A point of a linkage: one that moves with the pose, or a fixed one.
template <typename Pose, std::floating_point T> struct Follow {
  Vector2d<T> Pose::*moving{nullptr};
  Vector2d<T> fixed{};
  const Vector2d<T> &operator()(const Pose &pose) const {
    return moving != nullptr ? pose.*moving : fixed;
  }
};

/// A body of a linkage: a link from one point toward another, or one that does not turn.
template <typename Pose, std::floating_point T> struct FollowBody {
  Follow<Pose, T> origin{};                 ///< its origin
  Follow<Pose, T> end{};                    ///< a point on its x axis
  T inverse{0};                             ///< 1 / how far apart they are; 0 when it does not turn
  Vector2d<T> along{Vector2d<T>::unit_x()}; ///< its x axis then
  Frame<T> operator()(const Pose &pose) const {
    const Vector2d<T> &from = origin(pose);
    return {.origin = from, .along = inverse > 0 ? (end(pose) - from) * inverse : along};
  }
  /// One the linkage does not have, which is nowhere.
  static FollowBody none() {
    constexpr T nan = std::numeric_limits<T>::quiet_NaN();
    return {.origin = {.fixed = Vector2d<T>{nan, nan}}, .along = Vector2d<T>{nan, nan}};
  }
};

/// A knee's range, or none, for telling which bends are well inside it without
/// working out their angles.
template <std::floating_point T> struct Stop {
  Vector2d<T> middle{}; ///< the unit vector at the middle of the range
  T cosine{-2};         ///< of half its width, less a little: with no range every bend is inside

  /// Of a knee's range, if it has one.
  static Stop of(const std::optional<AngleRange<T>> &range) {
    if (!range || range->whole_turn())
      return {};
    return {.middle = direction((range->min + range->max) / 2),
            .cosine = std::cos((range->max - range->min) / 2) + T(0.001)};
  }
  /// Whether a bend is well inside, given as a vector of any length at its angle.
  bool well_inside(const Vector2d<T> &bend) const {
    const T ahead = middle.dot(bend); // its cosine, times its length
    return ahead * std::abs(ahead) > cosine * std::abs(cosine) * bend.magnitude_squared();
  }
};

template <std::floating_point T> struct Traits<FiveBar<T>> {
  using Linkage = FiveBar<T>;
  using Scalar = T;
  using Vector = Vector2d<T>;
  using Pose = typename Linkage::Pose;
  using Joints = Vector; ///< (q_a, q_b)
  static constexpr size_t kJoints = 2;
  using Arms = std::array<Vector, kJoints>; ///< the driven links, from pivot to knee
  /// The linkage's own stops, for stops().
  struct Stops {
    Stop<T> knee_a{}, knee_b{};
  };

  static bool finite(const Pose &p) {
    return detail::finite(p.q) && detail::finite(p.knee_a) && detail::finite(p.knee_b) &&
           detail::finite(p.joint) && detail::finite(p.tool) && std::isfinite(p.knee_angle_a) &&
           std::isfinite(p.knee_angle_b);
  }
  static T joint(const Joints &q, size_t i) { return q[i]; }
  static Joints joints(const std::array<T, kJoints> &q) { return Joints{q[0], q[1]}; }

  static bool has(Point p) { return p != Point::CrankPin; }
  static bool has(Body b) {
    return b != Body::Crank && b != Body::Coupler && b != Body::Rocker && b <= Body::Rocker;
  }

  /// The point itself, or for a tool that is always in the place of another point, that.
  static Point place(const Linkage &five, Point p) {
    if (p != Point::Tool)
      return p;
    if (five.config().tool.magnitude() <= length_tolerance(size(five)))
      return Point::Joint;
    return five.inverse_.reach_a > 0 ? p : Point::KneeA;
  }

  /// What a step of a move leaves open about the poses in between.
  struct Turns {
    Joints stray{}; ///< how far the joints can be from turning evenly, rad
    T most{0};      ///< the most that distal A may turn, rad
    /// How far off they can be for rounding, and how large the distal links' cross product has
    /// to be, squared, for it to turn no further: in the pose as commanded, and in the others
    /// that a joint error stands for.
    std::array<T, 2> rounding{}, calm_squared{};
  };
  /// Both joints at a constant speed.
  static Turns even_turns(const Linkage &five, const Pose &pose, const Pose &last, T, T step) {
    const auto &c = five.config();
    return limit(five, std::abs(pose.q.x() - last.q.x()) * c.proximal_a,
                 std::abs(pose.q.y() - last.q.y()) * c.proximal_b, Joints(), 0, step);
  }
  /// With the tool on a line; nothing where a joint can turn by more than twice `turn`, or the
  /// joint between the distal links go too far: there and back included.
  static std::optional<Turns> line_turns(const Linkage &five, const Pose &pose, const Pose &last,
                                         T turn, T step) {
    using linkage::detail::chain_turns, linkage::detail::Span;
    constexpr T infinity = std::numeric_limits<T>::infinity();
    const auto &c = five.config();
    const Vector way = pose.tool - last.tool;
    const T goes = std::sqrt(way.magnitude_squared()), most = 2 * turn, offset = c.tool.magnitude(),
            uncertain = rounding(five);
    // (the joint goes round the tool as distal A turns)
    const T swing = offset > 0 ? (kSeen * step - goes) / offset : infinity;
    const auto a = chain_turns<T>({c.proximal_a, five.reach_a_},
                                  {pose.knee_a - c.pivot_a, pose.tool - pose.knee_a},
                                  {last.tool - c.pivot_a, pose.tool - c.pivot_a}, {way, goes},
                                  pose.q.x() - last.q.x(), {most, swing}, uncertain);
    if (!(a[0].most <= most) || !(a[1].most <= swing))
      return std::nullopt;
    Span<T> to_joint{last.joint - c.pivot_b, pose.joint - c.pivot_b};
    linkage::detail::Speed<T> speed{way, goes};
    T off = uncertain; // the joint, for rounding
    if (offset > 0) {
      off += offset * a[1].off;
      to_joint.stray = to_joint.sideways = offset * (a[1].stray + a[1].most * a[1].most / 8);
      speed = {way + (pose.joint - pose.tool).perpendicular() * a[1].now,
               goes + offset * a[1].speed, offset * (a[1].change + a[1].speed * a[1].speed)};
    }
    const auto b = chain_turns<T>({c.proximal_b, c.distal_b},
                                  {pose.knee_b - c.pivot_b, pose.joint - pose.knee_b}, to_joint,
                                  speed, pose.q.y() - last.q.y(), {most, infinity}, off);
    if (!(b[0].most <= most))
      return std::nullopt;
    // (a tool on the line has the joint where that puts it, however far off its angles are
    // where an arm is straight: only the poses with an error follow from those)
    return limit(five, a[0].most * c.proximal_a, b[0].most * c.proximal_b,
                 Joints(a[0].stray, b[0].stray), a[0].off * c.proximal_a + b[0].off * c.proximal_b,
                 step);
  }

  /// Whether the joint, or the tool, may be further than kSeen steps from either of two poses
  /// near each other in between; `off` when they are ones with an error.
  static bool swings(const Linkage &five, const Pose &pose, const Pose &last, const Turns &turns,
                     bool off) {
    const T across = (pose.joint - pose.knee_a).cross(pose.joint - pose.knee_b);
    if (across * across >= turns.calm_squared[off])
      return false;
    // Each knee strays from an even way along its path, which turns the line between them by as
    // much of that as is to a side of it. (Both turn a little themselves, by turns.most at most.)
    const auto &c = five.config();
    const Vector between = pose.knee_b - pose.knee_a, bend = knees_bend(five, pose, last),
                 arm_a = pose.knee_a - c.pivot_a, arm_b = pose.knee_b - c.pivot_b;
    const T stray = turns.stray.x() * c.proximal_a + turns.stray.y() * c.proximal_b +
                    std::sqrt(bend.magnitude_squared()),
            sideways = turns.stray.x() * std::abs(arm_a.dot(between)) +
                       turns.stray.y() * std::abs(arm_b.dot(between)) +
                       std::abs(bend.cross(between));
    const linkage::detail::Span<T> span{
        last.knee_b - last.knee_a, between, stray,
        std::min(stray,
                 sideways / std::sqrt(between.magnitude_squared()) + 2 * stray * turns.most)};
    return !(linkage::detail::most_turned(c.distal_a, c.distal_b, span, turns.rounding[off],
                                          turns.most) <= turns.most);
  }

  /// How far the joint, or the tool, may be in between from a pose that is looked at, in steps,
  /// for all that can be shown. (Nothing that was searched went further than 1.1 from both.)
  static constexpr T kSeen{T(1.5)};
  static T rounding(const Linkage &five) {
    return linkage::detail::point_rounding(five.size_, five.config().pivot_a);
  }
  /// What is left open where the knees go this far in a step. `off` is how far off they can be
  /// besides where the solver's rounding puts any point.
  static Turns limit(const Linkage &five, T go_a, T go_b, const Joints &stray, T off, T step) {
    const auto &c = five.config();
    Turns turns{.stray = stray,
                .most = (kSeen * step - go_a) / std::max(c.distal_a, five.reach_a_)};
    turns.rounding = {rounding(five), rounding(five) + off};
    for (size_t i = 0; i < 2; i++)
      turns.calm_squared[i] = linkage::detail::calm_squared(c.distal_a, c.distal_b, go_a + go_b,
                                                            turns.rounding[i], turns.most);
    return turns;
  }
  /// What the paths of the knees bend by against each other between two poses: nothing
  /// where both go the same way round, as those of a leg with its motors on one axis do.
  static Vector knees_bend(const Linkage &five, const Pose &pose, const Pose &last) {
    const auto &c = five.config();
    const T a = (pose.knee_a - last.knee_a).magnitude_squared() * five.inverse_.proximal_a *
                five.inverse_.proximal_a,
            b = (pose.knee_b - last.knee_b).magnitude_squared() * five.inverse_.proximal_b *
                five.inverse_.proximal_b;
    // an eighth of the turn squared, and a little for what comes after that
    return ((pose.knee_b - c.pivot_b) * b - (pose.knee_a - c.pivot_a) * a) / T(7);
  }

  /// Whether a point is in one place whatever the joints do.
  static bool stays(const Linkage &, Point p) { return p == Point::PivotA || p == Point::PivotB; }

  /// Whether which side of a line a point is on can change: no two of the three are
  /// always in one place, and they are not all on one link.
  static bool can_change_side(const Linkage &five, Point start, Point end, Point point) {
    const auto on_distal_a = [](Point p) {
      return p == Point::KneeA || p == Point::Joint || p == Point::Tool;
    };
    const Point a = place(five, start), b = place(five, end), p = place(five, point);
    return a != b && a != p && b != p && !(on_distal_a(a) && on_distal_a(b) && on_distal_a(p));
  }

  /// How to find a point in a pose.
  static Follow<Pose, T> follow(const Linkage &five, Point p) {
    switch (p) {
    case Point::Joint:
      return {.moving = &Pose::joint};
    case Point::PivotA:
      return {.fixed = five.config().pivot_a};
    case Point::PivotB:
      return {.fixed = five.config().pivot_b};
    case Point::KneeA:
      return {.moving = &Pose::knee_a};
    case Point::KneeB:
      return {.moving = &Pose::knee_b};
    default:
      return {.moving = &Pose::tool};
    }
  }

  /// How to find a body in a pose.
  static FollowBody<Pose, T> follow(const Linkage &five, Body body) {
    const auto link = [&](Point from, Point to, T inverse) {
      return FollowBody<Pose, T>{
          .origin = follow(five, from), .end = follow(five, to), .inverse = inverse};
    };
    switch (body) {
    case Body::Tool:
      return {.origin = follow(five, Point::Tool)};
    case Body::ProximalA:
      return link(Point::PivotA, Point::KneeA, five.inverse_.proximal_a);
    case Body::DistalA:
      return link(Point::KneeA, Point::Joint, five.inverse_.distal_a);
    case Body::ProximalB:
      return link(Point::PivotB, Point::KneeB, five.inverse_.proximal_b);
    case Body::DistalB:
      return link(Point::KneeB, Point::Joint, five.inverse_.distal_b);
    case Body::Ground:
      return {};
    default:
      return FollowBody<Pose, T>::none();
    }
  }

  static Stops stops_of(const Linkage &five) {
    const auto &c = five.config();
    return {.knee_a = Stop<T>::of(c.knee_a), .knee_b = Stop<T>::of(c.knee_b)};
  }
  /// How many of them there are at most: each knee's, which holds by itself.
  static constexpr size_t kStops = 2;
  /// How far inside one of them a pose is, or 0 well inside; infinite when there is none.
  static T stop(const Linkage &five, const Stops &stops, size_t which, const Pose &pose) {
    const auto &c = five.config();
    const auto &range = which == 0 ? c.knee_a : c.knee_b;
    if (!range)
      return std::numeric_limits<T>::infinity();
    const Vector bend = which == 0 ? five.bend(pose.knee_a - c.pivot_a, pose.joint - pose.knee_a)
                                   : five.bend(pose.knee_b - c.pivot_b, pose.joint - pose.knee_b);
    return (which == 0 ? stops.knee_a : stops.knee_b).well_inside(bend)
               ? T(0)
               : range->depth(angle_of(bend));
  }
  /// The middle of a joint's travel, where the linkage's own configuration gives it.
  static std::optional<T> middle(const Linkage &, size_t) { return std::nullopt; }

  /// |sin| between the links that hold the joint, and the driven links and the next:
  /// FiveBar::singularity()'s, without the condition number it also works out.
  static std::array<T, 2> sines(const Linkage &five, const Pose &pose) {
    const auto s = five.sines_of(pose);
    return {s.parallel, std::min(s.serial_a, s.serial_b)};
  }
  static std::optional<std::array<T, kJoints>> torques(const Linkage &five, const Pose &pose,
                                                       const Vector &force) {
    const auto tau = five.joint_torques(pose, force);
    if (!tau)
      return std::nullopt;
    return std::array<T, kJoints>{tau->x(), tau->y()};
  }
  /// The linkage's size, for rounding and step lengths.
  static T size(const Linkage &five) { return five.size_; }

  /// The driven links at joint angles, and in a pose of the solver's.
  static Arms arms_at(const Linkage &five, const Joints &q) {
    return {five.arm_a_at(q.x()), five.arm_b_at(q.y())};
  }
  static Arms arms_of(const Linkage &five, const Pose &pose) {
    return {pose.knee_a - five.config().pivot_a, pose.knee_b - five.config().pivot_b};
  }
  /// Linkage::matches(), with the driven links at the pose's joint angles.
  static bool matches(const Linkage &five, const Pose &pose, const Arms &arms) {
    return five.fits(pose, arms[0], arms[1]);
  }
  /// The pose at joint angles, with the driven links at them, without its other angles.
  /// Whether there is one.
  static bool close(const Linkage &five, const Joints &q, const Arms &arms, Pose &pose) {
    return five.close(q, arms[0], arms[1], pose);
  }
  /// Fill in the other angles.
  static void set_angles(const Linkage &, Pose &pose, const Arms &arms) {
    Linkage::set_knee_angles(pose, arms[0], arms[1]);
  }
  /// The configured assembly with the tool here, its knees where they may be, without
  /// its other angles.
  static std::optional<Pose> solve(const Linkage &five, const Vector &tool) {
    return five.solve(tool);
  }
};

template <std::floating_point T> struct Traits<FourBar<T>> {
  using Linkage = FourBar<T>;
  using Scalar = T;
  using Vector = Vector2d<T>;
  using Pose = typename Linkage::Pose;
  using Joints = T; ///< the crank
  static constexpr size_t kJoints = 1;
  using Arms = std::array<Vector, kJoints>;
  struct Stops {}; ///< nothing to work out

  static bool finite(const Pose &p) {
    return std::isfinite(p.q) && detail::finite(p.crank_pin) && detail::finite(p.joint) &&
           detail::finite(p.tool);
  }
  static T joint(const Joints &q, size_t) { return q; }
  static Joints joints(const std::array<T, kJoints> &q) { return q[0]; }

  static bool has(Point p) {
    return p != Point::KneeA && p != Point::KneeB && p <= Point::CrankPin;
  }
  static bool has(Body b) {
    return b == Body::Ground || b == Body::Tool || b == Body::Crank || b == Body::Coupler ||
           b == Body::Rocker;
  }

  static Point place(const Linkage &four, Point p) {
    const auto &c = four.config();
    const T same = length_tolerance(size(four));
    if (p != Point::Tool || c.parallel_offset.magnitude() > same) // (a parallel link holds it)
      return p;
    if (c.tool.magnitude() <= same)
      return Point::Joint;
    const bool on_rocker = c.tool_link == Link::Rocker;
    const Vector from_start = c.tool + Vector{on_rocker ? c.rocker : c.coupler, 0};
    if (from_start.magnitude() > same)
      return p;
    return on_rocker ? Point::PivotB : Point::CrankPin;
  }

  /// What a step of a move leaves open about the poses in between, whichever of those that
  /// a joint error stands for.
  struct Turns {
    T stray{0};        ///< what the path of the crank's pin bends by
    T most{0};         ///< the most that the link with the tool may turn, rad
    T calm_squared{0}; ///< with the coupler's and the rocker's cross product this large,
                       ///< squared, it does not turn further
  };
  /// The crank at a constant speed.
  static Turns even_turns(const Linkage &four, const Pose &pose, const Pose &last, T, T step) {
    const auto &c = four.config();
    const T turn = pose.q - last.q, goes = std::abs(turn) * c.crank;
    const bool on_rocker = c.tool_link == Link::Rocker;
    // the joint is on that link too, and only the coupler goes along with the crank's pin
    Turns turns{.stray = goes * std::abs(turn) / 7,
                .most = (kSeen * step - (on_rocker ? T(0) : goes)) / four.reach_};
    turns.calm_squared = linkage::detail::calm_squared(on_rocker ? c.rocker : c.coupler,
                                                       on_rocker ? c.coupler : c.rocker, goes,
                                                       rounding(four), turns.most);
    return turns;
  }
  /// Whether the joint, or the tool, may be further than kSeen steps from either of two poses
  /// near each other in between.
  static bool swings(const Linkage &four, const Pose &pose, const Pose &last, const Turns &turns,
                     bool) {
    if (four.parallel()) // its coupler does not turn, and its rocker as the crank does
      return false;
    const auto &c = four.config();
    const T across = (pose.joint - pose.crank_pin).cross(pose.joint - c.pivot_b);
    if (across * across >= turns.calm_squared)
      return false;
    const Span<T> span{c.pivot_b - last.crank_pin, c.pivot_b - pose.crank_pin, turns.stray,
                       turns.stray};
    const bool on_rocker = c.tool_link == Link::Rocker;
    // (a crossed parallelogram's joint goes through the line where its links line up)
    return !(linkage::detail::most_turned(on_rocker ? c.rocker : c.coupler,
                                          on_rocker ? c.coupler : c.rocker, span, rounding(four),
                                          turns.most, four.equal_) <= turns.most);
  }
  static constexpr T kSeen{T(1.5)}; ///< as a five-bar's
  static T rounding(const Linkage &four) {
    return linkage::detail::point_rounding(four.size_, four.config().pivot_b);
  }

  static bool stays(const Linkage &four, Point p) {
    const auto &c = four.config();
    // a tool on pivot B stays with an offset as well
    return p == Point::PivotA || p == Point::PivotB ||
           (p == Point::Tool && c.tool_link == Link::Rocker &&
            (c.tool + Vector{c.rocker, 0}).magnitude() <= length_tolerance(size(four)));
  }

  static bool can_change_side(const Linkage &four, Point start, Point end, Point point) {
    const auto &c = four.config();
    const T same = length_tolerance(size(four));
    // the coupler of a parallelogram does not turn, so a tool on it, or on its end, is as
    // fixed to it with an offset as without
    const bool on_coupler =
        c.tool_link == Link::Coupler || (four.parallel() && c.tool.magnitude() <= same);
    const bool on_link = c.parallel_offset.magnitude() <= same || (four.parallel() && on_coupler);
    const auto on_tool_link = [&](Point p) {
      return p == Point::Joint || (p == Point::Tool && on_link) ||
             p == (on_coupler ? Point::CrankPin : Point::PivotB);
    };
    const Point a = place(four, start), b = place(four, end), p = place(four, point);
    return a != b && a != p && b != p && !(on_tool_link(a) && on_tool_link(b) && on_tool_link(p)) &&
           !(stays(four, a) && stays(four, b) && stays(four, p));
  }

  static Follow<Pose, T> follow(const Linkage &four, Point p) {
    switch (p) {
    case Point::Joint:
      return {.moving = &Pose::joint};
    case Point::PivotA:
      return {.fixed = four.config().pivot_a};
    case Point::PivotB:
      return {.fixed = four.config().pivot_b};
    case Point::CrankPin:
      return {.moving = &Pose::crank_pin};
    default:
      return {.moving = &Pose::tool};
    }
  }

  static FollowBody<Pose, T> follow(const Linkage &four, Body body) {
    const auto link = [&](Point from, Point to, T inverse) {
      return FollowBody<Pose, T>{
          .origin = follow(four, from), .end = follow(four, to), .inverse = inverse};
    };
    switch (body) {
    case Body::Tool:
      return {.origin = follow(four, Point::Tool)};
    case Body::Crank:
      return link(Point::PivotA, Point::CrankPin, four.inverse_.crank);
    case Body::Coupler:
      return link(Point::CrankPin, Point::Joint, four.inverse_.coupler);
    case Body::Rocker:
      return link(Point::PivotB, Point::Joint, four.inverse_.rocker);
    case Body::Ground:
      return {};
    default:
      return FollowBody<Pose, T>::none();
    }
  }

  static Stops stops_of(const Linkage &) { return {}; }
  /// The crank's travel.
  static constexpr size_t kStops = 1;
  static T stop(const Linkage &four, const Stops &, size_t, const Pose &pose) {
    const auto &travel = four.config().travel;
    return travel ? travel->depth(pose.q) : std::numeric_limits<T>::infinity();
  }
  static std::optional<T> middle(const Linkage &four, size_t) {
    const auto &travel = four.config().travel;
    if (!travel || travel->whole_turn()) // no stops, so no middle
      return std::nullopt;
    return (travel->min + travel->max) / 2;
  }

  static std::array<T, 2> sines(const Linkage &four, const Pose &pose) {
    const auto s = four.singularity(pose);
    return {s.transmission, s.toggle};
  }
  static std::optional<std::array<T, kJoints>> torques(const Linkage &four, const Pose &pose,
                                                       const Vector &force) {
    const auto tau = four.joint_torque(pose, force);
    if (!tau)
      return std::nullopt;
    return std::array<T, kJoints>{*tau};
  }
  static T size(const Linkage &four) { return four.size_; }

  static Arms arms_at(const Linkage &four, const Joints &q) { return {four.crank_at(q)}; }
  static Arms arms_of(const Linkage &four, const Pose &pose) {
    return {pose.crank_pin - four.config().pivot_a};
  }
  static bool matches(const Linkage &four, const Pose &pose, const Arms &arms) {
    return four.fits(pose, arms[0]);
  }
  static bool close(const Linkage &four, const Joints &q, const Arms &arms, Pose &pose) {
    return four.close(q, arms[0], pose);
  }
  static void set_angles(const Linkage &four, Pose &pose, const Arms &) {
    four.set_link_angles(pose);
  }
};
} // namespace detail
} // namespace linkage
} // namespace espp
