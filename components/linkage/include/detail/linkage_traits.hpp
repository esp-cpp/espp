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

  /// How the joints turn from one pose of a move to the next, also in the poses that a
  /// joint error stands for.
  struct Turns {
    Joints now{};    ///< how far, at the speed they have where that ends
    Joints before{}; ///< and at the speed they have where it begins
    Joints unseen{}; ///< how far they can have turned besides what the two poses show, >= 0
    T step{0};       ///< how far the joint and the tool may go
    T knees{0};      ///< how far the knees can have gone for `unseen`
    // what no pose needs to be looked at for
    T calm{0};       ///< neither goes further with the distal links' cross product this large
    bool meet{true}; ///< whether the knees can be so near each other that the joint goes round
  };
  /// Both at a constant speed.
  static Turns even_turns(const Linkage &five, const Pose &pose, const Pose &last, T turn, T step) {
    Turns how;
    how.now = how.before = pose.q - last.q;
    how.step = step;
    limit(five, turn, how);
    return how;
  }
  /// With the tool on a line; nothing where a joint can have turned by more than twice
  /// `turn`, or the joint gone further than `step`, and back.
  static std::optional<Turns> line_turns(const Linkage &five, const Pose &pose, const Pose &last,
                                         T turn, T step) {
    using linkage::detail::chain_turns, linkage::detail::Turn;
    const auto &c = five.config();
    const Vector way = pose.tool - last.tool;
    const T offset = c.tool.magnitude();
    std::array<Turn<T>, 2> a{}, b{}; // of each arm, the driven link first
    a[0].most = b[0].most = 2 * turn;
    a[1].most = step / offset; // the joint goes round the tool as distal A turns
    b[1].most = std::numeric_limits<T>::infinity();
    if (!chain_turns<T>({c.pivot_a, pose.knee_a, pose.tool, way},
                        {c.pivot_a, last.knee_a, last.tool, way}, way.magnitude(), T(0),
                        {c.proximal_a, five.reach_a_}, a))
      return std::nullopt;
    // (which it does not leave with the tool on it, however fast distal A turns)
    const Vector now = offset > 0 ? way + (pose.joint - pose.tool).perpendicular() * a[1].now : way,
                 before = offset > 0 ? way + (last.joint - last.tool).perpendicular() * a[1].before
                                     : way;
    const T joint_way = std::sqrt(std::max({now.magnitude_squared(), before.magnitude_squared(),
                                            (pose.joint - last.joint).magnitude_squared()}));
    if (!chain_turns<T>({c.pivot_b, pose.knee_b, pose.joint, now},
                        {c.pivot_b, last.knee_b, last.joint, before}, joint_way,
                        a[1].unseen * offset, {c.proximal_b, c.distal_b}, b))
      return std::nullopt;
    Turns how{Joints(a[0].now, b[0].now), Joints(a[0].before, b[0].before),
              Joints(a[0].unseen, b[0].unseen), step};
    limit(five, turn, how);
    if (how.meet && may_go_round(five, pose, last, how))
      return std::nullopt;
    return how;
  }
  /// Work out what of a step can be left out for every pose.
  static void limit(const Linkage &five, T turn, Turns &turns) {
    const auto &c = five.config();
    const T differ = std::abs(c.distal_a - c.distal_b), reach = std::max(c.distal_a, five.reach_a_);
    const T go_a = std::max(std::abs(turns.now.x()), std::abs(turns.before.x())) * c.proximal_a,
            go_b = std::max(std::abs(turns.now.y()), std::abs(turns.before.y())) * c.proximal_b;
    const T room = turns.step - go_a; // (as in sweeps(), whose distances are up to 1.42 too long)
    turns.calm =
        room > 0 ? reach * c.distal_b * (go_a + go_b) / room : std::numeric_limits<T>::infinity();
    turns.knees = turns.unseen.x() * c.proximal_a + turns.unseen.y() * c.proximal_b;
    // the knees are never closer than the distal links differ by
    turns.meet = differ <= 12 * turn * (c.proximal_a + c.proximal_b);
  }

  /// Whether the joint, or the tool, may have gone out by more than a step and come back
  /// between two poses near each other. It is then fast at both, so that at either's speed
  /// it would go further than that. (At one of them only it is where a move begins, or
  /// ends, at the edge of the reach.)
  static bool swings(const Linkage &five, const Pose &pose, const Pose &last, const Turns &turns) {
    const T across_now = across(pose), across_before = across(last);
    if (!(across_now >= turns.calm) && !(across_before >= turns.calm) &&
        sweeps(five, pose, turns.now, turns.step) && sweeps(five, last, turns.before, turns.step) &&
        may_swing(five, pose, last, knees_go(five, pose, last) + turns.knees, turns.step))
      return true;
    return turns.meet && may_go_round(five, pose, last, turns);
  }

  /// The size of the distal links' cross product: 0 where they are in line.
  static T across(const Pose &pose) {
    return std::abs((pose.joint - pose.knee_a).cross(pose.joint - pose.knee_b));
  }
  /// Whether the joint, or the tool, goes further than about `step` at the speed it has in
  /// a pose, while the joints turn by `turn`.
  static bool sweeps(const Linkage &five, const Pose &pose, const Joints &turn, T step) {
    const auto &c = five.config();
    const Vector a = pose.joint - pose.knee_a, b = pose.joint - pose.knee_b;
    const Vector go_a = (pose.knee_a - c.pivot_a).perpendicular() * turn.x(),
                 go_b = (pose.knee_b - c.pivot_b).perpendicular() * turn.y();
    // distal A turns by about / square to keep the joint a link's length from knee B
    const T square = a.cross(b), about = (go_b - go_a).dot(b),
            most = T(1.5) * std::abs(square) * step;
    const auto further = [&](const Vector &arm) {
      const Vector way = go_a * square + arm.perpendicular() * about;
      return std::abs(way.x()) + std::abs(way.y()) > most;
    };
    return further(a) || further(pose.tool - pose.knee_a);
  }
  /// What the paths of the knees bend by against each other between two poses: nothing
  /// where both go the same way round, as those of a leg with its motors on one axis do.
  static T knees_bend(const Linkage &five, const Pose &pose, const Pose &last) {
    const auto &c = five.config();
    const T a = (pose.knee_a - last.knee_a).magnitude_squared() * five.inverse_.proximal_a *
                five.inverse_.proximal_a,
            b = (pose.knee_b - last.knee_b).magnitude_squared() * five.inverse_.proximal_b *
                five.inverse_.proximal_b;
    return ((pose.knee_b - c.pivot_b) * b - (pose.knee_a - c.pivot_a) * a).magnitude() / 8;
  }
  /// How far they go against each other between two poses, that included.
  static T knees_go(const Linkage &five, const Pose &pose, const Pose &last) {
    return ((pose.knee_b - last.knee_b) - (pose.knee_a - last.knee_a)).magnitude() +
           knees_bend(five, pose, last);
  }
  static T knees_apart_squared(const Pose &pose, const Pose &last) {
    return std::min((pose.knee_b - pose.knee_a).magnitude_squared(),
                    (last.knee_b - last.knee_a).magnitude_squared());
  }
  /// Whether the joint, or the tool, can have gone further than `step` about knee A and back
  /// while the knees went `go` nearer or further apart and back.
  static bool may_swing(const Linkage &five, const Pose &pose, const Pose &last, T go, T step) {
    const auto &c = five.config();
    const T reach = std::max(c.distal_a, five.reach_a_);
    const T turned = linkage::detail::turned_back_squared(c.distal_a, c.distal_b,
                                                          knees_apart_squared(pose, last),
                                                          std::min(across(pose), across(last)), go);
    return reach * reach * turned > step * step;
  }
  /// Whether the joint can have gone round the knees, or half round and back: where these
  /// go far, next to how far apart they are. Where they turn round they do not, over the
  /// step as a whole, but what their paths bend by turns the line between them, and the
  /// joint with it.
  static bool may_go_round(const Linkage &five, const Pose &pose, const Pose &last,
                           const Turns &turns) {
    const T apart_squared = knees_apart_squared(pose, last),
            go = 3 * (knees_go(five, pose, last) + turns.knees),
            out = std::max(five.config().distal_a, five.reach_a_) * knees_bend(five, pose, last);
    return apart_squared < go * go || out * out > turns.step * turns.step * apart_squared;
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

  struct Turns {
    Joints turn{0}; ///< how far the crank turns in a step, all of it at the same speed
    T step{0};      ///< how far the joint and the tool may go
  };
  static Turns even_turns(const Linkage &, const Pose &pose, const Pose &last, T, T step) {
    return {pose.q - last.q, step};
  }
  /// Whether the joint, or the tool, may have gone out by more than a step and come back
  /// between two poses near each other: where the links line up it is fast at both, and
  /// FourBar::swing() says that it can have gone that far. (In float it can look fast in
  /// any step, however short, which that does not.) And the joint of a crossed parallelogram with a
  /// crank about as long as its base goes once round pivot B while the crank's pin passes it. That
  /// of one that is not crossed goes as evenly as its crank.
  static bool swings(const Linkage &four, const Pose &pose, const Pose &last, const Turns &turns) {
    if (four.parallel())
      return false;
    const auto &c = four.config();
    if ((pose.crank_pin - c.pivot_b).dot(last.crank_pin - c.pivot_b) < 0)
      return true;
    const T apart_squared = std::min((pose.crank_pin - c.pivot_b).magnitude_squared(),
                                     (last.crank_pin - c.pivot_b).magnitude_squared()),
            out = four.swing_ * turns.turn;
    if (!(out * out > turns.step * turns.step * apart_squared))
      return false;
    const T turn = std::abs(turns.turn);
    const auto fast = [&](const Pose &p) {
      const auto motion = four.motion(p);
      const T most = T(1.5) * std::abs(motion.sin_transmission) * turns.step,
              joint = std::abs((p.crank_pin - c.pivot_a).cross(p.joint - p.crank_pin)) *
                      four.inverse_.coupler;
      return !(motion.tool.magnitude() * turn <= most) || !(joint * turn <= most);
    };
    return fast(pose) && fast(last);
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
