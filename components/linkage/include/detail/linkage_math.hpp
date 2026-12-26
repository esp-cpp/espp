#pragma once

// The planar geometry the linkages share: directions, sides, two-link arms and
// circles, with one set of rounding tolerances. Not an interface of its own.

#include <algorithm>
#include <array>
#include <cmath>
#include <concepts>
#include <cstddef>
#include <limits>
#include <optional>

#include "angle.hpp"
#include "vector2d.hpp"

// Those let the compiler take it that nothing is ever infinite or not a number, and leave out
// what looks for it: then poses and moves are allowed that are not.
#if (defined(__FINITE_MATH_ONLY__) && __FINITE_MATH_ONLY__) || defined(_M_FP_FAST)
#error "linkage needs NaN and infinity: put -fno-finite-math-only after -ffast-math or -Ofast"
#endif

namespace espp {
namespace linkage {
namespace detail {
/// What a Workspace needs to know about a linkage (see linkage_traits.hpp).
template <typename Linkage> struct Traits;

/// A length to treat as zero.
template <std::floating_point T> constexpr T tiny() {
  return std::numeric_limits<T>::min() * T(1e6);
}

/// sqrt(epsilon), worked out by the compiler (std::sqrt() may not be).
template <std::floating_point T> consteval T sqrt_epsilon() {
  constexpr T epsilon = std::numeric_limits<T>::epsilon();
  T root = 1;
  for (int i = 0; i < 100; i++) // Newton's method, from above
    root = (root + epsilon / root) / 2;
  return root;
}

/// |sin| below which two links count as in line (a straight knee matches
/// either bend). A nearly straight knee is ill-conditioned (its |sin| is the root
/// of a small difference), so this is about sqrt(epsilon).
template <std::floating_point T> constexpr T straight_tolerance() {
  return T(4) * sqrt_epsilon<T>();
}

/// How far past a reach limit a length may be and still count as on it, for a
/// linkage whose lengths add up to `scale`.
template <std::floating_point T> constexpr T length_tolerance(T scale) {
  return T(256) * std::numeric_limits<T>::epsilon() * scale;
}

/// Finite and > 0.
template <std::floating_point T> bool positive(T v) { return std::isfinite(v) && v > 0; }

template <std::floating_point T> bool finite(const Vector2d<T> &v) {
  return std::isfinite(v.x()) && std::isfinite(v.y());
}

/// How far a point of a pose may be from where the links put it and still be there,
/// for a linkage whose lengths add up to `scale`. Near a singular pose the solvers
/// round by about sqrt(epsilon) of it, which is most of this in float.
template <std::floating_point T> constexpr T pose_tolerance(T scale) { return scale / 1000; }

/// Whether two points are a link's length apart. False when not finite.
template <std::floating_point T>
bool spans(const Vector2d<T> &from, const Vector2d<T> &to, T length, T tolerance) {
  // |d^2 - length^2| = |d - length| (d + length), without the square root
  return std::abs((to - from).magnitude_squared() - length * length) <=
         tolerance * (2 * length + tolerance);
}

/// Whether two points are no further apart than this. False when not finite.
template <std::floating_point T>
bool within(const Vector2d<T> &a, const Vector2d<T> &b, T distance) {
  return (a - b).magnitude_squared() <= distance * distance;
}

/// Whether a point is left (or right) of the line from -> to, or no further than
/// `allowed` on the other side; true when that is no line.
template <std::floating_point T>
bool is_beside(const Vector2d<T> &from, const Vector2d<T> &to, const Vector2d<T> &point, bool left,
               T allowed) {
  const Vector2d<T> line = to - from;
  const T s = line.cross(point - from); // the distance off the line, times its length
  return (left ? s >= 0 : s <= 0) || std::abs(s) <= allowed * line.magnitude();
}

/// The unit vector at an angle.
template <std::floating_point T> Vector2d<T> direction(T angle) {
  return Vector2d<T>(std::cos(angle), std::sin(angle));
}

/// The angle of a vector, rad in [-pi, pi].
template <std::floating_point T> T angle_of(const Vector2d<T> &v) {
  return std::atan2(v.y(), v.x());
}

/// A vector turned by the angle that `turn` is the unit vector at.
template <std::floating_point T>
Vector2d<T> turned_by(const Vector2d<T> &v, const Vector2d<T> &turn) {
  return v * turn.x() + v.perpendicular() * turn.y();
}

/// A vector made a unit vector, whose length is 1 / `inverse` but for rounding.
template <std::floating_point T> Vector2d<T> to_unit(const Vector2d<T> &v, T inverse) {
  const Vector2d<T> unit = v * inverse;
  const T off = unit.magnitude_squared() - 1;
  // one step of Newton's method, which leaves off^2 of it
  return std::abs(off) < sqrt_epsilon<T>() ? unit * (1 - off / 2) : v.normalized();
}

/// Whether `after` turns counter-clockwise (or clockwise) from `before`, or the
/// two are in line (to straight_tolerance()); `lengths` is the product of their
/// lengths.
template <std::floating_point T>
bool turns(const Vector2d<T> &before, const Vector2d<T> &after, T lengths, bool counter_clockwise) {
  const T s = before.cross(after);
  return (s > 0) == counter_clockwise || std::abs(s) <= straight_tolerance<T>() * lengths;
}

/// Whether a point is left (or right) of the line from -> to, or on it. The
/// side is a cross product of well-conditioned vectors, so "on it" is only a
/// few epsilon: a wider tolerance would let an inverse return a pose of the
/// other closure, which the forward solve of its angles does not reproduce.
template <std::floating_point T>
bool on_side(const Vector2d<T> &from, const Vector2d<T> &to, const Vector2d<T> &point, bool left) {
  constexpr T rounding = T(64) * std::numeric_limits<T>::epsilon();
  const Vector2d<T> line = to - from, to_point = point - from;
  const T s = line.cross(to_point);
  return (s > 0) == left || std::abs(s) <= rounding * (line.magnitude() * to_point.magnitude());
}

/// How far off the way from one point of a linkage to another can be for rounding, for links
/// whose lengths add up to `scale` and a pivot here. (About: each place can be off by nearly as
/// much, and what is worked out from them by some more, but hardly all of it the same way.)
template <std::floating_point T> T point_rounding(T scale, const Vector2d<T> &pivot) {
  return std::numeric_limits<T>::epsilon() * (scale + std::abs(pivot.x()) + std::abs(pivot.y()));
}

/// How the end of a chain of two links goes in a step, seen from its start.
template <std::floating_point T> struct Span {
  Vector2d<T> now{}; ///< where it is as the step ends
  Vector2d<T> way{}; ///< how far it went in it
  T stray{0};        ///< how far it can have been from the straight line of that
  T sideways{0};     ///< and by how much of that to a side of the line to the start
  T off{0};          ///< how far off all of that can be for rounding, by the same all along
};

/// How near the end of a chain comes to its start in a step.
template <std::floating_point T> struct Approach {
  T nearest{0}; ///< on the straight line of its way
  T wide{0};    ///< how much further it is where it is furthest
  T dip{0};     ///< and at the nearer end of the way
  T clear{0};   ///< the nearest that it can be, > 0 when it cannot have met the start
  /// How far the line between the two turns, rad; infinite when they can have met.
  T turn{std::numeric_limits<T>::infinity()};
};
template <std::floating_point T> Approach<T> approach(const Span<T> &span) {
  const Vector2d<T> &now = span.now, &way = span.way, before = now - way;
  // from the way itself, which is known better than the difference of two places
  const T ends = now.dot(way), begins = before.dot(way), now_squared = now.magnitude_squared(),
          before_squared = before.magnitude_squared(), ahead = now_squared - ends;
  Approach<T> how;
  if (!(ahead > 0)) // more than a quarter of a turn, or not finite
    return how;
  const T nearer = std::min(now_squared, before_squared),
          furthest = std::sqrt(std::max(now_squared, before_squared));
  if (begins < 0 && ends > 0) { // nearest on the way, not at an end of it
    const T inverse = 1 / way.magnitude_squared(), a = begins * begins * inverse,
            b = ends * ends * inverse;
    how.nearest = std::sqrt(std::max(nearer - std::min(a, b), T(0)));
    how.wide = std::max(a, b) / (furthest + how.nearest);
    how.dip = std::min(a, b) / (2 * how.nearest);
  } else {
    how.nearest = std::sqrt(nearer);
    how.wide = std::abs(ends + begins) / (furthest + how.nearest);
  }
  how.clear = how.nearest - span.stray - span.off;
  if (!(how.clear > 0))
    return how;
  // with the ends off, a way to the side goes nearer or further as well
  const T aside = span.off * (std::abs(way.x()) + std::abs(way.y()));
  how.wide += 2 * aside / (furthest + how.nearest);
  const T nearer_by = how.nearest / how.clear, across = std::abs(now.cross(way)) + aside;
  how.turn = across * nearer_by * nearer_by / ahead + 2 * span.sideways / how.clear;
  return how;
}

/// Whether the ends of a chain are so near each other that being off by `solver` alone turns the
/// line between them by a quarter of `most`: where its links are is not known well enough then,
/// however short the step.
template <std::floating_point T> bool too_near(const Vector2d<T> &between, T solver, T most) {
  return !(4 * solver <= most * (std::sqrt(between.magnitude_squared()) - solver));
}

/// How far the end of a turning link came in a step, from where it is as the step ends: along the
/// chord of its arc, to the second order.
template <std::floating_point T> Vector2d<T> came_by(const Vector2d<T> &link, T turn) {
  return link.perpendicular() * turn + link * (turn * turn / 2);
}

/// How far a link can turn in a step, rad; infinite where there is no telling.
template <std::floating_point T> struct Range {
  T most{std::numeric_limits<T>::infinity()};   ///< there and back included
  T beyond{std::numeric_limits<T>::infinity()}; ///< past where it is at the ends of the step
};
/**
 * The most that the first link of a chain can turn in a step: by how much the line between the
 * ends can turn, and by how much the angle between that line and the link can change with their
 * distance. Where rounding can have the links nearer to being in line it is taken to: they
 * turn most there, and no further than the step is long.
 * @param first The first link, and
 * @param second the second.
 * @param chain The ends of the chain.
 */
template <std::floating_point T> Range<T> most_turned(T first, T second, const Span<T> &chain) {
  const T sum = first + second, differ = std::abs(first - second), all = sum - differ;
  Span<T> span = chain;
  span.off += 2 * std::numeric_limits<T>::epsilon() * sum; // what is worked out here rounds as well
  const Approach<T> how = approach(span);
  if (!(how.clear > 0))
    return {};
  // by how much the ends are further than folded, or nearer than stretched: the nearer of those
  const bool folded = how.nearest * how.nearest < first * first + second * second;
  const T high = how.nearest + how.wide + span.stray, low = how.nearest - span.stray;
  const T inner = folded ? low - differ : sum - high, outer = folded ? high - differ : sum - low;
  const T from = std::clamp(inner - span.off, T(0), all), wide = how.wide + 2 * span.stray,
          to = std::clamp(std::max(std::min(from + wide, outer + span.off), wide / 2), from, all);
  // half the angle between the line and the link there, as its cosine and sine: from products
  // of lengths that are 0 with the links in line, to lose nothing there
  const auto half = [&](T by) {
    const T distance = folded ? differ + by : sum - by, past_fold = folded ? by : all - by,
            to_stretch = folded ? all - by : by;
    const T inverse = 1 / (4 * first * distance);
    const bool longer = first >= second;
    const T cosine = (longer ? distance + differ : past_fold) * (distance + sum),
            sine = (longer ? past_fold : distance + differ) * to_stretch;
    return Vector2d<T>(std::sqrt(cosine * inverse), std::sqrt(sine * inverse));
  };
  const auto between = [](const Vector2d<T> &a, const Vector2d<T> &b) {
    const T sine = std::abs(a.cross(b));
    return 2 * sine * (1 + T(0.571) * sine * sine); // (no less than the angle)
  };
  const Vector2d<T> inmost = half(from);
  T angle = between(inmost, half(to)), ends = angle; // (`ends`: between the two ends of the step)
  bool comes_back = false;
  if (first > second) { // widest where the second link is square to the line, and past that it
                        // turns the more the further it is: rounding tells the other way there
    const T widest = std::sqrt(differ * sum), at = folded ? widest - differ : sum - widest,
            furthest = std::min(to + 2 * span.off, all);
    if (at < furthest) {
      const Vector2d<T> outmost = half(furthest);
      comes_back = at > from;
      if (comes_back) {
        const Vector2d<T> there = half(at);
        angle = std::max(between(inmost, there), between(there, outmost));
      } else {
        angle = between(half(std::min(from + 2 * span.off, all)), outmost);
      }
      ends = comes_back ? T(0) : angle;
    }
  }
  if (!comes_back && (span.stray != 0 || how.dip != 0)) {
    const T a = from + (folded ? span.stray + how.dip : span.stray),
            b = to - (folded ? span.stray : span.stray + how.dip);
    ends = inner > span.off && b > a ? std::min(between(half(a), half(b)), angle) : T(0);
  }
  // The line between the ends turns by how.turn, and the link against it by `angle`. If they go
  // opposite ways it is past the ends of the step by the lesser of the two at the most, and by
  // what either does there and back.
  const T unsure = 2 * span.sideways / how.clear;
  return {how.turn + angle, std::min(how.turn - unsure, ends) + (angle - ends) + unsure};
}

/**
 * How far the cross product of a chain's links, squared, can be from what it is in a pose of the
 * solver's: it changes by 2 l1 l2 (l1 + l2) at the most for each unit that the ends go. The solver
 * has it from products of the longer link's length with itself, however short the other one is,
 * so rounding tells by that.
 * @param goes How far one end goes from the other.
 * @param off How far off that can be for rounding.
 */
template <std::floating_point T> T cross_changes(T first, T second, T goes, T off) {
  const T longer = std::max(first, second);
  return 2 * (first + second) * (first * second * goes + 2 * longer * longer * off);
}

/**
 * How large the cross product of a chain's links has to be, squared, for the first one to turn
 * by no more than `most` in a step, however its ends go: it turns by the second's length over
 * that product for each unit they go.
 * @param goes How far one end goes from the other.
 * @param off How far off that can be for rounding, and
 * @param solver what of it counts as in too_near().
 * @param most What it may turn by.
 */
template <std::floating_point T>
T calm_squared(T first, T second, T goes, T off, T solver, T most) {
  if (!(most > 0))
    return std::numeric_limits<T>::infinity();
  const T least = std::max(goes * second, 4 * solver * std::max(first, second)) / most;
  return least * least + cross_changes(first, second, goes, off);
}

/// How fast the end of a chain goes from its start, for a whole step.
template <std::floating_point T> struct Speed {
  Vector2d<T> now{}; ///< as the step ends
  T most{0};         ///< at the most in it
  T change{0};       ///< and how fast that changes, for a whole step in one
};
/// What a link does in a step, for a whole step where that is a speed.
template <std::floating_point T> struct Turn {
  T most{0};   ///< the most it turns by, there and back included, rad
  T beyond{0}; ///< how far past where it is at the ends of the step, rad
  T stray{0};  ///< how far it is from turning evenly at the most, rad
  T off{0};    ///< and how far off it can be for rounding, rad
  T now{0};    ///< its speed as the step ends, rad
  T speed{0};  ///< and at the most, rad
  T change{0}; ///< how fast that changes at the most, rad
};

/**
 * What both links of a chain do in a step. With one end going at v from the other, link l1 turns
 * at v . l2 / (l1 x l2) and l2 at -v . l1 / (l1 x l2).
 * @param lengths Of the first link and the second.
 * @param links Both, as the step ends.
 * @param span The ends of the chain, and
 * @param speed how fast the one goes from the other (infinite where that is not known).
 * @param turned How far the first link turned from the one pose to the other, rad.
 * @param enough To turn by less than this is good enough: a closer look, which costs more, is
 *        only taken at a link that can turn further.
 */
template <std::floating_point T>
std::array<Turn<T>, 2>
chain_turns(const std::array<T, 2> &lengths, const std::array<Vector2d<T>, 2> &links,
            const Span<T> &span, const Speed<T> &speed, T turned, const std::array<T, 2> &enough) {
  constexpr T infinity = std::numeric_limits<T>::infinity();
  const T goes = std::sqrt(span.way.magnitude_squared()) + span.stray;
  // a link turns by the other's length over their cross product for each unit the end goes
  // (see calm_squared()), or less, by which way it goes
  const T across = links[0].cross(links[1]), product = lengths[0] * lengths[1],
          sum = lengths[0] + lengths[1], longer = std::max(lengths[0], lengths[1]),
          least_squared = across * across - cross_changes(lengths[0], lengths[1], goes, span.off);
  // rounding puts the links where they would be with the ends off by this: the solver has the pin
  // from the first link's end and length, which tells by as much more as the second is shorter
  const T solver_off = span.off * longer / lengths[1];
  std::array<Turn<T>, 2> how{}; // (seen from its end, the second link is the first)
  if (least_squared > 0) {
    const T inverse = std::sqrt(1 / least_squared), slower = 1 / across;
    how[0].now = links[1].dot(speed.now) * slower;
    how[1].now = -links[0].dot(speed.now) * slower;
    const std::array<T, 2> each{lengths[1] * inverse, lengths[0] * inverse},
        most{speed.most * each[0], speed.most * each[1]};
    // the rate of (the other link . the end's way) / (the cross product), with the links at
    // these speeds
    const auto change = [&](size_t i, T own, T other) {
      return (other * speed.most + speed.change) * each[i] +
             own * (own + other) * product * inverse;
    };
    for (size_t i = 0; i < 2; i++) {
      how[i].most = goes * each[i];
      how[i].speed = std::min(most[i], std::abs(how[i].now) + change(i, most[i], most[1 - i]));
    }
    for (size_t i = 0; i < 2; i++) {
      how[i].change = change(i, how[i].speed, how[1 - i].speed);
      const T stray = how[i].change / 8;                        // of a parabola from its chord
      how[i].stray = stray < how[i].most ? stray : how[i].most; // (or not a number)
      how[i].beyond = how[i].stray;
      how[i].off = solver_off * lengths[1 - i] * inverse;
    }
  } else {
    how[0] = how[1] = {infinity, infinity, infinity, infinity, infinity, infinity, infinity};
  }
  // Where the product is not more than twice what rounding changes it by, how far that turns them
  // goes by the root, as most_turned() has it: in line, or as good as, that is a lot.
  const bool lined_up = !(least_squared > 8 * longer * longer * sum * span.off);
  for (size_t i = 0; i < 2 && lined_up; i++) {
    const Span<T> nowhere{span.now, {}, solver_off, solver_off, 0};
    how[i].off = most_turned(lengths[i], lengths[1 - i], nowhere).most;
  }
  // (there and back is no more than it goes past the ends of the step on either side)
  const auto there_and_back = [&] {
    const T most = std::abs(turned) + 2 * (how[0].beyond + how[0].off);
    if (most < how[0].most)
      how[0].most = most;
  };
  there_and_back();
  for (size_t i = 0; i < 2; i++) {
    // (nor at one that turns about evenly)
    if (how[i].most < enough[i] && 4 * how[i].stray < how[i].most)
      continue;
    const Range<T> closer = most_turned(lengths[i], lengths[1 - i], span);
    how[i].most = std::min(how[i].most, closer.most);
    how[i].beyond = std::min(how[i].beyond, closer.beyond);
    how[i].stray = std::min(how[i].stray, how[i].most);
  }
  there_and_back();
  return how;
}

/**
 * Two links in a chain between two points, and the pin between them: where two
 * circles about the points meet. What depends only on their lengths is worked out
 * once, and the rest is a division and a square root.
 */
template <std::floating_point T> class LinkPair {
public:
  /// Where the pin is, as shares of the vector from one end of the chain to the other.
  struct Place {
    T along{0};  ///< along it
    T beside{0}; ///< square to it, >= 0 (0 where the links are in line)
  };

  LinkPair() = default;
  /// @param first The link at the start, > 0.
  /// @param second The link at the end, > 0.
  /// @param tolerance How far out of reach still counts as in line.
  LinkPair(T first, T second, T tolerance)
      : inverse_(1 / first)
      , first_squared_(first * first)
      , difference_((first - second) * (first + second)) {
    const T furthest = first + second + tolerance;
    const T nearest = std::max(std::abs(first - second) - tolerance, T(0));
    furthest_squared_ = furthest * furthest;
    nearest_squared_ = nearest * nearest;
  }

  /// Where it is for ends this far apart; nothing when the links do not reach (to
  /// the tolerance), and for ends in one place (or as good as: there is no telling
  /// which way the pin is) or not finite.
  std::optional<Place> place(T distance_squared) const {
    if (!(distance_squared > tiny<T>()) || distance_squared > furthest_squared_ ||
        distance_squared < nearest_squared_)
      return std::nullopt;
    const T inverse = 1 / distance_squared;
    const T along = (1 + difference_ * inverse) / 2;
    const T first = first_squared_ * inverse, beside = first - along * along;
    if (beside > 0)
      return Place{along, std::sqrt(beside)};
    // folded over each other for ends that are nearer still than the links differ: the
    // shares would put the pin as far out as those are close, and a link is no longer
    return Place{along > 1 ? std::sqrt(first) : along < 0 ? -std::sqrt(first) : along, T(0)};
  }

  /// The pin on the left (or right) of the line from the start to the end, if there is one.
  bool pin(const Vector2d<T> &start, const Vector2d<T> &end, bool left, Vector2d<T> &at) const {
    const Vector2d<T> between = end - start;
    const auto found = place(between.magnitude_squared());
    if (!found)
      return false;
    at = start + between * found->along +
         between.perpendicular() * (left ? found->beside : -found->beside);
    return true;
  }

  /// The unit vectors along the first link that put the end of the second at the end
  /// point: two, or one when they are in line, the one that bends counter-clockwise
  /// first or second. Returns how many.
  size_t first_links(const Vector2d<T> &start, const Vector2d<T> &end, bool ccw_first,
                     std::array<Vector2d<T>, 2> &along) const {
    const Vector2d<T> to = end - start;
    const auto at = place(to.magnitude_squared());
    if (!at)
      return 0;
    if (!(at->beside > 0)) { // to the end, or away from it when folded back over it
      along[0] = to.normalized() * (at->along > 0 ? T(1) : T(-1));
      return 1;
    }
    // the knee bends counter-clockwise when it is on the right of the line to the end
    const Vector2d<T> middle = to * (at->along * inverse_);
    const Vector2d<T> off = to.perpendicular() * (at->beside * inverse_);
    along[0] = ccw_first ? middle - off : middle + off;
    along[1] = ccw_first ? middle + off : middle - off;
    return 2;
  }

protected:
  T inverse_{0}; ///< 1 / first
  T first_squared_{0};
  T difference_{0}; ///< first^2 - second^2
  T furthest_squared_{0};
  T nearest_squared_{0};
};
} // namespace detail
} // namespace linkage
} // namespace espp
