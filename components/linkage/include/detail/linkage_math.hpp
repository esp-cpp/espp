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

/**
 * The most that the first of two links in a chain can have turned and come back, squared,
 * while the ends of the chain went `change` nearer or further apart and back. In line, that
 * is the root of it, and square to the line between the ends no more than in proportion.
 * @param apart_squared How far apart the ends are.
 * @param across The cross product of the links.
 */
template <std::floating_point T>
T turned_back_squared(T first, T second, T apart_squared, T across, T change) {
  const T in_line =
      change * (1 + std::abs((second - first) * (second + first)) / apart_squared) / first;
  const T sine_squared = across * across / (first * first * apart_squared);
  return in_line < sine_squared ? in_line * in_line / sine_squared : in_line;
}

/// A chain of two links in a pose, and how far its end would go in a step at the speed it
/// has there.
template <std::floating_point T> struct Chain { Vector2d<T> start{}, pin{}, end{}, way{}; };
/// How a link turns in a step.
template <std::floating_point T> struct Turn {
  T now{0};    ///< how far, at the speed it has where that ends
  T before{0}; ///< and at the speed it has where it begins
  T unseen{0}; ///< how far it can have turned besides what the two show, >= 0
  T most{0};   ///< more than this out and back is too far; infinite when it is no matter
};
/**
 * How both links of a chain turn in a step while its end goes no further than `reached`, and
 * strays from an even way by no more than `stray`. Turn::most of each is given.
 * @return Whether that shows all there is to know: not when one can have turned by more
 *         than that and come back. It is then fast at both ends of the step. (At one only
 *         it is where the chain is in line as a move begins, or ends.) However fast, it
 *         turns no more than `reached` can make it, which is how a chain that goes along the
 *         edge of its reach is told from one that turns there.
 */
template <std::floating_point T>
bool chain_turns(const Chain<T> &now, const Chain<T> &before, T reached, T stray,
                 const std::array<T, 2> &lengths, std::array<Turn<T>, 2> &links) {
  const auto speeds = [&](const Chain<T> &chain, T Turn<T>::*when) {
    const Vector2d<T> a = chain.pin - chain.start, b = chain.end - chain.pin;
    const T across = a.cross(b), inverse = 1 / across;
    links[0].*when = b.dot(chain.way) * inverse;
    links[1].*when = -a.dot(chain.way) * inverse;
    return std::abs(across);
  };
  const T across_now = speeds(now, &Turn<T>::now), across_before = speeds(before, &Turn<T>::before);
  const auto apart = [&] {
    return std::min((now.end - now.start).magnitude_squared(),
                    (before.end - before.start).magnitude_squared());
  };
  bool shows = true;
  for (size_t i = 0; i < 2; i++) {
    Turn<T> &turn = links[i];
    if (std::isinf(turn.most))
      continue;
    // (what is not a number, for links in line, is fast)
    const bool fast_now = !(std::abs(turn.now) <= turn.most),
               fast_before = !(std::abs(turn.before) <= turn.most);
    if (fast_now || fast_before) {
      const T most =
          std::sqrt(turned_back_squared(lengths[i], lengths[1 - i], apart(), T(0), reached));
      const auto held = [&](T speed) {
        return std::copysign(std::abs(speed) < most ? std::abs(speed) : most, speed);
      };
      turn.now = held(turn.now);
      turn.before = held(turn.before);
      turn.unseen = most;
      shows = shows && !(fast_now && fast_before && most > turn.most);
    } else {
      turn.unseen = std::abs(turn.now - turn.before) / 8;
    }
    if (stray > 0) {
      turn.unseen += std::sqrt(turned_back_squared(lengths[i], lengths[1 - i], apart(),
                                                   std::min(across_now, across_before), stray));
      shows = shows && (fast_now || fast_before || turn.unseen <= turn.most);
    }
    turn.unseen = std::min(turn.unseen, turn.most);
  }
  return shows;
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
