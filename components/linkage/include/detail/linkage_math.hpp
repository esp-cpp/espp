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

namespace espp {
namespace linkage {
namespace detail {
/// A length to treat as zero.
template <std::floating_point T> constexpr T tiny() {
  return std::numeric_limits<T>::min() * T(1e6);
}

/// |sin| below which two links count as in line (a straight knee matches
/// either bend). The angle of a nearly straight knee is ill-conditioned (acos
/// near 1), so this is about sqrt(epsilon).
template <std::floating_point T> T straight_tolerance() {
  return T(4) * std::sqrt(std::numeric_limits<T>::epsilon());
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

/// How far a point is left of the line from -> to; 0 when that is no line.
template <std::floating_point T>
T left_by(const Vector2d<T> &from, const Vector2d<T> &to, const Vector2d<T> &point) {
  const Vector2d<T> line = to - from;
  const T length = line.magnitude();
  return length > 0 ? line.cross(point - from) / length : T(0);
}

/// The unit vector at an angle.
template <std::floating_point T> Vector2d<T> direction(T angle) {
  return Vector2d<T>(std::cos(angle), std::sin(angle));
}

/// Whether `after` turns counter-clockwise (or clockwise) from `before`, or the
/// two are in line (to straight_tolerance()); `lengths` is the product of their
/// lengths.
template <std::floating_point T>
bool turns(const Vector2d<T> &before, const Vector2d<T> &after, T lengths, bool counter_clockwise) {
  const T s = before.cross(after);
  return std::abs(s) <= straight_tolerance<T>() * lengths || (s > 0) == counter_clockwise;
}

/// Whether a point is left (or right) of the line from -> to, or on it. The
/// side is a cross product of well-conditioned vectors, so "on it" is only a
/// few epsilon: a wider tolerance would let an inverse return a pose of the
/// other closure, which the forward solve of its angles does not reproduce.
template <std::floating_point T>
bool on_side(const Vector2d<T> &from, const Vector2d<T> &to, const Vector2d<T> &point, bool left) {
  const Vector2d<T> line = to - from, to_point = point - from;
  const T lengths = line.magnitude() * to_point.magnitude();
  const T s = line.cross(to_point);
  return std::abs(s) <= T(64) * std::numeric_limits<T>::epsilon() * lengths || (s > 0) == left;
}

/// Where a circle about `a` meets one about `b`, on the left (or right) of the
/// line a -> b; nothing when they do not meet (to `tolerance`).
template <std::floating_point T>
std::optional<Vector2d<T>> circles_meet(const Vector2d<T> &a, T radius_a, const Vector2d<T> &b,
                                        T radius_b, bool left, T tolerance) {
  const Vector2d<T> between = b - a;
  const T d = between.magnitude();
  if (d < tiny<T>() || d > radius_a + radius_b + tolerance ||
      d < std::abs(radius_a - radius_b) - tolerance)
    return std::nullopt;
  const T along = (radius_a * radius_a - radius_b * radius_b + d * d) / (2 * d);
  const T h = std::sqrt(std::max(radius_a * radius_a - along * along, T(0)));
  const Vector2d<T> unit = between / d;
  return a + unit * along + unit.perpendicular() * (left ? h : -h);
}

/// The two directions of a two-link arm's first link that put the end of its
/// second link at a target (one when the arm is straight or folded), the one
/// that bends the knee counter-clockwise first or second. Returns how many (0
/// when out of reach by more than `tolerance`).
template <std::floating_point T>
size_t two_link(const Vector2d<T> &pivot, T first, T second, const Vector2d<T> &target, T tolerance,
                bool ccw_first, std::array<T, 2> &angles) {
  const Vector2d<T> to = target - pivot;
  const T d = to.magnitude();
  if (d < tiny<T>() || d > first + second + tolerance || d < std::abs(first - second) - tolerance)
    return 0;
  const T cos_interior =
      std::clamp((first * first + d * d - second * second) / (2 * first * d), T(-1), T(1));
  const T interior = std::acos(cos_interior);
  const T base = std::atan2(to.y(), to.x());
  const T bend = ccw_first ? -interior : interior;
  angles[0] = wrap_angle(base + bend);
  angles[1] = wrap_angle(base - bend);
  return interior > 0 ? 2 : 1;
}
} // namespace detail
} // namespace linkage
} // namespace espp
