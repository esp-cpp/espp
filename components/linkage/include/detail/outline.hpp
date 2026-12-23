#pragma once

// Outlines in the plane: a point, a segment or a closed polygon, as a list of
// corners. Not an interface of its own (see linkage_parts.hpp and
// workspace_limits.hpp).

#include <algorithm>
#include <cmath>
#include <concepts>
#include <cstddef>
#include <iterator>
#include <limits>
#include <vector>

#include "detail/linkage_math.hpp"
#include "vector2d.hpp"

namespace espp {
namespace linkage {
namespace detail {
template <std::floating_point T> using Outline = std::vector<Vector2d<T>>;

template <std::floating_point U, std::floating_point T>
Outline<U> cast_outline(const Outline<T> &outline) {
  Outline<U> out;
  out.reserve(outline.size());
  std::transform(outline.begin(), outline.end(), std::back_inserter(out), [](const auto &p) {
    return Vector2d<U>(static_cast<U>(p.x()), static_cast<U>(p.y()));
  });
  return out;
}

/// How many edges: a point is one of no length, and only three corners or more close.
template <std::floating_point T> size_t edge_count(const Outline<T> &outline) {
  return outline.size() < 3 ? 1 : outline.size();
}
/// The end of edge `i`, which starts at corner `i`.
template <std::floating_point T> const Vector2d<T> &edge_end(const Outline<T> &outline, size_t i) {
  return outline[i + 1 < outline.size() ? i + 1 : (outline.size() == 2 ? 1 : 0)];
}

/// The corners' extent along each axis.
template <std::floating_point T> struct Box { Vector2d<T> min{}, max{}; };
template <std::floating_point T> Box<T> box_of(const Outline<T> &outline) {
  Box<T> box{outline.front(), outline.front()};
  for (const auto &p : outline) {
    box.min = Vector2d<T>{std::min(box.min.x(), p.x()), std::min(box.min.y(), p.y())};
    box.max = Vector2d<T>{std::max(box.max.x(), p.x()), std::max(box.max.y(), p.y())};
  }
  return box;
}

/// Twice the area enclosed, > 0 counter-clockwise, measured from the first
/// corner so an outline far from the origin keeps its digits.
template <std::floating_point T> T doubled_area(const Outline<T> &outline) {
  T sum = 0;
  for (size_t i = 1; i + 1 < outline.size(); i++)
    sum += (outline[i] - outline[0]).cross(outline[i + 1] - outline[0]);
  return sum;
}

/// At least `corners` corners, all finite; three or more enclose an area.
template <std::floating_point T> bool usable_outline(const Outline<T> &outline, size_t corners) {
  if (outline.size() < corners || outline.empty() ||
      !std::all_of(outline.begin(), outline.end(), [](const auto &p) { return finite(p); }))
    return false;
  if (outline.size() < 3)
    return true;
  const auto box = box_of(outline);
  return std::abs(doubled_area(outline)) >
         T(64) * std::numeric_limits<T>::epsilon() * (box.max - box.min).magnitude_squared();
}

/// The squared distance from a point to a segment.
template <std::floating_point T>
T squared_to_segment(const Vector2d<T> &p, const Vector2d<T> &from, const Vector2d<T> &to) {
  const Vector2d<T> along = to - from, d = p - from;
  const T length2 = along.magnitude_squared();
  const T t = length2 > 0 ? std::clamp(along.dot(d) / length2, T(0), T(1)) : T(0);
  return (d - along * t).magnitude_squared();
}

/// Whether two segments cross at a point inside both.
template <std::floating_point T>
bool segments_cross(const Vector2d<T> &a, const Vector2d<T> &b, const Vector2d<T> &c,
                    const Vector2d<T> &d) {
  const Vector2d<T> ab = b - a, cd = d - c;
  const T c_side = ab.cross(c - a), d_side = ab.cross(d - a);
  const T a_side = cd.cross(a - c), b_side = cd.cross(b - c);
  return ((c_side > 0 && d_side < 0) || (c_side < 0 && d_side > 0)) &&
         ((a_side > 0 && b_side < 0) || (a_side < 0 && b_side > 0));
}

/// Whether an outline encloses a point (even-odd; nothing is inside a point or a
/// segment). A point on an edge may go either way.
template <std::floating_point T> bool encloses(const Outline<T> &outline, const Vector2d<T> &p) {
  if (outline.size() < 3)
    return false;
  bool inside = false;
  for (size_t i = 0; i < outline.size(); i++) {
    const auto &a = outline[i], &b = edge_end(outline, i);
    if ((a.y() > p.y()) != (b.y() > p.y()) &&
        p.x() < (b.x() - a.x()) * (p.y() - a.y()) / (b.y() - a.y()) + a.x())
      inside = !inside;
  }
  return inside;
}

/// The distance from a point to an outline's nearest edge.
template <std::floating_point T> T edge_distance(const Outline<T> &outline, const Vector2d<T> &p) {
  T best = std::numeric_limits<T>::infinity();
  for (size_t i = 0; i < edge_count(outline); i++)
    best = std::min(best, squared_to_segment(p, outline[i], edge_end(outline, i)));
  return std::sqrt(best);
}

/// How far a point is on the right side of an outline (inside it, or outside):
/// the distance to its nearest edge, < 0 on the wrong side, NaN for a point that is
/// not finite (which the comparisons would take for one far outside). On the right
/// side, a distance of `enough` or more need not be exact.
template <std::floating_point T>
T depth_in(const Outline<T> &outline, const Vector2d<T> &p, bool inside, T enough) {
  if (!finite(p))
    return std::numeric_limits<T>::quiet_NaN();
  const bool right = encloses(outline, p) == inside;
  if (right && enough <= 0)
    return 0; // which is all there is to know, without looking at every edge again
  const T distance = edge_distance(outline, p);
  return right ? distance : -distance;
}

/// How deep in an outline the deepest of another's corners and edge middles is;
/// < 0 when none is inside. `into` takes the other's points into its frame. The
/// middles are for sides that run along each other: a block sinking into one just
/// as wide has every corner on an edge.
template <std::floating_point T, typename Into>
T deepest_in(const Outline<T> &outline, const Outline<T> &other, const Into &into) {
  T deepest = -1;
  for (size_t i = 0; i < edge_count(other); i++) {
    const Vector2d<T> from = into(other[i]), to = into(edge_end(other, i));
    for (const auto &p : {from, (from + to) / T(2), to}) {
      if (encloses(outline, p))
        deepest = std::max(deepest, edge_distance(outline, p));
    }
  }
  return deepest;
}

/**
 * The distance between two outlines; overlapping, minus how far the deepest
 * corner (or edge's middle) of one is inside the other. Minus infinity when that
 * does not say how far: they cross with none inside, or two closed ones have edges
 * closer than `touching` and none deeper (they rest on each other, or are the same
 * outline in the same place). `to_a` takes b's points into a's frame, `to_b` a's
 * into b's.
 */
template <std::floating_point T, typename ToA, typename ToB>
T outline_gap(const Outline<T> &a, const Outline<T> &b, const ToA &to_a, const ToB &to_b,
              T touching) {
  T best = std::numeric_limits<T>::infinity(); // squared
  bool overlap = encloses(a, to_a(b[0])) || encloses(b, to_b(a[0]));
  for (size_t j = 0; j < edge_count(b) && !overlap; j++) {
    const Vector2d<T> from = to_a(b[j]), to = to_a(edge_end(b, j));
    for (size_t i = 0; i < edge_count(a); i++) {
      const auto &start = a[i], &end = edge_end(a, i);
      if (segments_cross(start, end, from, to)) {
        overlap = true;
        break;
      }
      best =
          std::min({best, squared_to_segment(from, start, end), squared_to_segment(to, start, end),
                    squared_to_segment(start, from, to), squared_to_segment(end, from, to)});
    }
  }
  if (!overlap && best > touching * touching)
    return std::sqrt(best);
  const T deepest = std::max(deepest_in(a, b, to_a), deepest_in(b, a, to_b));
  const bool closed = a.size() > 2 && b.size() > 2;
  if (deepest > touching || (deepest >= 0 && !closed))
    return -deepest;
  return overlap || closed ? -std::numeric_limits<T>::infinity() : std::sqrt(best);
}
} // namespace detail
} // namespace linkage
} // namespace espp
