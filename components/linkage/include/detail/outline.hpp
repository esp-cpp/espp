#pragma once

// Outlines in the plane: a point, a segment or a closed polygon, as a list of
// corners. Not an interface of its own (see linkage_parts.hpp and
// workspace_limits.hpp).

#include <algorithm>
#include <array>
#include <cmath>
#include <concepts>
#include <cstddef>
#include <iterator>
#include <limits>
#include <numbers>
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

/// The squared distance from a point to a segment.
template <std::floating_point T>
T squared_to_segment(const Vector2d<T> &p, const Vector2d<T> &from, const Vector2d<T> &to) {
  const Vector2d<T> along = to - from, d = p - from;
  const T length2 = along.magnitude_squared();
  const T t = length2 > 0 ? std::clamp(along.dot(d) / length2, T(0), T(1)) : T(0);
  return (d - along * t).magnitude_squared();
}

/// The largest coordinate in an outline, either way: what its corners round by.
template <std::floating_point T> T reach_of(const Outline<T> &outline) {
  const Box<T> box = box_of(outline);
  return std::max({-box.min.x(), -box.min.y(), box.max.x(), box.max.y()});
}

/// Whether two segments cross at a point inside both, each end of one more than
/// `tolerance` off the line of the other: nearer it is on that line, and which side
/// it is on is only rounding.
template <std::floating_point T>
bool segments_cross(const Vector2d<T> &a, const Vector2d<T> &b, const Vector2d<T> &c,
                    const Vector2d<T> &d, T tolerance) {
  const Vector2d<T> ab = b - a, cd = d - c;
  const T c_side = ab.cross(c - a), d_side = ab.cross(d - a);
  const T a_side = cd.cross(a - c), b_side = cd.cross(b - c);
  if ((c_side > 0) == (d_side > 0) || (a_side > 0) == (b_side > 0))
    return false;
  // a side is the distance off the line times the line's length
  return std::min(std::abs(c_side), std::abs(d_side)) > tolerance * ab.magnitude() &&
         std::min(std::abs(a_side), std::abs(b_side)) > tolerance * cd.magnitude();
}

/// Whether two of an outline's edges cross: its corners are out of order, and part
/// of what it is drawn round is outside it.
template <std::floating_point T> bool crosses_itself(const Outline<T> &outline) {
  const T tolerance = T(16) * std::numeric_limits<T>::epsilon() * reach_of(outline);
  for (size_t i = 0; i < outline.size(); i++) {
    for (size_t j = i + 2; j < outline.size(); j++) {
      if (segments_cross(outline[i], edge_end(outline, i), outline[j], edge_end(outline, j),
                         tolerance))
        return true;
    }
  }
  return false;
}

/// Whether an edge is in line with the one before it, but for rounding: its own and
/// that of the corners, which reach as far as `reach`.
template <std::floating_point T>
bool in_line(const Vector2d<T> &before, const Vector2d<T> &after, T reach) {
  const T first = before.magnitude(), second = after.magnitude();
  return std::abs(before.cross(after)) <= T(4) * std::numeric_limits<T>::epsilon() *
                                              (T(16) * first * second + reach * (first + second));
}

/// How a closed outline turns at its corners.
template <std::floating_point T> struct Turns {
  T total{0};      ///< all of them together, rad
  size_t left{0};  ///< how many go left, not only by rounding
  size_t right{0}; ///< and right
  size_t back{0};  ///< and straight back along the edge before
};
template <std::floating_point T> Turns<T> turns_of(const Outline<T> &outline) {
  // a corner given twice is one corner: only edges that have a length count
  Vector2d<T> before{};
  for (size_t i = outline.size(); i-- > 0 && !(before.magnitude_squared() > 0);)
    before = edge_end(outline, i) - outline[i];
  const T reach = reach_of(outline);
  Turns<T> found;
  for (size_t i = 0; i < outline.size(); i++) {
    const Vector2d<T> after = edge_end(outline, i) - outline[i];
    if (!(after.magnitude_squared() > 0))
      continue;
    const T side = before.cross(after), ahead = before.dot(after);
    found.total += std::atan2(side, ahead);
    if (!in_line(before, after, reach))
      (side > 0 ? found.left : found.right)++;
    else if (ahead < 0)
      found.back++;
    before = after;
  }
  return found;
}

/// Whether a closed outline turns once in all, as one that goes round once does,
/// and never straight back. What one drawn round twice, or as a star, encloses twice
/// would count as outside, and a spike of no width as nothing.
template <std::floating_point T> bool goes_round_once(const Outline<T> &outline) {
  const Turns<T> found = turns_of(outline);
  return found.back == 0 && std::abs(std::abs(found.total) - 2 * std::numbers::pi_v<T>) < T(1);
}

/// How many times an outline goes round a point, > 0 counter-clockwise.
template <std::floating_point T> int winding(const Outline<T> &outline, const Vector2d<T> &p) {
  int times = 0;
  for (size_t i = 0; i < outline.size(); i++) {
    const auto &a = outline[i], &b = edge_end(outline, i);
    if ((a.y() > p.y()) != (b.y() > p.y()) &&
        p.x() < (b.x() - a.x()) * (p.y() - a.y()) / (b.y() - a.y()) + a.x())
      times += b.y() > a.y() ? 1 : -1;
  }
  return times;
}

/// Whether what lies along a closed outline's edges, on either side of both their
/// ends, is in it once or not at all: an outline that crosses itself at a corner
/// has it twice, or the other way round, somewhere there.
template <std::floating_point T> bool encloses_once(const Outline<T> &outline) {
  const int once = doubled_area(outline) > 0 ? 1 : -1;
  const T rounding = T(16) * std::numeric_limits<T>::epsilon() * reach_of(outline);
  size_t wrong = 0;
  for (size_t i = 0; i < outline.size() && wrong == 0; i++) {
    const Vector2d<T> along = edge_end(outline, i) - outline[i];
    const Vector2d<T> beside = along.perpendicular() * T(0.0005);
    if (!(beside.magnitude() > rounding))
      continue; // too short an edge to tell its sides
    const Vector2d<T> start = outline[i] + along * T(0.02), end = outline[i] + along * T(0.98);
    const std::array<Vector2d<T>, 4> places{start - beside, start + beside, end - beside,
                                            end + beside};
    wrong += static_cast<size_t>(std::count_if(places.begin(), places.end(), [&](const auto &p) {
      const int times = winding(outline, p);
      return times != 0 && times != once;
    }));
  }
  return wrong == 0;
}

/// At least `corners` corners, all finite; three or more enclose an area, go round
/// it once, and their edges do not cross.
template <std::floating_point T> bool usable_outline(const Outline<T> &outline, size_t corners) {
  if (outline.size() < corners || outline.empty() ||
      !std::all_of(outline.begin(), outline.end(), [](const auto &p) { return finite(p); }))
    return false;
  if (outline.size() < 3)
    return true;
  const auto box = box_of(outline);
  return std::abs(doubled_area(outline)) >
             T(64) * std::numeric_limits<T>::epsilon() * (box.max - box.min).magnitude_squared() &&
         goes_round_once(outline) && !crosses_itself(outline) && encloses_once(outline);
}

/// Whether a usable outline turns only one way (a point and a segment do), but
/// for rounding.
template <std::floating_point T> bool is_convex(const Outline<T> &outline) {
  if (outline.size() < 4)
    return true;
  const Turns<T> found = turns_of(outline);
  return found.left == 0 || found.right == 0;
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

/// How deep in an outline another's edges go, < 0 where they do not.
template <std::floating_point T> struct Depth {
  T ending{-1};  ///< those that end in it, or at its edge
  T through{-1}; ///< those that run right through, out at both ends
  T outside{-1}; ///< and how far out of it they go
};

/// Look for an outline's edges in another: at its corners, and at three points of
/// every piece of an edge between two crossings, since a block may sink into one
/// just as wide with every corner on an edge. `into` takes the other's points into
/// the outline's frame.
template <std::floating_point T, typename Into>
Depth<T> depth_of(const Outline<T> &outline, const Outline<T> &other, const Into &into) {
  Depth<T> depth;
  const auto probe = [&](const Vector2d<T> &p, T &deepest) {
    T &most = encloses(outline, p) ? deepest : depth.outside;
    most = std::max(most, edge_distance(outline, p));
  };
  for (size_t i = 0; i < edge_count(other); i++) {
    const Vector2d<T> from = into(other[i]), to = into(edge_end(other, i)), along = to - from;
    probe(from, depth.ending);
    probe(to, depth.ending);
    for (T start = 0; start < 1;) {
      T end = 1; // or the first crossing after `start`
      for (size_t j = 0; j < edge_count(outline); j++) {
        const Vector2d<T> edge = edge_end(outline, j) - outline[j], off = outline[j] - from;
        const T across = along.cross(edge);
        if (across == 0)
          continue;
        const T at = off.cross(edge) / across, on_edge = off.cross(along) / across;
        // one too many only makes the pieces shorter
        if (on_edge > T(-0.001) && on_edge < T(1.001) && at > start && at < end)
          end = at;
      }
      for (const T share : {T(0.25), T(0.5), T(0.75)})
        probe(from + along * (start + (end - start) * share),
              start > 0 && end < 1 ? depth.through : depth.ending);
      start = end;
    }
  }
  return depth;
}

/// The shortest move square to one of an outline's edges that takes another clear
/// of it: <= 0 when one of them has the two on either side of it already, infinite
/// for a point, which has none. `into` takes the other's points into its frame.
template <std::floating_point T, typename Into>
T shortest_way_out(const Outline<T> &outline, const Outline<T> &other, const Into &into) {
  T best = std::numeric_limits<T>::infinity();
  for (size_t i = 0; i < edge_count(outline); i++) {
    const Vector2d<T> along = edge_end(outline, i) - outline[i];
    const T length = along.magnitude();
    if (!(length > 0))
      continue;
    T low = 0, high = 0; // the outline's extent square to the edge, from the edge
    for (const auto &p : outline) {
      const T at = along.cross(p - outline[i]) / length;
      low = std::min(low, at);
      high = std::max(high, at);
    }
    T other_low = std::numeric_limits<T>::infinity(), other_high = -other_low;
    for (const auto &p : other) {
      const T at = along.cross(into(p) - outline[i]) / length;
      other_low = std::min(other_low, at);
      other_high = std::max(other_high, at);
    }
    best = std::min({best, high - other_low, other_high - low});
  }
  return best;
}

/**
 * The distance between two outlines; overlapping, minus the shortest move that
 * takes them apart, which is exact while `both_convex`. Otherwise it is how deep the
 * edges of one end in the other, and minus infinity when one runs right through the
 * other: there is no telling how far that is, or which way is out. Outlines that
 * only touch (to `touching`) are 0 apart. `to_a` takes b's points into a's frame,
 * `to_b` a's into b's.
 */
template <std::floating_point T, typename ToA, typename ToB>
T outline_gap(const Outline<T> &a, const Outline<T> &b, const ToA &to_a, const ToB &to_b,
              T touching, bool both_convex) {
  T best = std::numeric_limits<T>::infinity(); // squared
  bool overlap = encloses(a, to_a(b[0])) || encloses(b, to_b(a[0]));
  for (size_t j = 0; j < edge_count(b) && !overlap; j++) {
    const Vector2d<T> from = to_a(b[j]), to = to_a(edge_end(b, j));
    for (size_t i = 0; i < edge_count(a); i++) {
      const auto &start = a[i], &end = edge_end(a, i);
      if (segments_cross(start, end, from, to, touching / 4)) {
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
  // a line square to which they are apart, or the least there is to go
  const T way_out = std::min(shortest_way_out(a, b, to_a), shortest_way_out(b, a, to_b));
  if (way_out <= touching || std::isinf(way_out)) // two points have no such line
    return 0;
  if (both_convex)
    return -way_out;
  const Depth<T> b_in_a = depth_of(a, b, to_a), a_in_b = depth_of(b, a, to_b);
  // where a corner of one is in the other, an edge of the other passes behind it, less deep
  const T ending = std::max(b_in_a.ending, a_in_b.ending);
  const T through = std::max(b_in_a.through, a_in_b.through);
  // touching all along, and neither goes out of the other: the same shape twice
  const bool closed = a.size() > 2 && b.size() > 2;
  const bool one_place =
      ending <= touching && closed && std::min(b_in_a.outside, a_in_b.outside) <= touching;
  // and one may be too thin for a point of an edge to be in it
  const bool crossed = overlap && ending < 0;
  if (through > std::max(ending, touching) || crossed || one_place)
    return -std::numeric_limits<T>::infinity();
  return -std::max(ending, T(0));
}
} // namespace detail
} // namespace linkage
} // namespace espp
