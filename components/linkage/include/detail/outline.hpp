#pragma once

// Outlines in the plane: a point, a segment or a closed polygon, as a list of
// corners. Not an interface of its own (see linkage_parts.hpp and
// workspace_limits.hpp).

#include <algorithm>
#include <array>
#include <cmath>
#include <concepts>
#include <cstddef>
#include <cstdint>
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

/// The nearest that two things are, of what has been looked at so far.
template <std::floating_point T> struct Nearest {
  T squared{std::numeric_limits<T>::infinity()}; ///< the distance, squared
  Vector2d<T> way{}; ///< the direction between them there, of any length and either way
};

/// Look at how near a point is to a segment. It divides only for one that is nearer
/// than the last, which of many edges few are.
template <std::floating_point T>
void look_at(const Vector2d<T> &p, const Vector2d<T> &from, const Vector2d<T> &to,
             Nearest<T> &nearest) {
  const Vector2d<T> along = to - from, d = p - from;
  const T length2 = along.magnitude_squared(), ahead = along.dot(d);
  if (ahead > 0 && ahead < length2) { // between its ends: the distance off its line
    const T cross = along.cross(d);
    if (cross * cross < nearest.squared * length2)
      nearest = {cross * cross / length2, along.perpendicular()};
    return;
  }
  const Vector2d<T> off = ahead > 0 ? p - to : d;
  if (off.magnitude_squared() < nearest.squared)
    nearest = {off.magnitude_squared(), off};
}

/// Whether a point is nearer to a segment than `distance`.
template <std::floating_point T>
bool is_within(const Vector2d<T> &p, const Vector2d<T> &from, const Vector2d<T> &to, T distance) {
  const Vector2d<T> along = to - from, before = p - from, after = p - to;
  const T limit = distance * distance, cross = along.cross(before);
  if (along.dot(before) > 0 && along.dot(after) < 0)
    return cross * cross < limit * along.magnitude_squared();
  return before.magnitude_squared() < limit || after.magnitude_squared() < limit;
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
  if ((c_side > 0) == (d_side > 0))
    return false;
  const T a_side = cd.cross(a - c), b_side = cd.cross(b - c);
  if ((a_side > 0) == (b_side > 0))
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
  T total{0};     ///< all of them together, rad
  size_t back{0}; ///< and how many go straight back along the edge before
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
    if (ahead < 0 && in_line(before, after, reach))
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

/// Whether an edge crosses the ray from a point toward +x.
template <std::floating_point T>
bool crosses_ray(const Vector2d<T> &a, const Vector2d<T> &b, const Vector2d<T> &p) {
  if ((a.y() > p.y()) == (b.y() > p.y()))
    return false;
  const T side = (b - a).cross(p - a);
  return b.y() > a.y() ? side > 0 : side < 0;
}

/// How many times an outline goes round a point, > 0 counter-clockwise.
template <std::floating_point T> int winding(const Outline<T> &outline, const Vector2d<T> &p) {
  int times = 0;
  for (size_t i = 0; i < outline.size(); i++) {
    const auto &a = outline[i], &b = edge_end(outline, i);
    if (crosses_ray(a, b, p))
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

/// Whether an outline encloses a point (even-odd; nothing is inside a point or a
/// segment). A point on an edge may go either way.
template <std::floating_point T> bool encloses(const Outline<T> &outline, const Vector2d<T> &p) {
  if (outline.size() < 3)
    return false;
  bool inside = false;
  const Vector2d<T> *a = &outline.back();
  for (const auto &b : outline) {
    inside = inside != crosses_ray(*a, b, p);
    a = &b;
  }
  return inside;
}

/// The distance from a point to an outline's nearest edge. As look_at(), but each
/// corner is looked at once, though two edges share it.
template <std::floating_point T> T edge_distance(const Outline<T> &outline, const Vector2d<T> &p) {
  Vector2d<T> before = p - outline.back();
  T nearest = before.magnitude_squared();
  for (const auto &corner : outline) {
    const Vector2d<T> after = p - corner, along = before - after;
    if (along.dot(before) > 0 && along.dot(after) < 0) { // between the edge's ends
      const T cross = along.cross(before), length2 = along.magnitude_squared();
      if (cross * cross < nearest * length2)
        nearest = cross * cross / length2;
    }
    nearest = std::min(nearest, after.magnitude_squared());
    before = after;
  }
  return std::sqrt(nearest);
}

/// The convex hull of an outline's corners, counter-clockwise.
template <std::floating_point T> Outline<T> hull_of(Outline<T> corners) {
  std::sort(corners.begin(), corners.end(), [](const auto &a, const auto &b) {
    return a.x() < b.x() || (a.x() == b.x() && a.y() < b.y());
  });
  Outline<T> hull; // along the bottom, then back along the top
  hull.reserve(corners.size() + 1);
  const auto add = [&](const Vector2d<T> &p, size_t kept) {
    while (hull.size() > kept && (hull.back() - hull[hull.size() - 2]).cross(p - hull.back()) <= 0)
      hull.pop_back();
    hull.push_back(p);
  };
  for (const auto &p : corners)
    add(p, 1);
  const size_t bottom = hull.size();
  for (size_t i = corners.size() - 1; i-- > 0;)
    add(corners[i], bottom);
  hull.pop_back(); // where it began
  return hull;
}

/// Whether a usable outline is convex (a point and a segment are), but for dents no
/// deeper than 1/100000 of its size, or `rounding`: a corner along a straight side is
/// off it by what the coordinates round to, in a file as well.
template <std::floating_point T> bool is_convex(const Outline<T> &outline, T rounding = T(0)) {
  if (outline.size() < 4)
    return true;
  const auto box = box_of(outline);
  const T size = (box.max - box.min).magnitude(), allowed = std::max(T(1e-5) * size, rounding);
  const Outline<T> hull = hull_of(outline);
  // no corner deep in the hull, and no edge across it: that would leave out an area
  return doubled_area(hull) - std::abs(doubled_area(outline)) <= 4 * allowed * size &&
         std::all_of(outline.begin(), outline.end(),
                     [&](const auto &p) { return edge_distance(hull, p) <= allowed; });
}

/**
 * How far each of a few points near each other is on the right side of a closed
 * outline (inside it, or outside): the distance to its nearest edge, < 0 on the
 * wrong side, NaN if one is not finite (which the comparisons would take for one far
 * outside). On the right side, one of `enough` or more comes back as `enough`: then
 * one look at the box they are all in does for most edges.
 * @param count How many of the points there are, at least one.
 */
template <std::floating_point T, size_t N>
void depths_in(const Outline<T> &outline, const std::array<Vector2d<T>, N> &points, size_t count,
               bool inside, T enough, std::array<T, N> &depths) {
  Box<T> box{points[0], points[0]};
  T sum = 0; // finite only when they all are
  for (size_t i = 0; i < count; i++) {
    const Vector2d<T> &p = points[i];
    sum += p.x() + p.y();
    box.min = Vector2d<T>{std::min(box.min.x(), p.x()), std::min(box.min.y(), p.y())};
    box.max = Vector2d<T>{std::max(box.max.x(), p.x()), std::max(box.max.y(), p.y())};
  }
  if (!std::isfinite(sum)) {
    depths.fill(std::numeric_limits<T>::quiet_NaN());
    return;
  }
  const auto look = [&](size_t i, bool enclosed) {
    const T distance = edge_distance(outline, points[i]);
    depths[i] = enclosed == inside ? distance : -distance;
  };
  if (std::isinf(enough)) { // every edge counts
    for (size_t i = 0; i < count; i++)
      look(i, encloses(outline, points[i]));
    return;
  }
  const bool measured = enough > 0; // whether the side is not all there is to know
  if (!measured)
    enough = 0;
  const T low = box.min.y() - enough, high = box.max.y() + enough;
  const T left = box.min.x() - enough, right = box.max.x() + enough;
  const Vector2d<T> middle = (box.min + box.max) * T(0.5), half = (box.max - box.min) * T(0.5);
  uint32_t enclosed = 0; // a bit for each point
  uint32_t is_near = 0;  // and one for each that an edge is nearer to than enough
  // where a corner is: below all of the points, above them, or neither
  constexpr unsigned kBelow = 1, kAbove = 2;
  const auto place = [&](const Vector2d<T> &p) {
    return p.y() < low ? kBelow : (p.y() > high ? kAbove : 0U);
  };
  const Vector2d<T> *from = &outline.back();
  unsigned from_place = place(*from);
  for (const auto &to : outline) {
    const Vector2d<T> &a = *from;
    const unsigned to_place = place(to), both = from_place & to_place,
                   either = from_place | to_place;
    from = &to;
    from_place = to_place;
    if (both != 0)
      continue; // it crosses no ray, and is far enough from every point
    if (either == (kBelow | kAbove)) {
      // it goes past all of them: are they all on one side of it, and far enough?
      const Vector2d<T> along = to - a;
      const T side = along.cross(middle - a);
      const T off =
          std::abs(side) - std::abs(along.x()) * half.y() - std::abs(along.y()) * half.x();
      if (off > 0 && (!measured || off * off >= enough * enough * along.magnitude_squared())) {
        if ((side > 0) == (along.y() > 0))
          enclosed = ~enclosed;
        continue;
      }
    }
    for (size_t i = 0; i < count; i++) {
      if (crosses_ray(a, to, points[i]))
        enclosed ^= 1U << i;
    }
    if (!measured || (a.x() < left && to.x() < left) || (a.x() > right && to.x() > right))
      continue;
    for (size_t i = 0; i < count; i++) {
      if (is_within(points[i], a, to, enough))
        is_near |= 1U << i;
    }
  }
  for (size_t i = 0; i < count; i++) {
    const bool in = ((enclosed >> i) & 1) != 0;
    if (in != inside || ((is_near >> i) & 1) != 0)
      look(i, in);
    else
      depths[i] = enough;
  }
}

/// Whether two outlines are `enough` apart or more square to a line: what is all on
/// either side of a strip that wide is at least as far apart, whatever its shape.
/// `axis` is the line's normal, of any length, in a's frame and in b's, and `offset`
/// how far along it b's origin is from a's, times that length.
template <std::floating_point T>
bool apart_along(const Outline<T> &a, const Vector2d<T> &axis_a, const Outline<T> &b,
                 const Vector2d<T> &axis_b, T offset, T enough) {
  constexpr T infinity = std::numeric_limits<T>::infinity();
  T a_low = infinity, a_high = -infinity, b_low = infinity, b_high = -infinity;
  for (const auto &p : a) {
    const T at = axis_a.dot(p);
    a_low = std::min(a_low, at);
    a_high = std::max(a_high, at);
  }
  for (const auto &p : b) {
    const T at = axis_b.dot(p);
    b_low = std::min(b_low, at);
    b_high = std::max(b_high, at);
  }
  const T between = std::max(b_low + offset - a_high, a_low - (b_high + offset));
  return between > 0 && between * between >= enough * enough * axis_a.magnitude_squared();
}

/// How deep in an outline another's edges go, < 0 where they do not.
template <std::floating_point T> struct Depth {
  T ending{-1};  ///< those that end in it, or at its edge
  T through{-1}; ///< those that run right through, out at both ends
  T outside{-1}; ///< and how far out of it they go
};

/// Look for an outline's edges in another: at its corners, and at three points of
/// every piece of an edge between two crossings, since a block may sink into one
/// just as wide with every corner on an edge. A corner of the outline that is on the
/// edge, to `touching`, ends a piece as well: along a side it is hardly in, and may be
/// deep in from there on. It stops at the first place deeper than `touching`. `into`
/// takes the other's points into the outline's frame.
template <std::floating_point T, typename Into>
Depth<T> depth_of(const Outline<T> &outline, const Outline<T> &other, const Into &into,
                  T touching) {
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
      const T length2 = along.magnitude_squared(), beside = 2 * touching;
      for (const auto &corner : outline) {
        const T off = along.cross(corner - from), at = along.dot(corner - from) / length2;
        if (off * off <= beside * beside * length2 && at > start && at < end)
          end = at;
      }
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
      if (std::max(depth.ending, depth.through) > touching)
        return depth; // more than touching, which is all there is to know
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
    const T length2 = along.magnitude_squared();
    if (!(length2 > 0))
      continue;
    const Vector2d<T> unit = along * (1 / std::sqrt(length2));
    T low = 0, high = 0; // the outline's extent square to the edge, from the edge
    for (const auto &p : outline) {
      const T at = unit.cross(p - outline[i]);
      low = std::min(low, at);
      high = std::max(high, at);
    }
    T other_low = std::numeric_limits<T>::infinity(), other_high = -other_low;
    for (const auto &p : other) {
      const T at = unit.cross(into(p) - outline[i]);
      other_low = std::min(other_low, at);
      other_high = std::max(other_high, at);
    }
    best = std::min({best, high - other_low, other_high - low});
  }
  return best;
}

/**
 * The distance between two outlines; overlapping while `both_convex`, minus the
 * shortest move that takes them apart. Overlapping otherwise it is minus infinity:
 * how deep they are at the places looked at does not say whether they are getting
 * further in somewhere else. `touching` is how far the corners' coordinates round:
 * less than that apart or in each other it is not known whether the edges cross, so
 * other things have to tell. `to_a` takes b's points into a's frame, `to_b` a's into
 * b's. `way` is the direction between them where they are nearest, in a's frame; zero
 * when they overlap.
 */
template <std::floating_point T, typename ToA, typename ToB>
T outline_gap(const Outline<T> &a, const Outline<T> &b, const ToA &to_a, const ToB &to_b,
              T touching, bool both_convex, Vector2d<T> &way) {
  way = {};
  // the end of a closed outline's edge is the start of the next
  const bool a_open = a.size() < 3, b_open = b.size() < 3;
  Vector2d<T> from = to_a(b[0]);
  bool overlap = encloses(a, from) || encloses(b, to_b(a[0]));
  Nearest<T> nearest;
  for (size_t j = 0; j < edge_count(b) && !overlap; j++) {
    const Vector2d<T> to = to_a(edge_end(b, j));
    for (size_t i = 0; i < edge_count(a); i++) {
      const auto &start = a[i], &end = edge_end(a, i);
      if (segments_cross(start, end, from, to, touching / 4)) {
        overlap = true;
        break;
      }
      look_at(from, start, end, nearest);
      look_at(start, from, to, nearest);
      if (b_open)
        look_at(to, start, end, nearest);
      if (a_open)
        look_at(end, from, to, nearest);
    }
    from = to;
  }
  const T distance = overlap ? T(0) : std::sqrt(nearest.squared);
  if (distance > touching) {
    way = nearest.way;
    return distance;
  }
  // a line square to which they are apart, or the least there is to go
  const T way_out = std::min(shortest_way_out(a, b, to_a), shortest_way_out(b, a, to_b));
  if (way_out <= 0 || std::isinf(way_out)) // (two points have no such line)
    return distance;
  if (both_convex)
    return -way_out;
  // whether they only touch, as far as the edges show
  const Depth<T> b_in_a = depth_of(a, b, to_a, touching), a_in_b = depth_of(b, a, to_b, touching);
  const T ending = std::max(b_in_a.ending, a_in_b.ending);
  const T through = std::max(b_in_a.through, a_in_b.through);
  // touching all along, and neither goes out of the other: the same shape twice
  const bool closed = a.size() > 2 && b.size() > 2;
  const bool one_place = closed && std::min(b_in_a.outside, a_in_b.outside) <= touching;
  // and an edge may run right through one that is too thin for a point of it to be in it
  const bool crossed = overlap && ending < 0;
  // how far in, also of a line whose ends both stick out
  const T in = std::max(ending, through);
  if (in > touching || crossed || one_place)
    return -std::numeric_limits<T>::infinity();
  return in > 0 ? -in : distance;
}
} // namespace detail
} // namespace linkage
} // namespace espp
