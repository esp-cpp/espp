#pragma once

// The body that grows out to where two shapes can be taken apart: what the EPA algorithm of
// collision.hpp keeps from step to step. Not an interface of its own.

#include <algorithm>
#include <array>
#include <cmath>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <limits>

#include "collision_shapes.hpp"
#include "detail/simplex.hpp"

namespace espp {
namespace collision {
namespace detail {
/**
 * A body with corners that are ways from the one core to the other, so that it lies inside the
 * shape that all of those ways make. Each corner is on the outside of that. With 0 inside, the
 * side of it that is nearest to 0 is no further than the way out is.
 *
 * A side has a direction out of the body, a unit vector, and how far it is from 0 along that:
 * less than 0 when 0 is on the outer side of it, and infinity when nothing is to be found there.
 */
template <Vector V> class Polytope;

/// The point of a side that is straight out from 0: where that is on the first shape, and by how
/// much of the side it is beside it (when other sides are in the same plane it is on one of them).
template <Vector V> struct Foot {
  V on_a{};
  ScalarOf<V> beside{0};
};

/// What a body in the plane and one in space have in common: their corners.
template <Vector V, size_t kMost> class PolytopeCorners {
public:
  using T = ScalarOf<V>;
  /// The most corners. Then it has to do with what was found.
  static constexpr size_t kMostCorners = kMost;

  bool is_full() const { return count_ == kMost; }
  /// Whether a corner is one of its own already.
  bool has(const V &way) const {
    return std::any_of(corners_.begin(), corners_.begin() + count_,
                       [&](const Point &p) { return p.between == way; });
  }

protected:
  /// (where it is on the other shape follows from those two)
  struct Point {
    V on_a{};
    V between{};
  };
  /// A side that has no size, or is too large, has no direction either. Along that everything is 0
  /// apart, so nobody may look there: it is endlessly far from 0.
  static T offset(const V &out, const V &corner) {
    return is_unit(out) ? out.dot(corner) : std::numeric_limits<T>::infinity();
  }
  uint8_t keep(const Corner<V> &corner) {
    corners_[count_] = {corner.on_a, corner.between};
    return static_cast<uint8_t>(count_++);
  }

  std::array<Point, kMost> corners_{};
  size_t count_{0};
};

/// In the plane: a polygon. Its sides need not be in order, as a new corner only ever divides one.
template <std::floating_point T>
class Polytope<Vector2d<T>> : public PolytopeCorners<Vector2d<T>, 32> {
  using V = Vector2d<T>;
  using Base = PolytopeCorners<V, 32>;
  using Base::corners_;

public:
  struct Side {
    V out{};
    T offset{0};
    std::array<uint8_t, 2> corners{};
  };

  /// Begin with a triangle.
  void begin(const std::array<Corner<V>, 3> &all) {
    for (const auto &corner : all)
      Base::keep(corner);
    const V one = all[1].between - all[0].between, other = all[2].between - all[0].between;
    const bool left = one.cross(other) > 0;
    for (uint8_t i = 0; i < 3; i++) {
      const auto next = static_cast<uint8_t>((i + 1) % 3);
      sides_[sides_count_++] = left ? side(i, next) : side(next, i);
    }
  }
  /// The side that is nearest to 0.
  size_t nearest() const {
    return static_cast<size_t>(
        std::min_element(sides_.begin(), sides_.begin() + sides_count_,
                         [](const Side &a, const Side &b) { return a.offset < b.offset; }) -
        sides_.begin());
  }
  const Side &operator[](size_t i) const { return sides_[i]; }
  size_t sides() const { return sides_count_; }
  /// Never come back to a side: there is nothing further out.
  void set_aside(size_t i) { sides_[i].offset = std::numeric_limits<T>::infinity(); }

  /// Grow to a corner that is outside of a side.
  bool grow(size_t from, const Corner<V> &corner, const T &) {
    const auto [a, b] = sides_[from].corners;
    const uint8_t c = Base::keep(corner);
    sides_[from] = side(a, c);
    sides_[sides_count_++] = side(c, b);
    return true;
  }

  /// How far out the corners of a side are along a direction, at the least.
  T least_out(size_t i, const V &direction) const {
    const auto &[a, b] = sides_[i].corners;
    return std::min(direction.dot(corners_[a].between), direction.dot(corners_[b].between));
  }
  /// Where the way from 0 straight to a side gets to it.
  Foot<V> foot(size_t i) const {
    const auto &a = corners_[sides_[i].corners[0]], &b = corners_[sides_[i].corners[1]];
    const V along = b.between - a.between;
    const T length = along.magnitude_squared();
    const T share = length > 0 ? -a.between.dot(along) / length : T(0);
    return {a.on_a + (b.on_a - a.on_a) * std::clamp(share, T(0), T(1)),
            std::max({-share, share - 1, T(0)})};
  }

private:
  /// (the body is to the left of the way from a to b)
  Side side(uint8_t a, uint8_t b) const {
    const V &from = corners_[a].between, &to = corners_[b].between;
    const V out = unit(-(to - from).perpendicular());
    return {out, Base::offset(out, from), {a, b}};
  }

  std::array<Side, Base::kMostCorners> sides_{};
  size_t sides_count_{0};
};

/// In space: a polyhedron, of triangles.
template <std::floating_point T>
class Polytope<Vector3d<T>> : public PolytopeCorners<Vector3d<T>, 32> {
  using V = Vector3d<T>;
  using Base = PolytopeCorners<V, 32>;
  using Base::corners_;

public:
  static constexpr size_t kMostSides = 2 * Base::kMostCorners - 4;

  /// Its corners are to the left round `out`, and beside[i] is the side over the edge from
  /// corners[i] to the next one.
  struct Side {
    V out{};
    T offset{0};
    std::array<uint8_t, 3> corners{};
    std::array<uint8_t, 3> beside{};
    bool gone{false};
  };

  /// Begin with a tetrahedron.
  void begin(const std::array<Corner<V>, 4> &all) {
    for (const auto &corner : all)
      Base::keep(corner);
    const V &o = all[0].between;
    const bool left = (all[1].between - o).cross(all[2].between - o).dot(all[3].between - o) < 0;
    const uint8_t b = left ? 1 : 2, c = left ? 2 : 1;
    // beside each of them are the three others
    sides_[0] = side({0, b, c}, {1, 2, 3});
    sides_[1] = side({b, 0, 3}, {0, 3, 2});
    sides_[2] = side({c, b, 3}, {0, 1, 3});
    sides_[3] = side({0, c, 3}, {0, 2, 1});
    sides_count_ = 4;
  }
  /// The side that is nearest to 0.
  size_t nearest() const {
    size_t least = 0;
    for (size_t i = 1; i < sides_count_; i++) {
      if (sides_[i].offset < sides_[least].offset)
        least = i;
    }
    return least;
  }
  const Side &operator[](size_t i) const { return sides_[i]; }
  size_t sides() const { return sides_count_; }
  void set_aside(size_t i) { sides_[i].offset = std::numeric_limits<T>::infinity(); }

  /// Grow to a corner that is outside of a side by more than `rounding`: every side that it is
  /// outside of goes, and new ones go from the rim of those to the corner. False if rounding made
  /// the rim anything but one loop.
  bool grow(size_t from, const Corner<V> &corner, const T &rounding) {
    const V &to = corner.between;
    rim_count_ = gone_count_ = 0;
    if (!open(from, to, rounding))
      return false;
    for (size_t i = 0; i < rim_count_; i++) {
      if (rim_[i].to != rim_[(i + 1) % rim_count_].from)
        return false;
    }
    if (rim_count_ < 3 || sides_count_ + rim_count_ > gone_count_ + kMostSides)
      return false;
    const uint8_t c = Base::keep(corner);
    // the places of those that went are taken first
    const auto place = [&](size_t i) {
      return i < gone_count_ ? gone_[i] : static_cast<uint8_t>(sides_count_ + i - gone_count_);
    };
    for (size_t i = 0; i < rim_count_; i++) {
      const Edge &edge = rim_[i];
      const uint8_t mine = place(i);
      sides_[mine] = side({edge.from, edge.to, c}, {edge.over, place((i + 1) % rim_count_),
                                                    place((i + rim_count_ - 1) % rim_count_)});
      Side &over = sides_[edge.over];
      over.beside[edge_from(over, edge.to)] = mine;
    }
    if (rim_count_ > gone_count_)
      sides_count_ += rim_count_ - gone_count_;
    for (size_t i = rim_count_; i < gone_count_; i++)
      set_aside(gone_[i]); // (only when rounding took a corner out)
    return true;
  }

  /// How far out the corners of a side are along a direction, at the least.
  T least_out(size_t i, const V &direction) const {
    const auto &[a, b, c] = sides_[i].corners;
    return std::min({direction.dot(corners_[a].between), direction.dot(corners_[b].between),
                     direction.dot(corners_[c].between)});
  }
  /// Where the way from 0 straight to a side gets to it.
  Foot<V> foot(size_t i) const {
    const Side &s = sides_[i];
    const auto &a = corners_[s.corners[0]], &b = corners_[s.corners[1]],
               &c = corners_[s.corners[2]];
    // what the triangles from there to its edges have of it
    const V at = s.out * s.offset;
    const V p = a.between - at, q = b.between - at, r = c.between - at;
    const T of_a = q.cross(r).dot(s.out), of_b = r.cross(p).dot(s.out),
            of_c = p.cross(q).dot(s.out), all = of_a + of_b + of_c;
    if (!(all > 0)) // it has no size
      return {a.on_a, std::numeric_limits<T>::infinity()};
    const T in_a = std::max(of_a, T(0)), in_b = std::max(of_b, T(0)), in_c = std::max(of_c, T(0));
    return {(a.on_a * in_a + b.on_a * in_b + c.on_a * in_c) * (1 / (in_a + in_b + in_c)),
            std::max({-of_a, -of_b, -of_c, T(0)}) / all};
  }

private:
  /// An edge that a side that stays has in common with one that goes.
  struct Edge {
    uint8_t from{0};
    uint8_t to{0};
    uint8_t over{0}; ///< the one that stays
  };

  Side side(const std::array<uint8_t, 3> &corners, const std::array<uint8_t, 3> &beside) const {
    const V &a = corners_[corners[0]].between, &b = corners_[corners[1]].between,
            &c = corners_[corners[2]].between;
    const V out = unit((b - a).cross(c - a));
    return {out, Base::offset(out, a), corners, beside, false};
  }
  static size_t edge_from(const Side &side, uint8_t corner) {
    return side.corners[0] == corner ? 0 : (side.corners[1] == corner ? 1 : 2);
  }

  /// Take out the sides that a point is outside of, from one to the next beside it, and go round
  /// their rim in order.
  bool open(size_t first, const V &to, const T &rounding) {
    struct Visit {
      uint8_t side{0};
      uint8_t edge{0}; ///< the next one to look over
      uint8_t left{0}; ///< how many there are still
    };
    std::array<Visit, kMostSides> visits;
    size_t depth = 0;
    const auto enter = [&](size_t side, size_t edge, uint8_t left) {
      sides_[side].gone = true;
      gone_[gone_count_++] = static_cast<uint8_t>(side);
      visits[depth++] = {static_cast<uint8_t>(side), static_cast<uint8_t>(edge), left};
    };
    enter(first, 0, 3);
    while (depth > 0) {
      Visit &visit = visits[depth - 1];
      if (visit.left == 0) {
        depth--;
        continue;
      }
      const Side &from = sides_[visit.side];
      const size_t edge = visit.edge;
      visit.edge = static_cast<uint8_t>((edge + 1) % 3);
      visit.left--;
      const uint8_t beside = from.beside[edge];
      const Side &over = sides_[beside];
      if (over.gone)
        continue;
      const uint8_t start = from.corners[edge], end = from.corners[(edge + 1) % 3];
      if (over.out.dot(to) - over.offset > rounding) {
        enter(beside, (edge_from(over, end) + 1) % 3, 2);
      } else {
        if (rim_count_ == rim_.size())
          return false;
        rim_[rim_count_++] = {start, end, beside};
      }
    }
    return true;
  }

  std::array<Side, kMostSides> sides_{};
  size_t sides_count_{0};
  std::array<Edge, Base::kMostCorners> rim_{};
  size_t rim_count_{0};
  std::array<uint8_t, kMostSides> gone_{};
  size_t gone_count_{0};
};
} // namespace detail
} // namespace collision
} // namespace espp
