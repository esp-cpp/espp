#pragma once

// How far apart the cores of two convex shapes are, and how deep they are in each other. Not
// an interface of its own: see collision.hpp.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>

#include "collision_shapes.hpp"
#include "collision_types.hpp"
#include "detail/polytope.hpp"
#include "detail/simplex.hpp"

namespace espp {
namespace collision {
namespace detail {
/// The largest coordinate of a point, either way: what it rounds by.
template <Vector V> ScalarOf<V> largest(const V &p) {
  ScalarOf<V> most = 0;
  for (size_t i = 0; i < VectorTraits<V>::kDimensions; i++)
    most = std::max(most, std::abs(p[i]));
  return most;
}

/// A direction square to another one, a unit vector.
template <std::floating_point T> Vector3d<T> square_to(const Vector3d<T> &v) {
  const T x = std::abs(v.x()), y = std::abs(v.y()), z = std::abs(v.z());
  const Vector3d<T> least = x <= y && x <= z
                                ? Vector3d<T>::unit_x()
                                : (y <= z ? Vector3d<T>::unit_y() : Vector3d<T>::unit_z());
  return unit(v.cross(least));
}

/**
 * How far apart two cores are: the algorithm of Gilbert, Johnson and Keerthi.
 *
 * Along any direction, the furthest point of the one and the nearest of the other tell how far
 * apart they are at the least. That is what it returns, so an error anywhere else only costs
 * steps. All the ways from a point of the one to a point of the other make a shape of their
 * own (the Minkowski difference), and its point nearest to 0 is the shortest way there is. Its
 * furthest point in a direction is one of each shape's (their support points), so that is all that
 * is asked of them, and it is never worked out as a whole. The points found so far are
 * corners of it, and the nearest point between those says which direction to try next.
 *
 * So two things must not go wrong: every direction that is looked along is a unit vector, and
 * a distance is only rounded up to 0 when they were shown to touch.
 *
 * With `kDeep` it goes on when they overlap: the expanding polytope algorithm (EPA). 0 is inside
 * the shape of all those ways then, and the shortest move that takes the cores apart is the one
 * to the nearest point of its outside. A body inside of it, which starts with the corners that
 * were found, grows where it is nearest to 0 until it is no further out there. Along any direction
 * a move that takes them apart is at least as long as the shortest one, so it is the same as
 * before: what is not found out only makes the distance less.
 *
 * All of it is in the first shape's frame.
 */
template <Vector V, Shape<V> A, Shape<V> B, bool kDeep = false> class Gjk {
public:
  using T = ScalarOf<V>;
  /// The most steps. Boxes and the like take 3 to 6.
  static constexpr uint8_t kMostSteps = 32;
  /// The most of them to find out whether two only touch.
  static constexpr uint8_t kMostTurns = 6;
  /// The most of all of them when it looks for how deep they are in each other as well.
  static constexpr uint8_t kMostDeep = 96;

  Gjk(const A &a, const B &b, const Frame<V> &b_in_a)
      : a_(a)
      , b_(b)
      , b_in_a_(b_in_a) {}

  /// @param direction Where to begin: a unit vector.
  /// @param enough Further apart than this is not measured.
  /// @param tolerance How far off the distance may be.
  /// @param decide Whether to stop as well once they are nearer than `enough` for certain.
  Distance<V> operator()(V direction, const T &enough, const T &tolerance, bool decide) {
    Simplex<V> simplex;
    T nearest = kInfinity;
    while (best_.steps < kMostSteps) {
      const Corner<V> corner = look(direction);
      if (!finite_)
        return nothing();
      if (best_.distance >= enough) {
        if constexpr (kDeep)
          place(corner.on_a); // (their radii may be in each other)
        return best_;         // where a limit mostly ends, so nothing more is worked out before
      }
      round_as(corner);
      if (is_near(nearest, tolerance, rounding_))
        return measured(simplex);
      if (simplex.has(corner))
        break; // there is nothing nearer
      const Simplex<V> next = simplex.with(corner, rounding_);
      if (next.around) {
        if (best_.distance < -rounding_)
          return overlap(next, enough, tolerance);
        break; // they were shown not to: it is so thin that 0 only seems to be in it
      }
      // (nearly there a step still turns the direction, when what it gets nearer by is too
      // little to show)
      const T nearer = std::sqrt(next.squared);
      if (!(nearer <= nearest + rounding_))
        break;
      simplex = next;
      nearest = nearer;
      if (nearest <= rounding_)
        return at_zero(simplex, enough, tolerance);
      if (decide && nearest < enough)
        return best_;
      direction = unit(simplex.way);
      if (!is_unit(direction))
        break; // too large to be squared: no simplex came out, and what was shown is all there is
    }
    // it gets no nearer, so what is left is mostly rounding
    if (nearest <= 4 * rounding_)
      return at_zero(simplex, enough, tolerance);
    if (is_near(nearest, tolerance, 4 * rounding_))
      return measured(simplex);
    if constexpr (kDeep) {
      if (best_.distance < -rounding_)
        return deepen(simplex, enough, tolerance);
      place(simplex.on_a());
    }
    return best_;
  }

private:
  static constexpr T kInfinity = std::numeric_limits<T>::infinity();
  /// How far beside its point the way out may end, for what rounds by 1: 1/1000 of the cores' size
  /// and distance.
  static constexpr T kBeside = T(1e-3) / (8 * std::numeric_limits<T>::epsilon());
  /// How many corners a body has at the least: a triangle, or a tetrahedron.
  static constexpr size_t kSides = VectorTraits<V>::kDimensions + 1;

  /// The furthest point of the one core in a direction, and the nearest of the other: they are
  /// as far apart along it as those are.
  Corner<V> look(const V &direction) {
    best_.steps++;
    Corner<V> corner;
    corner.on_a = a_.support(direction);
    corner.on_b = b_in_a_.to_world(b_.support(b_in_a_.turn_to_body(-direction)));
    corner.between = corner.on_b - corner.on_a;
    apart_ = direction.dot(corner.between);
    finite_ = finite_ && std::isfinite(apart_);
    if (apart_ > best_.distance) {
      best_.distance = apart_;
      best_.normal = direction;
    }
    return corner;
  }
  /// Allow for the rounding of a corner as well.
  void round_as(const Corner<V> &corner) {
    constexpr T kOf = 8 * std::numeric_limits<T>::epsilon();
    rounding_ = std::max(rounding_, kOf * largest(corner.on_a) + kOf * largest(corner.on_b));
  }
  /// Whether the distance is known well enough: it is between the best that was shown and the
  /// nearest that was found. While the best is less than 0 they may overlap, by as much as that,
  /// and no tolerance makes them touch.
  bool is_near(const T &nearest, const T &tolerance, const T &rounding) const {
    const T off = nearest - best_.distance;
    return off < kInfinity && off <= rounding + (best_.distance < -rounding_ ? T(0) : tolerance);
  }

  /// What there is to say when 0 is on the simplex: the cores touch, or they overlap. They touch
  /// if there is a plane (in the plane, a line) through 0 with all of the ways from the one to
  /// the other on one side of it.
  Distance<V> at_zero(const Simplex<V> &simplex, const T &enough, const T &tolerance) {
    // (when they were seen to be no nearer already, the last direction was square to it)
    const bool touch = best_.distance >= -rounding_ || touches(simplex);
    if (!finite_)
      return nothing();
    if (touch)
      return measured(simplex);
    if (kDeep || best_.steps < kMostSteps)
      return overlap(simplex, enough, tolerance);
    return best_;
  }
  bool touches(const Simplex<V> &simplex) {
    const V square = unit(simplex.way);
    if constexpr (VectorTraits<V>::kDimensions == 3) {
      // if 0 is on a line between two corners, which way that plane is turned about it is not
      // known. (A third corner may be there for rounding only)
      V longest;
      for (size_t i = 0; i < simplex.count; i++) {
        for (size_t j = i + 1; j < simplex.count; j++) {
          const V &from = simplex.corners[i].between, &to = simplex.corners[j].between;
          const V line = to - from;
          const T length = line.magnitude_squared();
          if (from.cross(to).magnitude_squared() <= 4 * rounding_ * rounding_ * length)
            return touch_about(unit(line));
          if (length > longest.magnitude_squared())
            longest = line;
        }
      }
      // and if it is a thin triangle that is not known well either
      return touch_along(square) || touch_along(-square) || touch_about(unit(longest));
    } else {
      return touch_along(square) || touch_along(-square);
    }
  }

  /// Whether the cores are no nearer than touching along a direction.
  bool touch_along(const V &direction) {
    if (!is_unit(direction) || best_.steps >= kMostSteps)
      return false;
    look(direction);
    return finite_ && apart_ >= -rounding_;
  }

  /// Whether there is such a plane through a line. It is turned about that, from one point to
  /// the next that is behind it, until there is none; or a few times, as there are points all
  /// round the line then, or it turns by less and less where a round shape is hardly behind it.
  bool touch_about(const V &line) requires(VectorTraits<V>::kDimensions == 3) {
    V direction = square_to(line);
    for (uint8_t turns = 0; turns < kMostTurns; turns++) {
      if (!is_unit(direction) || best_.steps >= kMostSteps)
        return false;
      const V behind = look(direction).between;
      if (!finite_ || apart_ >= -rounding_)
        return finite_;
      direction = unit(line.cross(behind));
    }
    return false;
  }

  /// How far off a distance along a direction can be for rounding. That is less than rounding_
  /// where the first shape is large but not along it: what stands on a floor.
  T rounds_along(const V &direction) const {
    constexpr T kOf = 8 * std::numeric_limits<T>::epsilon();
    const V on_a = a_.support(direction), on_b = b_.support(b_in_a_.turn_to_body(-direction));
    T most = kOf * largest(on_b);
    for (size_t i = 0; i < VectorTraits<V>::kDimensions; i++)
      most += kOf * std::abs(direction[i]) * (std::abs(on_a[i]) + std::abs(b_in_a_.origin[i]));
    return most;
  }

  Distance<V> nothing() const { return {.steps = best_.steps}; }
  Distance<V> measured(const Simplex<V> &simplex) {
    if (best_.distance < 0) {
      // 0 if that is only rounding, and else they may be a little into each other
      if (best_.distance >= -rounds_along(best_.normal))
        best_.distance = 0;
      else if constexpr (!kDeep)
        return best_;
    }
    best_.known = Known::Exactly;
    best_.on_a = simplex.on_a();
    best_.on_b = simplex.on_b();
    return best_;
  }
  Distance<V> overlap(const Simplex<V> &simplex, const T &enough, const T &tolerance) {
    if constexpr (kDeep) {
      return deepen(simplex, enough, tolerance);
    } else {
      best_.known = Known::Overlap;
      best_.distance = -kInfinity;
      return best_;
    }
  }

  /// Where they are nearest, or in each other: that far from a point of the first one.
  void place(const V &on_a) {
    best_.on_a = on_a;
    best_.on_b = on_a + best_.normal * best_.distance;
  }

  /// How deep the cores are in each other, beginning with what was found of their ways.
  Distance<V> deepen(const Simplex<V> &simplex, const T &enough,
                     const T &tolerance) requires(kDeep) {
    std::array<Corner<V>, kSides> first;
    Polytope<V> body;
    if (!enclose(simplex, first)) {
      place(simplex.on_a());
      return finite_ ? best_ : nothing(); // (as good as flat: they are hardly in each other)
    }
    body.begin(first);
    while (best_.steps < kMostDeep) {
      const size_t at = body.nearest();
      const V out = body[at].out;
      const T offset = body[at].offset;
      if (!(offset < kInfinity))
        break;
      const Corner<V> corner = look(-out);
      if (!finite_)
        return nothing();
      if (best_.distance >= enough)
        break;
      round_as(corner);
      if (-apart_ - offset <= tolerance + 4 * rounding_) {
        // no further out than this side: it is where they come apart
        if (apart_ >= best_.distance - (tolerance + 4 * rounding_)) {
          best_.distance = apart_;
          best_.normal = -out;
          best_.known = Known::Exactly;
        }
        break;
      }
      if (body.has(corner.between))
        body.set_aside(at); // (a side so thin that which way it faces is only rounding)
      else if (body.is_full() || !body.grow(at, corner, rounding_))
        break;
    }
    // where they are in each other. When the way out does not end on the body, 0 was beside the
    // side that was the nearest one: then they are that deep or less, or not in each other at all
    const Foot<V> foot = body.foot(-best_.normal, -best_.distance, tolerance + 8 * rounding_);
    place(foot.beside < kInfinity ? foot.on_a : a_.support(best_.normal));
    if (!(foot.beside <= kBeside * rounding_))
      best_.known = Known::AtLeast;
    return best_;
  }

  /// Corners that are not all in one plane (in the plane, on one line), beginning with those of
  /// a simplex. False if there are none, or if 0 is as good as at a corner.
  bool enclose(const Simplex<V> &simplex, std::array<Corner<V>, kSides> &all) requires(kDeep) {
    size_t count = simplex.count;
    if (count < 2)
      return false;
    std::copy_n(simplex.corners.begin(), count, all.begin());
    const auto way = [&](size_t i) { return all[i].between - all[0].between; };
    // one more that is off what there is, on either side of it
    const auto add = [&](V square) {
      for (int side = 0; side < 2 && is_unit(square); side++) {
        const Corner<V> corner = look(square);
        round_as(corner);
        if (!finite_)
          return false;
        if (std::abs(square.dot(corner.between - all[0].between)) > 4 * rounding_) {
          all[count++] = corner;
          return true;
        }
        square = -square;
      }
      return false;
    };
    if constexpr (kSides == 3)
      return count == 3 || add(unit(way(1).perpendicular()));
    else
      return (count > 2 || add(square_to(way(1)))) &&
             (count > 3 || add(unit(way(1).cross(way(2)))));
  }

  const A &a_;
  const B &b_;
  const Frame<V> &b_in_a_;
  Distance<V> best_{.known = Known::AtLeast, .distance = -kInfinity};
  T rounding_{0}; ///< how far off a distance can be for rounding
  T apart_{0};    ///< how far apart they are along the last direction
  bool finite_{true};
};

/// How far off a frame may be from one that only turns things, which keep their size and shape
/// then: what it rounds by, and no more than 0.4 mm on a part that reaches out 2 m.
template <std::floating_point T> constexpr T kBent = T(1e-4);
/// Whether a frame is one, so its axes are unit vectors that are square to each other and the right
/// way round. (Not so are zeros, what is not a number, and what was typed off or left out.)
template <std::floating_point T> bool only_turns(const Frame<Vector2d<T>> &frame) {
  return std::abs(frame.along.magnitude_squared() - 1) <= kBent<T>;
}
template <std::floating_point T> bool only_turns(const Frame<Vector3d<T>> &frame) {
  const auto &[x, y, z] = frame.axes;
  return std::abs(x.magnitude_squared() - 1) <= kBent<T> &&
         std::abs(y.magnitude_squared() - 1) <= kBent<T> && std::abs(x.dot(y)) <= kBent<T> &&
         (x.cross(y) - z).magnitude_squared() <= kBent<T> * kBent<T>;
}

/// How far apart two cores are, in the first one's frame. `hint` is in the world, and zero
/// for none; the rest is as in Gjk.
template <bool kDeep = false, Vector V, Shape<V> A, Shape<V> B>
Distance<V> between(const A &a, const Frame<V> &frame_a, const B &b, const Frame<V> &frame_b,
                    const V &hint, const ScalarOf<V> &enough, const ScalarOf<V> &tolerance,
                    bool decide) {
  using T = ScalarOf<V>;
  V direction = frame_a.turn_to_body(hint);
  const Frame<V> b_in_a = frame_b.seen_from(frame_a);
  if (!only_turns(frame_a) || !only_turns(frame_b)) // (b_in_a can hide what is wrong with both)
    return {};
  // one of ours has a length of 1, but for rounding. Any longer and it would tell too much
  if (!(std::abs(direction.magnitude_squared() - 1) <= 16 * std::numeric_limits<T>::epsilon())) {
    direction = unit(largest(direction) > 0 ? direction : b_in_a.origin);
    if (!is_unit(direction))
      direction = V::unit_x();
  }
  return Gjk<V, A, B, kDeep>(a, b, b_in_a)(direction, enough, tolerance, decide);
}
} // namespace detail
} // namespace collision
} // namespace espp
