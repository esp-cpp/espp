#pragma once

// How far apart the cores of two convex shapes are. Not an interface of its own: see
// collision.hpp.

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>

#include "collision_shapes.hpp"
#include "collision_types.hpp"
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

/// A direction as a unit vector; zero stays zero. With one root and one division, where
/// normalized() is careful with what overflows.
template <Vector V> V unit(const V &v) {
  using T = ScalarOf<V>;
  const T squared = v.magnitude_squared();
  if (!(squared > std::numeric_limits<T>::min() * T(1e6) &&
        squared < std::numeric_limits<T>::max()))
    return v.normalized();
  return v * (1 / std::sqrt(squared));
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
 * own, and its point nearest to 0 is the shortest way there is. The points found so far are
 * corners of it, and the nearest point between those says which direction to try next.
 *
 * All of it is in the first shape's frame.
 */
template <Vector V, Shape<V> A, Shape<V> B> class Gjk {
public:
  using T = ScalarOf<V>;
  /// The most steps. Shapes with corners take 3 to 6, and seldom more than 10.
  static constexpr uint8_t kMostSteps = 32;

  Gjk(const A &a, const B &b, const Frame<V> &b_in_a)
      : a_(a)
      , b_(b)
      , b_in_a_(b_in_a) {}

  /// @param direction Where to begin: a unit vector.
  /// @param enough Further apart than this is not measured.
  /// @param tolerance How far off the distance may be.
  /// @param decide Whether to stop as well once they are nearer than `enough` for certain.
  Distance<V> operator()(V direction, T enough, T tolerance, bool decide) {
    Simplex<V> simplex;
    T nearest = kInfinity;
    while (best_.steps < kMostSteps) {
      const Corner<V> corner = look(direction);
      if (!finite_)
        return {.steps = best_.steps};
      if (best_.distance >= enough)
        return best_; // where a limit mostly ends, so nothing more is worked out before
      round_as(corner);
      if (nearest - best_.distance <= tolerance + rounding_)
        return measured(simplex);
      if (simplex.has(corner))
        break; // there is nothing nearer
      const Simplex<V> next = simplex.with(corner, rounding_);
      if (next.around)
        return overlap();
      // (nearly there a step still turns the direction, when what it gets nearer by is too
      // little to show)
      const T nearer = std::sqrt(next.squared);
      if (!(nearer <= nearest + rounding_))
        break;
      simplex = next;
      nearest = nearer;
      if (nearest <= rounding_)
        return touches(simplex) ? measured(simplex) : overlap();
      if (decide && nearest < enough)
        return best_;
      direction = unit(simplex.way);
    }
    return nearest - best_.distance <= tolerance + 4 * rounding_ ? measured(simplex) : best_;
  }

private:
  static constexpr T kInfinity = std::numeric_limits<T>::infinity();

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
    rounding_ = std::max(rounding_, T(8) * std::numeric_limits<T>::epsilon() *
                                        (largest(corner.on_a) + largest(corner.on_b)));
  }

  /// Whether the cores are no nearer than touching along a direction.
  bool touch_along(const V &direction) {
    look(direction);
    return finite_ && apart_ >= -rounding_;
  }

  /// Whether the cores only touch, where 0 is on the simplex: there is a plane (in the plane, a
  /// line) through 0 then with all of the ways from the one to the other on one side of it.
  bool touches(const Simplex<V> &simplex) {
    if (best_.distance >= -rounding_)
      return true; // the last direction was square to it
    if constexpr (VectorTraits<V>::kDimensions == 3) {
      // if 0 is on a line between two corners, which way that plane is turned about it is not
      // known. (A third corner may be there for rounding only)
      for (size_t i = 0; i < simplex.count; i++) {
        for (size_t j = i + 1; j < simplex.count; j++) {
          const V &from = simplex.corners[i].between, &to = simplex.corners[j].between;
          const V line = to - from;
          if (from.cross(to).magnitude_squared() <=
              4 * rounding_ * rounding_ * line.magnitude_squared())
            return touch_about(unit(line));
        }
      }
    }
    const V square = unit(simplex.way);
    return touch_along(square) || touch_along(-square);
  }

  /// Whether there is such a plane through a line. It is turned about that, from one point to
  /// the next that is behind it, until there is none; or until it turned by more than half,
  /// so that there are points all round the line.
  bool touch_about(const V &line) requires(VectorTraits<V>::kDimensions == 3) {
    // the next point, as it is seen along the line
    const auto beside = [&](const V &direction) {
      const V point = look(direction).between;
      return point - line * line.dot(point);
    };
    const V first = beside(square_to(line));
    V last = first;
    while (finite_ && apart_ < -rounding_ && best_.steps < kMostSteps) {
      if (line.dot(last.cross(first)) < -rounding_ * (largest(last) + largest(first)))
        return false;
      last = beside(unit(line.cross(last)));
    }
    return finite_ && apart_ >= -rounding_;
  }

  Distance<V> measured(const Simplex<V> &simplex) {
    if (!finite_)
      return {.steps = best_.steps};
    best_.known = Known::Exactly;
    best_.distance = std::max(best_.distance, T(0)); // two cores are not nearer than that
    best_.on_a = simplex.on_a();
    best_.on_b = simplex.on_b();
    return best_;
  }
  Distance<V> overlap() {
    best_.known = finite_ ? Known::Overlap : Known::Nothing;
    best_.distance = finite_ ? -kInfinity : std::numeric_limits<T>::quiet_NaN();
    return best_;
  }

  const A &a_;
  const B &b_;
  const Frame<V> &b_in_a_;
  Distance<V> best_{.known = Known::AtLeast, .distance = -kInfinity};
  T rounding_{0}; ///< how far off a distance can be for rounding
  T apart_{0};    ///< how far apart they are along the last direction
  bool finite_{true};
};

/// How far apart two cores are, in the first one's frame. `hint` is in the world, and zero
/// for none; the rest is as in Gjk.
template <Vector V, Shape<V> A, Shape<V> B>
Distance<V> between(const A &a, const Frame<V> &frame_a, const B &b, const Frame<V> &frame_b,
                    const V &hint, ScalarOf<V> enough, ScalarOf<V> tolerance, bool decide) {
  using T = ScalarOf<V>;
  V direction = frame_a.turn_to_body(hint);
  const Frame<V> b_in_a = frame_b.seen_from(frame_a);
  // one of ours has a length of 1, but for rounding. Any longer and it would tell too much
  if (!(std::abs(direction.magnitude_squared() - 1) <= 16 * std::numeric_limits<T>::epsilon())) {
    direction = unit(largest(direction) > 0 ? direction : b_in_a.origin);
    if (!(direction.magnitude_squared() > T(0.5)))
      direction = V::unit_x();
  }
  return Gjk<V, A, B>(a, b, b_in_a)(direction, enough, tolerance, decide);
}
} // namespace detail
} // namespace collision
} // namespace espp
