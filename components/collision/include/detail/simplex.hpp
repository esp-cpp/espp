#pragma once

// The part of the shape between two others that is nearest to nothing: what the GJK
// algorithm of collision.hpp keeps from step to step. Not an interface of its own.

#include <algorithm>
#include <array>
#include <cmath>
#include <concepts>
#include <cstddef>
#include <limits>

#include "collision_shapes.hpp"

namespace espp {
namespace collision {
namespace detail {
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

/// Whether that made a direction: of zero, or of what is not finite, there is none.
template <Vector V> bool is_unit(const V &v) { return v.magnitude_squared() > ScalarOf<V>(0.5); }

/// A point of one shape's core and one of the other's, both in the first one's frame.
template <Vector V> struct Corner {
  V on_a{};
  V on_b{};
  V between{}; ///< from the one to the other
};

/// The points that corners make, and which one of them is nearest to 0: so how the two cores
/// are nearest to each other, as far as those corners tell.
template <Vector V> struct Simplex {
  using T = ScalarOf<V>;
  static constexpr size_t kDimensions = VectorTraits<V>::kDimensions;

  std::array<Corner<V>, kDimensions + 1> corners{};
  std::array<T, kDimensions + 1>
      shares{}; ///< of each corner in the nearest point; they add up to 1
  size_t count{0};
  V way{};            ///< the direction the nearest point is in, of any length
  T squared{0};       ///< and its distance from 0, squared
  bool around{false}; ///< whether 0 is well inside, so that the cores overlap

  /// Whether a corner is one of these already.
  bool has(const Corner<V> &corner) const {
    return std::any_of(corners.begin(), corners.begin() + count,
                       [&](const Corner<V> &c) { return c.between == corner.between; });
  }

  /// With one corner more, and without those that the nearest point does not need. Nearer than
  /// `rounding` to a side, 0 is on it and not inside.
  Simplex with(const Corner<V> &corner, const T &rounding) const {
    std::array<Corner<V>, kDimensions + 1> all = corners;
    all[count] = corner;
    const size_t last = count;
    Simplex best;
    best.squared = std::numeric_limits<T>::infinity();
    if (last == kDimensions && surrounded(all, rounding)) {
      best.corners = all;
      best.count = last + 1;
      best.squared = 0;
      best.around = true;
      return best;
    }
    // the new corner is a part of it: it is nearer to 0 than all there was
    best.look_at(all[last]);
    for (size_t i = 0; i < last; i++) {
      best.look_at(all[last], all[i]);
      if constexpr (kDimensions == 3) {
        for (size_t j = i + 1; j < last; j++)
          best.look_at(all[last], all[i], all[j]);
      }
    }
    return best;
  }

  /// The nearest point of the one core, and of the other.
  V on_a() const { return blend(&Corner<V>::on_a); }
  V on_b() const { return blend(&Corner<V>::on_b); }

private:
  V blend(V Corner<V>::*which) const {
    V point;
    for (size_t i = 0; i < count; i++)
      point += corners[i].*which * shares[i];
    return point;
  }

  /// Take a part of the simplex, if it is nearer than the last one. `direction` is the one that
  /// `point` is in, and more exact when that is near 0.
  template <typename... Corners>
  void take(const V &point, const V &direction, const std::array<T, sizeof...(Corners)> &share,
            const Corners &...of) {
    const T distance = point.magnitude_squared();
    if (!(distance < squared))
      return;
    squared = distance;
    way = direction;
    count = sizeof...(Corners);
    size_t i = 0;
    ((corners[i] = of, shares[i] = share[i], i++), ...);
  }

  void look_at(const Corner<V> &a) { take(a.between, a.between, {T(1)}, a); }

  /// The line between two corners, where 0 is beside it.
  void look_at(const Corner<V> &a, const Corner<V> &b) {
    const V along = b.between - a.between;
    const T length = along.magnitude_squared(), ahead = -a.between.dot(along);
    if (!(ahead > 0 && ahead < length))
      return;
    const T share = ahead / length;
    if constexpr (kDimensions == 2) {
      // along the line's normal, which does not round however near to 0 it is
      const V normal = along.perpendicular();
      const T off = normal.dot(a.between);
      take(normal * (off / length), off < 0 ? -normal : normal, {1 - share, share}, a, b);
    } else {
      // square to the line once more: what the first time leaves is rounding of its length,
      // which is a lot next to a point that is near 0
      V point = a.between + along * share;
      point -= along * (point.dot(along) / length);
      take(point, point, {1 - share, share}, a, b);
    }
  }

  /// The triangle between three corners, where 0 is over it or under it.
  void look_at(const Corner<V> &a, const Corner<V> &b,
               const Corner<V> &c) requires(kDimensions == 3) {
    const V ab = b.between - a.between, ac = c.between - a.between, normal = ab.cross(ac);
    const T area = normal.magnitude_squared();
    // (as good as a line: which way it faces is only rounding)
    if (!(area > kFlat * ab.magnitude_squared() * ac.magnitude_squared()))
      return;
    const T of_b = -a.between.cross(ac).dot(normal) / area,
            of_c = -ab.cross(a.between).dot(normal) / area, of_a = 1 - of_b - of_c;
    if (!(of_a > 0 && of_b > 0 && of_c > 0))
      return;
    const T off = normal.dot(a.between);
    take(normal * (off / area), off < 0 ? -normal : normal, {of_a, of_b, of_c}, a, b, c);
  }

  /// Whether 0 is inside all of the corners, further than `rounding` from every side.
  static bool surrounded(const std::array<Corner<V>, kDimensions + 1> &all, const T &rounding) {
    for (size_t i = 0; i <= kDimensions; i++) {
      // on the same side of each as the corner that is not on it
      const V &a = all[(i + 1) % (kDimensions + 1)].between,
              &b = all[(i + 2) % (kDimensions + 1)].between;
      V normal;
      if constexpr (kDimensions == 2)
        normal = (b - a).perpendicular();
      else
        normal = (b - a).cross(all[(i + 3) % 4].between - a);
      const T corner = normal.dot(all[i].between - a), zero = -normal.dot(a);
      if (!(corner > 0 ? zero > 0 : (corner < 0 && zero < 0)) ||
          zero * zero <= rounding * rounding * normal.magnitude_squared())
        return false;
    }
    return true;
  }

  /// A triangle's sine at a corner, squared, that is as good as none.
  static constexpr T kFlat =
      T(16) * std::numeric_limits<T>::epsilon() * std::numeric_limits<T>::epsilon();
};
} // namespace detail
} // namespace collision
} // namespace espp
