#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>

#include "collision.hpp"

namespace espp {
namespace collision {
/// @brief A place where two shapes touch.
template <Vector V> struct Contact {
  V position{}; ///< in the world, half way between the two surfaces
  /// How far they are apart there, along Contacts::normal. Less than 0: that deep in each other.
  ScalarOf<V> distance{0};
};

/// @brief Where two shapes touch: a crate that lies on a floor does so at its four corners.
template <Vector V> struct Contacts {
  /// The most there can be: two in the plane, four in space.
  static constexpr size_t kMost = detail::VectorTraits<V>::kDimensions == 3 ? 4 : 2;

  Known known{Known::Nothing};              ///< what is known of them, as for a Distance
  V normal{};                               ///< from the first to the second, a unit vector
  size_t count{0};                          ///< how many places there are
  std::array<Contact<V>, kMost> contacts{}; ///< the first `count` of them

  /// @brief The first of them, to go through them all.
  const Contact<V> *begin() const { return contacts.data(); }
  /// @brief Beyond the last of them.
  const Contact<V> *end() const { return contacts.data() + count; }
};

namespace detail {
/// A point as it is seen along the normal: beside a middle, and how far along.
template <std::floating_point T> struct Beside {
  T u{0}, v{0}, along{0};
  T apart{0}; ///< and how far it is from there to the other shape's core
};
/// A few of them, in order round what they enclose.
template <std::floating_point T, size_t kMost> struct Patch {
  std::array<Beside<T>, kMost> points{};
  size_t count{0};
  void add(const Beside<T> &point) {
    if (count < kMost)
      points[count++] = point;
  }
  /// The next one round.
  const Beside<T> &after(size_t i) const { return points[i + 1 < count ? i + 1 : 0]; }
};

/// How much a direction is tilted to find what a shape has to the sides: about 2 degrees. Things
/// that are turned more than that against each other touch along an edge, or at a corner.
template <std::floating_point T> constexpr T kTilt = T(0.04);

/// Where two flat pieces of a surface are on each other, seen along the normal.
template <Vector V> class Touching {
public:
  using T = ScalarOf<V>;
  static constexpr bool kInSpace = VectorTraits<V>::kDimensions == 3;
  /// How many ways to tilt: enough to come by each corner of a side of a box, however it is turned.
  static constexpr size_t kWays = kInSpace ? 8 : 2;
  using Face = Patch<T, kWays>;
  using Common = Patch<T, 2 * kWays>;

  /// @param normal From the first to the second.
  /// @param middle A point where they touch.
  Touching(const V &normal, const V &middle)
      : normal_(normal)
      , middle_(middle) {
    if constexpr (kInSpace) {
      u_ = square_to(normal);
      v_ = normal.cross(u_);
    } else {
      u_ = normal.perpendicular();
    }
  }

  /// The part of a shape's core that is furthest along `side` times the normal: a corner, the ends
  /// of an edge, or the corners of a side.
  template <Shape<V> S> Face face(const S &shape, const Frame<V> &frame, const T &side) const {
    Face found;
    T most = 0;
    for (size_t i = 0; i < kWays; i++) {
      const V at = frame.to_world(
          shape.support(frame.turn_to_body(unit(normal_ * side + tilts(i) * kTilt<T>))));
      const V from = at - middle_;
      const Beside<T> point{u_.dot(from), beside(from), normal_.dot(from)};
      most = std::max({most, std::abs(point.u), std::abs(point.v)});
      // the same as the one before, or the first one again, is none more
      const T same = 64 * std::numeric_limits<T>::epsilon() * (most + largest(at));
      const auto is = [&](const Beside<T> &other) {
        return std::abs(point.u - other.u) <= same && std::abs(point.v - other.v) <= same;
      };
      if (found.count > 0 && (is(found.points[found.count - 1]) || is(found.points[0])))
        continue;
      found.add(point);
    }
    return found;
  }

  /// Where both are: points of a's, each with how far b's is from there.
  Common common(const Face &a, const Face &b) const {
    Common found;
    if (a.count < 2 || b.count < 2)
      return found;
    if (a.count > 2) {
      if (b.count > 2)
        found = inside(b, a);
      else
        found = part_inside(b, a);
      const Plane plane = plane_of(a);
      std::for_each(found.points.begin(), found.points.begin() + found.count, [&](Beside<T> &p) {
        const T on_b = p.along;
        p.along = plane(p);
        p.apart = on_b - p.along;
      });
    } else if (b.count > 2) {
      found = part_inside(a, b);
      const Plane plane = plane_of(b);
      std::for_each(found.points.begin(), found.points.begin() + found.count,
                    [&](Beside<T> &p) { p.apart = plane(p) - p.along; });
    } else {
      found = along_each_other(a, b);
    }
    return found;
  }

  /// A place in the world.
  V place(const Beside<T> &point, const T &along) const {
    V at = middle_ + u_ * point.u + normal_ * along;
    if constexpr (kInSpace)
      at = at + v_ * point.v;
    return at;
  }

private:
  struct Plane {
    Beside<T> at{};
    T u{0}, v{0};
    T operator()(const Beside<T> &p) const {
      return at.along + (p.u - at.u) * u + (p.v - at.v) * v;
    }
  };

  /// To the sides, one after another round the normal.
  V tilts(size_t i) const {
    if constexpr (kInSpace) {
      constexpr T kHalf = T(0.70710678118654752);
      constexpr std::array<T, kWays> kAlongU{1, kHalf, 0, -kHalf, -1, -kHalf, 0, kHalf};
      return u_ * kAlongU[i] + v_ * kAlongU[(i + 6) % kWays];
    } else {
      return u_ * (i == 0 ? T(1) : T(-1));
    }
  }
  T beside(const V &from) const {
    if constexpr (kInSpace)
      return v_.dot(from);
    else
      return 0;
  }
  static T cross(const Beside<T> &from, const Beside<T> &to, const Beside<T> &p) {
    return (to.u - from.u) * (p.v - from.v) - (to.v - from.v) * (p.u - from.u);
  }
  static Beside<T> between(const Beside<T> &from, const Beside<T> &to, const T &share) {
    return {from.u + (to.u - from.u) * share, from.v + (to.v - from.v) * share,
            from.along + (to.along - from.along) * share};
  }
  /// How far along the points of a side are.
  static Plane plane_of(const Face &face) {
    // (the normal of it all, twice its area long, so that one point that is a little off hardly
    // counts)
    T u = 0, v = 0, along = 0;
    for (size_t i = 0; i < face.count; i++) {
      const Beside<T> &p = face.points[i], &q = face.after(i);
      u += (p.v - q.v) * (p.along + q.along);
      v += (p.along - q.along) * (p.u + q.u);
      along += (p.u - q.u) * (p.v + q.v);
    }
    Plane plane{.at = {}};
    for (size_t i = 0; i < face.count; i++) {
      plane.at.u += face.points[i].u / static_cast<T>(face.count);
      plane.at.v += face.points[i].v / static_cast<T>(face.count);
      plane.at.along += face.points[i].along / static_cast<T>(face.count);
    }
    // (it is hardly tilted; one that seems to be is too thin to tell)
    if (std::abs(along) > 0 && std::abs(u) < std::abs(along) && std::abs(v) < std::abs(along)) {
      plane.u = -u / along;
      plane.v = -v / along;
    }
    return plane;
  }
  /// The part of one side that is over another one.
  static Common inside(const Face &face, const Face &of) {
    Common left;
    for (size_t i = 0; i < face.count; i++)
      left.add(face.points[i]);
    for (size_t side = 0; side < of.count && left.count > 0; side++) {
      const Beside<T> &from = of.points[side], &to = of.after(side);
      Common kept;
      for (size_t i = 0; i < left.count; i++) {
        const Beside<T> &p = left.points[i], &q = left.after(i);
        const T at_p = cross(from, to, p), at_q = cross(from, to, q);
        if (at_p >= 0)
          kept.add(p);
        if ((at_p >= 0) != (at_q >= 0))
          kept.add(between(p, q, at_p / (at_p - at_q)));
      }
      left = kept;
    }
    return left;
  }
  /// The part of an edge that is over a side.
  static Common part_inside(const Face &edge, const Face &of) {
    T begin = 0, end = 1;
    for (size_t side = 0; side < of.count; side++) {
      const T at_p = cross(of.points[side], of.after(side), edge.points[0]);
      const T at_q = cross(of.points[side], of.after(side), edge.points[1]);
      if (at_p < 0 && at_q < 0)
        return {};
      if (at_p < 0)
        begin = std::max(begin, at_p / (at_p - at_q));
      else if (at_q < 0)
        end = std::min(end, at_p / (at_p - at_q));
    }
    return part(edge, begin, end);
  }
  static Common part(const Face &edge, const T &begin, const T &end) {
    Common found;
    if (begin <= end) {
      found.add(between(edge.points[0], edge.points[1], begin));
      if (begin < end)
        found.add(between(edge.points[0], edge.points[1], end));
    }
    return found;
  }
  /// Where two edges are beside each other: nowhere, if they cross.
  static Common along_each_other(const Face &a, const Face &b) {
    const Beside<T> &p = a.points[0], &q = a.points[1];
    const T u = q.u - p.u, v = q.v - p.v, length2 = u * u + v * v;
    const T bu = b.points[1].u - b.points[0].u, bv = b.points[1].v - b.points[0].v;
    if (!(length2 > 0) ||
        std::abs(u * bv - v * bu) > T(0.1) * std::sqrt(length2 * (bu * bu + bv * bv)))
      return {};
    const auto share = [&](const Beside<T> &of) {
      return ((of.u - p.u) * u + (of.v - p.v) * v) / length2;
    };
    const T from = share(b.points[0]), to = share(b.points[1]);
    if (!(from != to))
      return {};
    Common found = part(a, std::max(T(0), std::min(from, to)), std::min(T(1), std::max(from, to)));
    std::for_each(found.points.begin(), found.points.begin() + found.count, [&](Beside<T> &at) {
      at.apart =
          between(b.points[0], b.points[1], (share(at) - from) / (to - from)).along - at.along;
    });
    return found;
  }

  V normal_, middle_;
  V u_{}, v_{};
};

/// The few of many places that hold a thing as well as all of them: the deepest one, and those that
/// are the furthest from it, to every side. Nearer than `same` to each other they are one.
template <std::floating_point T, size_t kMany, size_t kFew>
Patch<T, kFew> few_of(const Patch<T, kMany> &all, const T &same) {
  Patch<T, kFew> few;
  const auto best = [&](T most, const auto &worth) {
    const Beside<T> *found = nullptr;
    for (size_t i = 0; i < all.count; i++) {
      const T value = worth(all.points[i]);
      if (value > most) {
        most = value;
        found = &all.points[i];
      }
    }
    return found;
  };
  if (all.count == 0)
    return few;
  const Beside<T> *deepest =
      std::min_element(all.points.begin(), all.points.begin() + all.count,
                       [](const auto &a, const auto &b) { return a.apart < b.apart; });
  few.add(*deepest);
  const auto away = [&](const Beside<T> &p) {
    return (p.u - deepest->u) * (p.u - deepest->u) + (p.v - deepest->v) * (p.v - deepest->v);
  };
  const auto *second = best(same * same, away);
  if (second == nullptr)
    return few;
  few.add(*second);
  if constexpr (kFew > 2) {
    const auto off = [](const Beside<T> &from, const Beside<T> &to, const Beside<T> &p) {
      return (to.u - from.u) * (p.v - from.v) - (to.v - from.v) * (p.u - from.u);
    };
    // the third makes the largest triangle with them, and the fourth adds the most to it (more than
    // 1/100 of how far those two are apart to the side)
    const T least = std::max(away(*second) / 100, same * std::sqrt(away(*second)));
    const auto *third =
        best(least, [&](const Beside<T> &p) { return std::abs(off(*deepest, *second, p)); });
    if (third == nullptr)
      return few;
    few.add(*third);
    const T side = off(*deepest, *second, *third) > 0 ? T(1) : T(-1);
    const auto *fourth = best(least, [&](const Beside<T> &p) {
      return -std::min({side * off(*deepest, *second, p), side * off(*second, *third, p),
                        side * off(*third, *deepest, p)});
    });
    if (fourth != nullptr)
      few.add(*fourth);
  }
  return few;
}
} // namespace detail

/**
 * @brief Where two convex shapes touch, or are in each other: more than one place, where a side
 *        lies on a side.
 *
 * signed_distance() finds the one place that is the deepest. A crate on a floor that is held only
 * there tips over to the next corner, and on to the next. With all of its corners at once it lies
 * still. This is for that: for a game or a simulation, which pushes things apart. For a limit ask
 * are_apart().
 *
 * It goes on from signed_distance(). It tilts the normal by 2 degrees to each side, looks for what
 * each shape has there, and then for where the two are over each other. So it asks a shape for
 * nothing more than that does, and works for shapes of your own as well. Things that are turned
 * against each other by more than that touch at an edge or a corner: in one or two places.
 *
 * It does not allocate. It takes about 2 or 3 times as long as signed_distance(), and as much
 * stack.
 *
 * \section contacts_ex1 A crate on a floor
 * \snippet collision_example.cpp collision contacts example
 *
 * @param a One shape.
 * @param frame_a Where its body is.
 * @param b The other shape. It need not be of the same type.
 * @param frame_b Where that one's body is.
 * @param within How near to each other they touch already, >= 0. A little more than 0 keeps
 *        things that rest on each other from doing so by turns.
 * @param hint The direction to try first; it is set to the one found.
 * @return The places, the deepest one first. None if they are further apart, or nothing is known.
 */
template <Vector V, Shape<V> A, Shape<V> B>
[[nodiscard]] Contacts<V> contacts(const A &a, const Frame<V> &frame_a, const B &b,
                                   const Frame<V> &frame_b, ScalarOf<V> within, Hint<V> &hint) {
  using T = ScalarOf<V>;
  // (a little further, so that what is exactly that far is found)
  const Distance<V> nearest = signed_distance(
      a, frame_a, b, frame_b, {.enough = within + std::numeric_limits<T>::min()}, hint);
  Contacts<V> found{.known = nearest.known, .normal = nearest.normal};
  if (nearest.known == Known::Nothing || !(nearest.distance <= within))
    return found;
  const V middle = (nearest.on_a + nearest.on_b) / T(2);
  const detail::Touching<V> touching(nearest.normal, middle);
  const auto on_a = touching.face(a, frame_a, T(1)), on_b = touching.face(b, frame_b, T(-1));
  auto common = touching.common(on_a, on_b);
  const T radii = a.radius + b.radius;
  decltype(common) near_enough;
  for (size_t i = 0; i < common.count; i++) {
    detail::Beside<T> &point = common.points[i];
    point.apart -= radii;
    if (point.apart <= within)
      near_enough.add(point);
  }
  const T same = std::max(T(1e-6), 256 * std::numeric_limits<T>::epsilon()) *
                 (detail::largest(middle) + detail::largest(middle - frame_a.origin));
  const auto few =
      detail::few_of<T, 2 * detail::Touching<V>::kWays, Contacts<V>::kMost>(near_enough, same);
  for (size_t i = 0; i < few.count; i++) {
    const detail::Beside<T> &point = few.points[i];
    const T half_way = point.along + a.radius + point.apart / 2;
    found.contacts[found.count++] = {touching.place(point, half_way), point.apart};
  }
  if (found.count == 0) // they touch at a corner, or where two edges cross
    found.contacts[found.count++] = {middle, nearest.distance};
  return found;
}

/// @brief contacts() with no hint: for two shapes that are asked about once.
/// @param a One shape.
/// @param frame_a Where its body is.
/// @param b The other shape.
/// @param frame_b Where that one's body is.
/// @param within How near to each other they touch already, >= 0.
/// @return The places, the deepest one first.
template <Vector V, Shape<V> A, Shape<V> B>
[[nodiscard]] Contacts<V> contacts(const A &a, const Frame<V> &frame_a, const B &b,
                                   const Frame<V> &frame_b, ScalarOf<V> within = 0) {
  Hint<V> none;
  return contacts(a, frame_a, b, frame_b, within, none);
}
} // namespace collision
} // namespace espp
