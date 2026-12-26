#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <concepts>
#include <cstddef>
#include <limits>
#include <span>
#include <type_traits>
#include <vector>

#include "pose2d.hpp"
#include "quaternion.hpp"
#include "vector2d.hpp"
#include "vector3d.hpp"

namespace espp {
/// Convex shapes, in the plane and in space, and how far apart they are.
namespace collision {
namespace detail {
template <typename V> struct VectorTraits {};
template <std::floating_point T> struct VectorTraits<Vector2d<T>> {
  using Scalar = T;
  static constexpr size_t kDimensions = 2;
};
template <std::floating_point T> struct VectorTraits<Vector3d<T>> {
  using Scalar = T;
  static constexpr size_t kDimensions = 3;
};
/// What stands for a point that is not known: nothing is said of a shape with one.
template <typename V> constexpr V not_a_place() {
  V nowhere{};
  for (size_t i = 0; i < VectorTraits<V>::kDimensions; i++)
    nowhere[i] = std::numeric_limits<typename VectorTraits<V>::Scalar>::quiet_NaN();
  return nowhere;
}
} // namespace detail

/// @brief A point or a direction: Vector2d or Vector3d, of float or double.
template <typename V>
concept Vector = requires {
  typename detail::VectorTraits<V>::Scalar;
};
/// @brief The floating point type of a vector.
template <Vector V> using ScalarOf = typename detail::VectorTraits<V>::Scalar;

/// @brief Where a body is, and which way it is turned: Frame<Vector2d<T>> in the plane and
///        Frame<Vector3d<T>> in space. Shapes are given in their body's frame, so that they
///        stay as they are while it moves.
template <Vector V> struct Frame;

/// @brief Where a body is in the plane.
template <std::floating_point T> struct Frame<Vector2d<T>> {
  Vector2d<T> origin{}; ///< its origin
  /// Its x axis, a unit vector (y is a quarter turn on). With a longer or shorter one nothing is
  /// said of what is there.
  Vector2d<T> along{Vector2d<T>::unit_x()};

  /// @brief The frame at a pose.
  /// @param pose Where the body is.
  /// @return The frame; it saves working out the sine and the cosine for every point.
  static Frame from(const BasicPose2d<T> &pose) {
    return {.origin = pose.translation(),
            .along = Vector2d<T>(std::cos(pose.yaw), std::sin(pose.yaw))};
  }
  /// @brief A direction of the body, in the world.
  Vector2d<T> turn_to_world(const Vector2d<T> &v) const {
    return along * v.x() + along.perpendicular() * v.y();
  }
  /// @brief A direction in the world, in the body's frame.
  Vector2d<T> turn_to_body(const Vector2d<T> &v) const {
    return Vector2d<T>(along.dot(v), along.cross(v));
  }
  /// @brief A point of the body, in the world.
  Vector2d<T> to_world(const Vector2d<T> &p) const { return origin + turn_to_world(p); }
  /// @brief A point in the world, in the body's frame.
  Vector2d<T> to_body(const Vector2d<T> &p) const { return turn_to_body(p - origin); }
  /// @brief This frame, as it is seen from another one.
  Frame seen_from(const Frame &other) const {
    return {.origin = other.to_body(origin), .along = other.turn_to_body(along)};
  }
  /// @brief A frame given in this one's, in the world: a body that is fixed to another. It rounds
  ///        a little each time, so make frames from poses again now and then: composed, or
  ///        seen from others, dozens of times on end in float one may no longer be a turn alone,
  ///        and nothing is said of what is there.
  Frame compose(const Frame &inner) const {
    return {.origin = to_world(inner.origin), .along = turn_to_world(inner.along)};
  }
};

/// @brief Where a body is in space.
template <std::floating_point T> struct Frame<Vector3d<T>> {
  Vector3d<T> origin{}; ///< its origin
  /// Its x, y and z axes: unit vectors, square to each other, right-handed. With ones that are
  /// not nothing is said of what is there.
  std::array<Vector3d<T>, 3> axes{Vector3d<T>::unit_x(), Vector3d<T>::unit_y(),
                                  Vector3d<T>::unit_z()};

  /// @brief The frame at a place, turned.
  /// @param position Where the body's origin is.
  /// @param rotation The turn from the body's frame to the world's. One that is not quite a unit
  ///        quaternion is made one. One that is not nearly one, such as all zeros or not a number,
  ///        is not a turn that is known: its axes are not a number, so that nothing is said of what
  ///        is there.
  /// @return The frame; to turn a point takes it about half of what the quaternion does.
  static Frame from(const Vector3d<T> &position, const Quaternion<T> &rotation) {
    const T w = rotation.w(), x = rotation.x(), y = rotation.y(), z = rotation.z(),
            squared = w * w + x * x + y * y + z * z;
    if (!(squared > T(0.81) && squared < T(1.21))) {
      constexpr Vector3d<T> lost = detail::not_a_place<Vector3d<T>>();
      return {.origin = position, .axes = {lost, lost, lost}};
    }
    const Quaternion<T> turn = rotation.normalized();
    return {.origin = position,
            .axes = {turn.rotate(Vector3d<T>::unit_x()), turn.rotate(Vector3d<T>::unit_y()),
                     turn.rotate(Vector3d<T>::unit_z())}};
  }
  /// @brief A direction of the body, in the world.
  Vector3d<T> turn_to_world(const Vector3d<T> &v) const {
    return axes[0] * v.x() + axes[1] * v.y() + axes[2] * v.z();
  }
  /// @brief A direction in the world, in the body's frame.
  Vector3d<T> turn_to_body(const Vector3d<T> &v) const {
    return Vector3d<T>(axes[0].dot(v), axes[1].dot(v), axes[2].dot(v));
  }
  /// @brief A point of the body, in the world.
  Vector3d<T> to_world(const Vector3d<T> &p) const { return origin + turn_to_world(p); }
  /// @brief A point in the world, in the body's frame.
  Vector3d<T> to_body(const Vector3d<T> &p) const { return turn_to_body(p - origin); }
  /// @brief This frame, as it is seen from another one.
  Frame seen_from(const Frame &other) const {
    return {.origin = other.to_body(origin),
            .axes = {other.turn_to_body(axes[0]), other.turn_to_body(axes[1]),
                     other.turn_to_body(axes[2])}};
  }
  /// @brief A frame given in this one's, in the world: a body that is fixed to another. It rounds
  ///        a little each time, so make frames from poses again now and then: composed, or
  ///        seen from others, dozens of times on end in float one may no longer be a turn alone,
  ///        and nothing is said of what is there.
  Frame compose(const Frame &inner) const {
    return {.origin = to_world(inner.origin),
            .axes = {turn_to_world(inner.axes[0]), turn_to_world(inner.axes[1]),
                     turn_to_world(inner.axes[2])}};
  }
};

/**
 * @brief What distance() takes for a shape: something convex, in its body's frame, that can
 *        say which of its points is the furthest one in a direction.
 *
 * A shape is a core with `radius` added all round. Give one that is a line, or flat, a radius
 * too: with no thickness at all two that lie in each other only touch.
 *
 * `support(direction)` is the point of the core that is furthest in a direction, which is a unit
 * vector, but for rounding. It has to be the furthest one: with a nearer one the distance comes
 * out too large. If a point that may be the furthest is not finite it has to be that one: nothing
 * is said of the shape then, where without that point it would be told to be apart. Nor is anything
 * checked of a shape of your own: one that is not convex is taken for less than it is.
 *
 * Ball, Capsule, Box, Hull and HullView are shapes. So is anything of your own that has the two:
 *
 * \snippet collision_example.cpp collision own shape example
 */
template <typename S, typename V>
concept Shape = Vector<V> && requires(const S &shape, const V &direction) {
  { shape.support(direction) } -> std::convertible_to<V>;
  { shape.radius } -> std::convertible_to<ScalarOf<V>>;
};

/// @brief A circle in the plane, a sphere in space. With no radius it is a point.
template <Vector V> struct Ball {
  V center{};            ///< in the body's frame
  ScalarOf<V> radius{0}; ///< >= 0

  /// @brief The point of its core furthest in a direction: there is only the one.
  V support(const V &) const { return center; }
};

/// @brief All that is within a radius of a line from one point to another: a bar with round
///        ends, or a leg. It costs hardly more than a Ball.
template <Vector V> struct Capsule {
  V from{};                       ///< one end of the line, in the body's frame
  V to{detail::not_a_place<V>()}; ///< the other end, which has to be given
  ScalarOf<V> radius{0};          ///< >= 0

  /// @brief The end of the line that is further in a direction; not a number if either end is not
  ///        finite.
  V support(const V &direction) const {
    const ScalarOf<V> at_from = direction.dot(from), at_to = direction.dot(to);
    if (!std::isfinite(at_from + at_to))
      return detail::not_a_place<V>();
    return at_to > at_from ? to : from;
  }
};

/// @brief A rectangle in the plane, a box in space, its sides along the body's axes.
///
/// A floor or a wall goes first in distance() and are_apart(), as the larger shape, with a body
/// that is not tilted, and is made as large as it has to be and not endless: see there.
template <Vector V> struct Box {
  V half{detail::not_a_place<V>()}; ///< half of its size along each axis, >= 0: has to be given
  V center{};                       ///< in the body's frame
  ScalarOf<V> radius{0};            ///< added all round, >= 0

  /// @brief The corner furthest in a direction.
  V support(const V &direction) const {
    V corner = center;
    for (size_t i = 0; i < detail::VectorTraits<V>::kDimensions; i++)
      corner[i] += std::copysign(half[i], direction[i]);
    return corner;
  }
};

/// @brief The convex hull of a few points that are kept elsewhere, such as in a constexpr
///        array, which a microcontroller leaves in its flash.
///
/// The points can be in any order, and ones inside the hull do no harm but take time. A shape
/// that is not convex can be given as several that are. They have to outlive it: one of a vector
/// that a function returned looks at memory that is gone.
template <Vector V> struct HullView {
  std::span<const V> points{}; ///< in the body's frame, at least one
  ScalarOf<V> radius{0};       ///< added all round, >= 0

  /// @brief The point furthest in a direction; not a number when there are none, or any of them is
  ///        not finite.
  V support(const V &direction) const {
    using T = ScalarOf<V>;
    T most = -std::numeric_limits<T>::infinity(), sum = 0;
    const V *furthest = nullptr;
    for (const V &p : points) {
      const T along = direction.dot(p);
      sum += along; // what is not finite shows in that: to ask each one takes a third more time
      if (along > most) {
        most = along;
        furthest = &p;
      }
    }
    return furthest != nullptr && std::isfinite(sum) ? *furthest : detail::not_a_place<V>();
  }
};

/// @brief A HullView that keeps its own points.
template <Vector V> struct Hull {
  std::vector<V> points{}; ///< in the body's frame, at least one
  ScalarOf<V> radius{0};   ///< added all round, >= 0

  /// @brief The point furthest in a direction, as a HullView's.
  V support(const V &direction) const { return HullView<V>{points, radius}.support(direction); }
};

/// @brief Shapes and frames in the plane.
template <std::floating_point T> using Frame2 = Frame<Vector2d<T>>;
template <std::floating_point T> using Ball2 = Ball<Vector2d<T>>;         ///< a circle
template <std::floating_point T> using Capsule2 = Capsule<Vector2d<T>>;   ///< a bar, round ends
template <std::floating_point T> using Box2 = Box<Vector2d<T>>;           ///< a rectangle
template <std::floating_point T> using Hull2 = Hull<Vector2d<T>>;         ///< a polygon
template <std::floating_point T> using HullView2 = HullView<Vector2d<T>>; ///< a polygon
/// @brief Shapes and frames in space.
template <std::floating_point T> using Frame3 = Frame<Vector3d<T>>;
template <std::floating_point T> using Ball3 = Ball<Vector3d<T>>;         ///< a sphere
template <std::floating_point T> using Capsule3 = Capsule<Vector3d<T>>;   ///< a bar, round ends
template <std::floating_point T> using Box3 = Box<Vector3d<T>>;           ///< a box
template <std::floating_point T> using Hull3 = Hull<Vector3d<T>>;         ///< a polyhedron
template <std::floating_point T> using HullView3 = HullView<Vector3d<T>>; ///< a polyhedron
} // namespace collision
} // namespace espp
