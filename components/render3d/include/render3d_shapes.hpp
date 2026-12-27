#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <vector>

#include "collision_shapes.hpp"
#include "render3d_types.hpp"

namespace espp {
namespace render3d {
/// @brief The surface of something simple, made once and drawn as often as you like.
struct Shape {
  std::vector<Vertex> vertices{};
  std::vector<uint16_t> triangles{};

  /// @brief The mesh to draw. It looks at this shape, which has to stay as it is and where it is.
  Mesh mesh() const { return Mesh::of(vertices, triangles); }
};

/// @brief A box.
/// @param half Half its size along each axis.
/// @param center Its middle.
/// @param repeat How many times a texture fits on each side, each way.
/// @return The shape: 24 vertices, 12 triangles.
inline Shape make_box(const Vector &half, const Vector &center = {}, float repeat = 1) {
  Shape shape;
  shape.vertices.reserve(24);
  shape.triangles.reserve(36);
  for (size_t axis = 0; axis < 3; axis++) {
    for (const float side : {-1.0f, 1.0f}) {
      // the texture is upright on the four sides round y
      Vector out, right, up;
      out[axis] = side;
      up[axis == 1 ? 2 : 1] = axis == 1 ? -side : 1.0f;
      right = up.cross(out);
      const auto first = static_cast<uint16_t>(shape.vertices.size());
      for (const auto &[u, v] : {std::array{0.0f, 0.0f}, std::array{0.0f, 1.0f},
                                 std::array{1.0f, 1.0f}, std::array{1.0f, 0.0f}}) {
        const Vector corner = out + right * (2 * u - 1) + up * (1 - 2 * v);
        shape.vertices.push_back(
            {.position = center + Vector(corner.x() * half.x(), corner.y() * half.y(),
                                         corner.z() * half.z()),
             .normal = out,
             .u = u * repeat,
             .v = v * repeat});
      }
      for (const int corner : {0, 1, 2, 0, 2, 3})
        shape.triangles.push_back(static_cast<uint16_t>(first + corner));
    }
  }
  return shape;
}

/// @brief A bar with round ends, or a leg.
/// @param from The middle of one round end.
/// @param to The middle of the other one. The same as `from` makes it a ball.
/// @param radius How thick it is, > 0.
/// @param around How many vertices there are round it, 3 to 64. It is inside the round shape by
///        a little: 2 % of the radius with 16, and 4 times that with half as many.
/// @return The shape: about `around` * `around` triangles.
inline Shape make_capsule(const Vector &from, const Vector &to, float radius, int around = 12) {
  around = std::clamp(around, 3, 64);
  const Vector way = to - from;
  const bool is_ball = !(way.magnitude_squared() > 0);
  // from the end at `to` over the side to the one at `from`
  const Vector along = is_ball ? Vector::unit_y() : way.normalized();
  const Vector side =
      along.cross(std::abs(along.x()) < 0.7f ? Vector::unit_x() : Vector::unit_z()).normalized();
  const Vector other = along.cross(side);
  const int quarter = std::max(1, (around + 2) / 4); // rings from an end to the side
  const int rings = 2 * quarter + (is_ball ? 1 : 2);
  Shape shape;
  shape.vertices.reserve(static_cast<size_t>(rings * (around + 1)));
  for (int ring = 0; ring < rings; ring++) {
    const bool at_to = ring <= quarter;
    const int step = at_to || is_ball ? ring : ring - 1;
    const float down = static_cast<float>(step) / static_cast<float>(2 * quarter);
    const float angle = down * std::numbers::pi_v<float>;
    for (int i = 0; i <= around; i++) { // (one more than there are, where a texture meets itself)
      const float share = static_cast<float>(i) / static_cast<float>(around);
      const float turn = static_cast<float>(i % around) * 2 * std::numbers::pi_v<float> /
                         static_cast<float>(around);
      const bool end = step == 0 || step == 2 * quarter;
      const Vector out =
          end ? along * (step == 0 ? 1.0f : -1.0f)
              : along * std::cos(angle) +
                    (side * std::cos(turn) + other * std::sin(turn)) * std::sin(angle);
      shape.vertices.push_back(
          {.position = (at_to ? to : from) + out * radius, .normal = out, .u = share, .v = down});
    }
  }
  const auto place = [around](int ring, int i) {
    return static_cast<uint16_t>(ring * (around + 1) + i);
  };
  for (int ring = 0; ring + 1 < rings; ring++) {
    for (int i = 0; i < around; i++) {
      const uint16_t a = place(ring, i), b = place(ring + 1, i), c = place(ring + 1, i + 1),
                     d = place(ring, i + 1);
      if (ring + 2 < rings) // (at the ends all of a ring's vertices are in one place)
        shape.triangles.insert(shape.triangles.end(), {a, b, c});
      if (ring > 0)
        shape.triangles.insert(shape.triangles.end(), {a, c, d});
    }
  }
  return shape;
}

/// @brief A ball.
/// @param radius Its radius, > 0.
/// @param center Its middle.
/// @param around How many vertices there are round it, as for make_capsule().
/// @return The shape: about `around` * `around` triangles.
inline Shape make_ball(float radius, const Vector &center = {}, int around = 16) {
  return make_capsule(center, center, radius, around);
}

/// @brief A flat floor, seen from above: from its origin along x and z, with y up.
/// @param half_x Half its size along x.
/// @param half_z Half its size along z.
/// @param repeat How many times a texture fits on it, each way.
/// @param pieces How many squares to a side it is made of, 1 to 64. With more than one, only
///        those near the camera have to be cut, and a texture may repeat more often.
/// @return The shape.
inline Shape make_floor(float half_x, float half_z, float repeat = 1, int pieces = 1) {
  pieces = std::clamp(pieces, 1, 64);
  Shape shape;
  for (int row = 0; row <= pieces; row++) {
    for (int column = 0; column <= pieces; column++) {
      const float u = static_cast<float>(column) / static_cast<float>(pieces);
      const float v = static_cast<float>(row) / static_cast<float>(pieces);
      shape.vertices.push_back({.position = Vector((2 * u - 1) * half_x, 0, (2 * v - 1) * half_z),
                                .normal = Vector::unit_y(),
                                .u = u * repeat,
                                .v = v * repeat});
      if (row == pieces || column == pieces)
        continue;
      const auto a = static_cast<uint16_t>(row * (pieces + 1) + column);
      const auto b = static_cast<uint16_t>(a + pieces + 1);
      const auto next = [](uint16_t i) { return static_cast<uint16_t>(i + 1); };
      shape.triangles.insert(shape.triangles.end(), {a, b, next(b), a, next(b), next(a)});
    }
  }
  return shape;
}

/// @brief What a box of collision looks like. Its rounded edges are drawn sharp.
/// @param box The box.
/// @param repeat How many times a texture fits on each side, each way.
/// @return The shape, in the frame of the same body.
inline Shape make_shape(const collision::Box3<float> &box, float repeat = 1) {
  return make_box(box.half + Vector(box.radius, box.radius, box.radius), box.center, repeat);
}
/// @brief What a ball of collision looks like.
/// @param ball The ball.
/// @param around How many vertices there are round it.
/// @return The shape, in the frame of the same body.
inline Shape make_shape(const collision::Ball3<float> &ball, int around = 16) {
  return make_ball(ball.radius, ball.center, around);
}
/// @brief What a capsule of collision looks like.
/// @param capsule The capsule.
/// @param around How many vertices there are round it.
/// @return The shape, in the frame of the same body.
inline Shape make_shape(const collision::Capsule3<float> &capsule, int around = 12) {
  return make_capsule(capsule.from, capsule.to, capsule.radius, around);
}
} // namespace render3d
} // namespace espp
