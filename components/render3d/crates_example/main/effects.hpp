#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

#include "render3d.hpp"
#include "render3d_shapes.hpp"
#include "world.hpp"

// What the room is made of that has nothing to do with how things move in it.
namespace crates {
/// What flies about for a moment after a hit: a puff of dust, or sparks in the dark.
class Bits {
public:
  /// Make some of them where something was hit, if that was hard enough.
  /// @param color That of the sparks.
  void scatter(const World::Hit &hit, uint16_t color);
  /// Let time go on.
  void move(float seconds, const Vector &gravity);
  /// Put them into a picture.
  void draw(espp::render3d::Renderer &renderer) const;
  /// Whether sparks are made, and not dust. When that changes, what flies about is gone.
  void set_sparks(bool sparks);
  /// Take them all away.
  void clear() { bits_.fill({}); }

private:
  struct Bit {
    Vector position{}, velocity{};
    float age{1}, life{0}; ///< s; it is there as long as it is younger than that
    float size{0};
    uint16_t color{0xffff};
    bool is_there() const { return age < life; }
  };
  /// Any number from `low` to `high`.
  float any(float low, float high);

  std::array<Bit, 64> bits_{};
  size_t next_{0};
  uint32_t last_number_{1};
  bool sparks_{false};
};

/// Put the glow round a ball that is a lamp into a picture. (Each is a thing of its own, as it may
/// be before what can be seen through or behind it)
void draw_glow(espp::render3d::Renderer &renderer, const Vector &position, float radius,
               uint16_t color);

/// Add one side of a room to a shape, seen from inside, of small squares: what is lit by lamps is
/// worked out at the vertices.
/// @param half Half the size of the room, whose floor is at 0.
/// @param axis Which way the side is from the middle of the room, and `side` is 1 or -1.
void add_side(espp::render3d::Shape &shape, const Vector &half, size_t axis, float side);

/// A disc that faces the light: it has the same shadow as a ball, of far fewer triangles.
/// @param to_light Which way the light is, of length 1.
espp::render3d::Shape disc_toward(const Vector &to_light, float radius);

/// How dark a shadow is.
constexpr float kShadow = 0.42f;

/// Call `draw` with each Shadow that something has in a room: on the floor, on the wall behind and
/// on the one at the left, which the light gets to. Mostly it has only one of them, as the others
/// are below the floor or behind a wall there.
/// @param to_light Which way the light is, of length 1.
/// @param reach How far it reaches from its middle.
template <typename Draw>
void for_each_shadow(const Vector &half, const Vector &to_light, const Vector &position,
                     float reach, const Draw &draw) {
  const std::array<espp::render3d::Shadow, 3> on{
      {{.on = Vector(0, 0, 0), .normal = Vector(0, 1, 0), .opacity = kShadow},
       {.on = Vector(0, 0, -half.z()), .normal = Vector(0, 0, 1), .opacity = kShadow},
       {.on = Vector(-half.x(), 0, 0), .normal = Vector(1, 0, 0), .opacity = kShadow}}};
  for (const auto &shadow : on) {
    const float toward = shadow.normal.dot(to_light), wide = reach / toward;
    const Vector place = position - to_light * (shadow.normal.dot(position - shadow.on) / toward);
    if (place.y() > -wide && place.x() > -half.x() - wide && place.z() > -half.z() - wide)
      draw(shadow);
  }
}
} // namespace crates
