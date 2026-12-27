#pragma once

#include <array>
#include <vector>

#include "render3d.hpp"
#include "render3d_shapes.hpp"
#include "world.hpp"

namespace crates {
/// The room with everything in it: what is simulated, and what it looks like.
class Room {
public:
  static constexpr size_t kCrates = 10, kBalls = 4;

  Room();
  Room(const Room &) = delete; // (the meshes look at the shapes)
  Room &operator=(const Room &) = delete;

  World &world() { return world_; }
  /// Put it all into a picture.
  void draw(espp::render3d::Renderer &renderer) const;
  /// Throw one of the balls into the room, toward a point of the picture: -1 to 1 from its left to
  /// its right and from its top to its bottom.
  void throw_ball(float x, float y);
  /// Push everything a little that way, each thing with another speed and spin. Where there is no
  /// gravity nothing leaves the floor by itself.
  void stir(const Vector &way);

private:
  /// How something looks.
  struct Look {
    espp::render3d::Shape shape{};
    espp::render3d::Mesh mesh{};
    espp::render3d::Material material{};
    size_t body{0};
  };

  World world_;
  std::vector<Look> looks_{};
  espp::render3d::Shape room_{};
  std::array<std::vector<uint16_t>, 2>
      inward_{}; ///< the triangles of the walls, and of floor and ceiling
  std::array<espp::render3d::Mesh, 2> room_meshes_{};
  espp::render3d::Camera camera_{};
  size_t next_ball_{0};
};
} // namespace crates
