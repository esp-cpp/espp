#pragma once

#include <array>
#include <optional>
#include <vector>

#include "effects.hpp"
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
  /// Take hold of the crate or the ball that is seen at a point of the picture, or a little beside
  /// it, as a finger is wide. What was held is let go.
  /// @return Whether there is one.
  bool grab(float x, float y);
  /// Bring what is held to another point of the picture. It stays as far away as it was, or comes
  /// nearer where it would be in the floor or in a wall there.
  void drag(float x, float y);
  /// Let it go. It flies on as it was moved.
  void release() { held_.reset(); }
  /// What is held: its place in World::bodies().
  std::optional<size_t> held() const {
    return held_ ? std::optional<size_t>(held_->body) : std::nullopt;
  }
  /// Switch the light on or off. Without it the balls glow, each in its color.
  void set_light(bool on);
  bool is_light() const { return is_light_; }
  /// Let time go on.
  void step(float seconds);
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
  /// What a finger holds.
  struct Held {
    size_t body{0};
    Vector on_it{}; ///< where it was touched, in its own frame
    float ahead{0}; ///< and how far along the line of sight that was
    Vector way{};   ///< the line of sight of where the finger is now
  };

  /// Which way a point of the picture is from the camera.
  Vector way_to(float x, float y) const;
  void draw_shadows(espp::render3d::Renderer &renderer) const;
  /// The light of the balls in the dark.
  std::array<espp::render3d::Lamp, kBalls> glows() const;
  /// Where the middle of what is held is to be.
  Vector place_of_held() const;

  World world_;
  std::vector<Look> looks_{};
  espp::render3d::Shape room_{};
  std::array<std::vector<uint16_t>, 2>
      inward_{}; ///< the triangles of the walls, and of floor and ceiling
  std::array<espp::render3d::Mesh, 2> room_meshes_{};
  /// The same of small pieces, for the lamps: what is lit is worked out at the vertices.
  std::array<espp::render3d::Shape, 2> fine_room_{};
  std::array<espp::render3d::Mesh, 2> fine_room_meshes_{};
  /// For the shadow of each ball.
  std::array<espp::render3d::Shape, kBalls> discs_{};
  Bits bits_{};
  bool is_light_{true};
  espp::render3d::Camera camera_{};
  size_t next_ball_{0};
  std::optional<Held> held_{};
};
} // namespace crates
