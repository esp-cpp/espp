#pragma once

#include <array>
#include <cmath>

#include "render2d.hpp"

#include "art.hpp"

namespace render2d = espp::render2d;
namespace collision = espp::collision;

/// Put the scene into a picture as it is at some time.
inline void draw_scene(render2d::Renderer &renderer, float seconds) {
  using render2d::frame_at;
  using render2d::rgb565;
  using render2d::Vector;
  renderer.begin();

  // The ground, of tiles
  renderer.draw(render2d::TileMap{
      .tiles = art::kMapNumbers, .columns = 20, .rows = 15, .sheet = art::kTileSheet});

  // Things made of the shapes that would collide, with smooth edges: a mill and a ball
  const Vector mill(80, 60);
  static constexpr std::array tower{Vector(-9, 0), Vector(9, 0), Vector(14, 60), Vector(-14, 60)};
  renderer.draw(collision::HullView2<float>{.points = tower, .radius = 2}, frame_at(mill),
                {.color = rgb565(150, 100, 75)});
  for (int i = 0; i < 4; i++)
    renderer.draw(
        collision::Box2<float>{.half = Vector(17, 4), .center = Vector(23, 3), .radius = 1},
        frame_at(mill, seconds + 1.5707963f * static_cast<float>(i)),
        {.color = rgb565(245, 240, 225)});
  renderer.draw(collision::Ball2<float>{.radius = 5}, {.origin = mill},
                {.color = rgb565(90, 60, 45)});

  const float bounce = std::abs(std::sin(3 * seconds));
  const Vector ball(236, 200 - 30 * bounce);
  renderer.draw(collision::Capsule2<float>{.from = Vector(-7, 0), .to = Vector(7, 0), .radius = 4},
                frame_at(Vector(ball.x(), 212)), {.color = 0, .opacity = 0.35f}); // its shadow
  renderer.draw(collision::Ball2<float>{.radius = 11}, frame_at(ball),
                {.color = rgb565(230, 80, 60)});

  // An image, turned and twice as large as it is
  const float way = 0.8f * seconds;
  renderer.draw(art::kRocketImage,
                frame_at(Vector(200 + 40 * std::cos(way), 70 + 25 * std::sin(way)), way + 3.1f),
                {.scale = 2});

  renderer.draw_text("RENDER2D", Vector(10, 220), {.color = 0xffff}, 2);
}
