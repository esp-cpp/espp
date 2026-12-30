// What the Scene Lab shows for a 2D scene: flat_lab_host_test.cpp compiles it, and compares it.
using namespace espp::render2d;
namespace collision = espp::collision;

Renderer renderer({.width = 320,
                   .height = 240,
                   .strip_height = 40,
                   .max_things = 8,
                   .max_corners = 16,
                   .max_letters = 32,
                   .background = rgb565(33, 36, 49)});
renderer.begin();
// (the tiles are in art.hpp of render2d's example)
renderer.draw(TileMap{.tiles = art::kMapNumbers, .columns = 20, .rows = 15,
                      .sheet = art::kTileSheet, .repeat = true});
renderer.draw(collision::Box2<float>{.half = Vector(30.0f, 18.0f), .radius = 6.0f},
              frame_at(Vector(70.0f, 60.0f)), {.color = rgb565(230, 69, 58)});
renderer.draw(collision::Capsule2<float>{.from = Vector(-32.0f, 0), .to = Vector(32.0f, 0), .radius = 8.0f},
              frame_at(Vector(230.0f, 60.0f), -0.4f), {.color = rgb565(66, 162, 230)});
renderer.draw(collision::Ball2<float>{.radius = 24.0f},
              frame_at(Vector(100.0f, 90.0f)), {.color = rgb565(247, 190, 49), .opacity = 0.7f});
renderer.draw(kRocket,
              frame_at(Vector(180.0f, 130.0f), 0.5f), {.scale = 2.0f});
renderer.draw_text("RENDER2D", Vector(12.0f, 212.0f),
                   {.color = rgb565(255, 255, 255)}, 2);
renderer.draw_text("\"\\ two\nlines", Vector(20.25f, 20.0f),
                   {.color = rgb565(255, 255, 0), .opacity = 0.5f}, 1);
// and then renderer.render() for each strip that has_changed()
