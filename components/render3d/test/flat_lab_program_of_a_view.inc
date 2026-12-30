// As flat_lab_program.inc, seen from elsewhere.
using namespace espp::render2d;
namespace collision = espp::collision;

Renderer renderer({.width = 320,
                   .height = 240,
                   .strip_height = 40,
                   .max_things = 8,
                   .max_corners = 16,
                   .max_letters = 0,
                   .background = rgb565(33, 36, 49)});
renderer.begin({.at = Vector(5.0f, -10.0f), .on = Vector(160.0f, 120.0f),
                .zoom = 2.5f, .angle = 0.3f});
renderer.draw(kRocket,
              frame_at(Vector(10.0f, -20.0f), 0.25f), {.scale = 1.5f, .flip_x = true, .flip_y = true});
renderer.draw(collision::Box2<float>{.half = Vector(10.0f, 0), .radius = 10.0f},
              frame_at(Vector(-30.0f, 5.0f)), {.color = rgb565(255, 255, 255), .opacity = 0.75f});
// and then renderer.render() for each strip that has_changed()
