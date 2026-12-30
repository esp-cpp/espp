// As scene_lab_program_by_day.inc, for a crate that can be seen through, in fog.
using namespace espp::render3d;
const Light light{.direction = Vector(0.4f, 0.8f, 0.6f), .ambient = 0.4f};
const Fog fog{.color = rgb565(181, 190, 206),
              .from = 2.4f, .to = 8.0f};
renderer.begin(camera, light, {}, fog);

renderer.draw(mesh, frame, {.color = rgb565(82, 182, 255), .two_sided = true,
                            .blend = Blend::Mix, .opacity = 0.35f});
// its shadow on the floor. On a wall it is another one
renderer.draw_shadow(mesh, frame, {.on = Vector(0, 0, 0), .normal = Vector(0, 1, 0),
                                   .opacity = 0.15f});
// and then renderer.render() for each strip
