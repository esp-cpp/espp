// As scene_lab_program_by_day.inc, for a ball in the dark, and in fog.
using namespace espp::render3d;
const Light light{.ambient = 0.35f, .color = 0,
                  .ambient_color = rgb565(107, 130, 255)};
// one for each ball. They have to stay where they are until the last draw()
const std::array lamps{Lamp{.position = position, .reach = 2.6f,
                            .color = color, .brightness = 2.4f}};
const Fog fog{.color = rgb565(16, 20, 33),
              .from = 1.8f, .to = 6.0f};
renderer.begin(camera, light, lamps, fog);

renderer.draw(mesh, frame, {.color = rgb565(230, 69, 49), .lit = false});
// the glow round a ball: a texture that is bright in its middle, and black at the rim
const Sprite glow{.position = position, .width = size, .height = size, .color = color};
renderer.draw_sprites({&glow, 1}, {.texture = &bright, .lit = false,
                                   .blend = Blend::Add, .opacity = 0.5f});
// sparks: a Sprite for each, whose `along` is the way that it flies
renderer.draw_sprites(sparks, {.lit = false, .blend = Blend::Add});
// and then renderer.render() for each strip
