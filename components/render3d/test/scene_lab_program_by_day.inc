// What the Scene Lab shows for a crate in the light: scene_lab_host_test.cpp compiles it.
using namespace espp::render3d;
const Light light{.direction = Vector(0.4f, 0.8f, 0.6f), .ambient = 0.4f};
renderer.begin(camera, light);

renderer.draw(mesh, frame, {.texture = &texture});
// its shadow on the floor. On a wall it is another one
renderer.draw_shadow(mesh, frame, {.on = Vector(0, 0, 0), .normal = Vector(0, 1, 0),
                                   .opacity = 0.42f});
// dust: a Sprite for each puff, and a texture that cannot be seen at its rim
renderer.draw_sprites(puffs, {.texture = &soft, .blend = Blend::Mix});
// and then renderer.render() for each strip
