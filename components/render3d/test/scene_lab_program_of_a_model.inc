// As scene_lab_program_by_day.inc, for a model.
using namespace espp::render3d;
const Light light{.direction = Vector(0.4f, 0.8f, 0.6f), .ambient = 0.4f};
renderer.begin(camera, light);

model.draw(renderer, frame);
// its shadow on the floor. On a wall it is another one
model.draw_shadow(renderer, frame, {.on = Vector(0, 0, 0), .normal = Vector(0, 1, 0),
                                    .opacity = 0.42f});
// and then renderer.render() for each strip
