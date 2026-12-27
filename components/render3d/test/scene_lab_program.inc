// What the Scene Lab shows for gltf's rocket: scene_lab_host_test.cpp compiles it, and compares it.
using namespace espp::render3d;
espp::gltf::Model model;
model.load(file, {.largest_texture = 64,
                  .to_middle = true});

Renderer renderer({.width = 320,
                   .height = 240,
                   .max_vertices = 384,
                   .max_triangles = 256,
                   .max_meshes = 8,
                   .background = rgb565(32, 36, 48)});
auto camera = Camera::looking(Vector(3.5818f, 1.7458f, 2.0546f),
                              Vector(0, 0, 0));
camera.field_of_view = 0.9f;
camera.nearest = 2.5092f;
camera.furthest = 6.4572f;

renderer.begin(camera, {.direction = Vector(0.4f, 0.8f, 0.6f), .ambient = 0.4f});
model.draw(renderer, {});
// and then renderer.render() for each strip
