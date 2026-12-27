// As scene_lab_program.inc, for a model whose files are beside it, with a picture that is no PNG.
using namespace espp::render3d;
espp::gltf::Model model;
model.load_file(path, {.largest_texture = 64,
                       .to_middle = true,
                       .decode_picture = decode_picture});

Renderer renderer({.width = 320,
                   .height = 240,
                   .max_vertices = 64,
                   .max_triangles = 64,
                   .max_meshes = 4,
                   .background = rgb565(32, 36, 48)});
auto camera = Camera::looking(Vector(0, 0, 3.2513f),
                              Vector(0, 0, 0));
camera.field_of_view = 0.9f;
camera.nearest = 1.8197f;
camera.furthest = 4.6829f;

renderer.begin(camera, {.direction = Vector(0.4f, 0.8f, 0.6f), .ambient = 0.4f});
model.draw(renderer, {});
// and then renderer.render() for each strip
