// Checks that the components which draw in 3D are part of the installed library: collision's
// contacts, png, gltf and render3d. Their own tests are in components/*/test.

#include <cstdint>
#include <cstdio>
#include <span>
#include <string_view>
#include <vector>

#include "espp.hpp"

namespace {
int failures = 0;
void check(bool good, const char *what) {
  std::printf("%s %s\n", good ? "PASS" : "FAIL", what);
  failures += good ? 0 : 1;
}

std::span<const uint8_t> bytes_of(std::string_view text) {
  return {reinterpret_cast<const uint8_t *>(text.data()), text.size()};
}

// a triangle with the corners (-1, -1, 0), (1, -1, 0) and (0, 1, 0), green and without light
constexpr std::string_view kTriangle =
    R"({"asset":{"version":"2.0"},"nodes":[{"mesh":0,"name":"triangle"}],"meshes":[{"primitives":[)"
    R"({"attributes":{"POSITION":0},"material":0}]}],"materials":[{"pbrMetallicRoughness":)"
    R"({"baseColorFactor":[0,1,0,1]},"extensions":{"KHR_materials_unlit":{}}}],"accessors":[)"
    R"({"bufferView":0,"componentType":5126,"count":3,"type":"VEC3"}],"bufferViews":[)"
    R"({"buffer":0,"byteLength":36}],"buffers":[{"byteLength":36,"uri":)"
    R"("data:application/octet-stream;base64,AACAvwAAgL8AAAAAAACAPwAAgL8AAAAAAAAAAAAAgD8AAAAA"}]})";
} // namespace

int main() {
  using espp::gltf::Model;
  using espp::render3d::Camera;
  using espp::render3d::Renderer;
  using espp::render3d::Vector;

  Renderer renderer({.width = 64, .height = 48, .strip_height = 12});
  check(renderer.is_valid(), "there is a renderer");
  std::vector<uint16_t> pixels(renderer.strip_pixels()), depths(renderer.strip_pixels());
  // the color in the middle of the picture
  const auto middle = [&] {
    renderer.render(2, pixels, depths);
    return pixels[32];
  };

  Model model;
  check(model.load(bytes_of(kTriangle)) == espp::gltf::Result::Good, "a model is loaded");
  check(model.parts().size() == 1 && model.parts()[0].name == "triangle", "it has one part");
  const Camera camera = Camera::looking(Vector(0, 0, 3), Vector(0, 0, 0));
  renderer.begin(camera);
  check(model.draw(renderer, {}) && middle() == 0x07e0, "and is to be seen");

  const espp::collision::Box3<float> box{.half = Vector(0.5f, 0.5f, 0.5f)};
  const auto shape = espp::render3d::make_shape(box);
  renderer.begin(camera);
  check(renderer.draw(shape.mesh(), {}, {.color = 0xf800, .lit = false}) && middle() == 0xf800,
        "so is a shape of collision");
  using Frame = espp::collision::Frame3<float>;
  check(espp::collision::contacts(box, Frame{}, box, Frame::from(Vector(0, 0.999f, 0), {}), 0.01f)
                .count == 4,
        "a box touches the one below it at four corners");
  check(!espp::png::info(bytes_of(kTriangle)), "and glTF is no PNG");

  std::printf("%s\n", failures == 0 ? "all passed" : "FAILED");
  return failures == 0 ? 0 : 1;
}
