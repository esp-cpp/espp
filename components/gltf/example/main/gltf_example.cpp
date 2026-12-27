#include <algorithm>
#include <cmath>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include <esp_timer.h>

#include "gltf.hpp"
#include "logger.hpp"

namespace render3d = espp::render3d;
using espp::Vector3f;

// rocket.glb, which is a part of the program: see CMakeLists.txt
extern const uint8_t rocket_begin[] asm("_binary_rocket_glb_start");
extern const uint8_t rocket_end[] asm("_binary_rocket_glb_end");

extern "C" void app_main(void) {
  espp::Logger logger({.tag = "glTF Example", .level = espp::Logger::Verbosity::INFO});
  const auto milliseconds = [] { return static_cast<float>(esp_timer_get_time()) / 1000; };
  const float start = milliseconds();

  //! [gltf example]
  espp::gltf::Model rocket;
  const std::span<const uint8_t> file(rocket_begin, rocket_end);
  if (rocket.load(file, {.largest_texture = 64, .to_middle = true}) != espp::gltf::Result::Good) {
    logger.error("Could not read the model");
    return;
  }
  //! [gltf example]

  const float loaded = milliseconds();
  const auto &counts = rocket.counts();
  logger.info("read {} bytes in {:.1f} ms: {} vertices, {} triangles and {} texture, {} bytes",
              file.size(), loaded - start, counts.vertices, counts.triangles, counts.textures,
              counts.bytes);
  for (const auto &part : rocket.parts())
    logger.info("  {}: {} triangles, {}", part.name, part.mesh.triangles.size() / 3,
                part.material.texture != nullptr ? "with a texture"
                : part.mesh.colors.empty()       ? "in one color"
                                                 : "with a color for each vertex");

  render3d::Renderer renderer({.width = 320,
                               .height = 240,
                               .strip_height = 40,
                               .max_vertices = 512,
                               .max_triangles = 512,
                               .max_meshes = 8,
                               .background = render3d::rgb565(0, 0, 0)});
  std::vector<uint16_t> pixels(renderer.strip_pixels()), depths(renderer.strip_pixels());
  std::vector<std::string> text(24, std::string(64, ' '));

  // it leans to one side, and turns
  const float placing = milliseconds();
  const auto lean = espp::Quaternion<float>::from_axis_angle(Vector3f(0, 0, 1), -0.9f);
  const auto turn = espp::Quaternion<float>::from_axis_angle(Vector3f(0, 1, 0), 0.6f);
  renderer.begin(render3d::Camera::looking(Vector3f(0, 0, 3.1f), Vector3f(0, 0, 0)));
  rocket.draw(renderer, render3d::Frame::from(Vector3f(0, 0, 0), lean * turn));
  for (size_t strip = 0; strip < renderer.strips(); strip++) {
    renderer.render(strip, pixels, depths);
    // (a program with a display sends the pixels there) a character for each 5 x 10 of them
    constexpr std::string_view kShades = " .:-=+*#%@";
    for (size_t row = 0; row < 4; row++) {
      for (size_t column = 0; column < 64; column++) {
        const uint16_t pixel = pixels[(row * 10 + 5) * 320 + column * 5 + 2];
        const size_t bright = 2U * (pixel >> 11) + 2U * ((pixel >> 5) & 63) + (pixel & 31);
        text[strip * 4 + row][column] = kShades[std::min<size_t>((bright + 14) / 23, 9)];
      }
    }
  }
  logger.info("drew it in {:.1f} ms, with the text:", milliseconds() - placing);
  for (const auto &line : text)
    logger.info("{}", line);
  logger.info("glTF example complete!");
}
