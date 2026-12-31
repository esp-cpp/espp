// The loops over the pixels are written in assembly for an ESP32 and an ESP32-S3, and in C++ for
// everything else, which is what the host tests see. Both have to make the same pictures.
// (How the bytes of the pixels are turned round is a part of dirty_regions, and tested there.)
#include <doctest/doctest.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "render3d_shapes.hpp"
#include "scenes.hpp"

namespace {
size_t differences(const std::vector<uint16_t> &a, const std::vector<uint16_t> &b) {
  size_t count = 0;
  for (size_t i = 0; i < a.size(); i++)
    count += a[i] != b[i] ? 1 : 0;
  return count;
}
} // namespace

TEST_CASE("the assembly makes the same pictures as the C++") {
  size_t pixels = 0, triangles = 0;
  for (uint32_t scene = 0; scene < 1000; scene++) {
    CAPTURE(scene);
    const Drawn drawn = draw_scene(scene), expected = draw_in_cpp(scene);
    REQUIRE(drawn.pixels.size() == expected.pixels.size());
    REQUIRE(drawn.triangles == expected.triangles);
    CHECK(differences(drawn.pixels, expected.pixels) == 0);
    CHECK(differences(drawn.depths, expected.depths) == 0);
    pixels += drawn.pixels.size();
    triangles += drawn.triangles;
    if (scene % 16 == 0)
      vTaskDelay(1); // for the idle task
  }
  MESSAGE(pixels << " pixels, " << triangles << " triangles");
  CHECK(triangles > 5000);
}

TEST_CASE("only the strips that have changed are made, and it is the same picture") {
  using namespace espp::render3d;
  const Shape box = make_box(Vector(0.4f, 0.4f, 0.4f)), floor = make_floor(2, 2, 1, 4);
  const Renderer::Config config{
      .width = 96, .height = 64, .strip_height = 8, .background = 0x1234, .swap_bytes = true};
  Renderer renderer(config);
  const auto width = static_cast<size_t>(config.width);
  std::vector<uint16_t> pixels(renderer.strip_pixels()), depths(pixels.size());
  std::vector<uint16_t> shown(width * 64), wanted(shown.size());
  size_t made = 0, all = 0;
  for (int step = 0; step < 90; step++) {
    // first the glass rolls, then the other one does, then the lamp moves, and in between nothing
    const auto part = [&](int from) {
      return static_cast<float>(std::clamp(step - from, 0, 20)) / 20;
    };
    const std::array lamps{
        Lamp{.position = Vector(2 * part(60) - 1, 0.5f, 1), .reach = 2, .color = 0xfd00}};
    const auto draw = [&](Renderer &to) {
      to.begin(Camera::looking(Vector(0, 2, 4), Vector(0, 0.5f, 0)),
               {.direction = Vector(0.3f, 1, 0.4f)}, lamps,
               Fog{.from = 3, .to = 20, .background = false});
      to.draw(floor.mesh(), {}, {.color = 0xad55});
      const Frame glass = Frame::from(
                      Vector(part(0) - 1, 0.4f, 0.6f),
                      espp::Quaternion<float>::from_axis_angle(Vector(0, 0, 1), -2 * part(0))),
                  solid{.origin = Vector(1 - part(30), 1.2f, -0.6f)};
      to.draw(box.mesh(), glass, {.color = 0x07ff, .blend = Blend::Mix, .opacity = 0.5f});
      to.draw(box.mesh(), solid, {.color = 0xf81f});
      to.draw_shadow(box.mesh(), solid);
    };
    draw(renderer);
    for (size_t strip = 0; strip < renderer.strips(); strip++) {
      all++;
      if (!renderer.has_changed(strip))
        continue;
      made++;
      REQUIRE(renderer.render(strip, pixels, depths));
      std::copy_n(pixels.begin(), pixels.size(),
                  shown.begin() + static_cast<std::ptrdiff_t>(strip * pixels.size()));
    }
    Renderer anew(config);
    draw(anew);
    for (size_t strip = 0; strip < anew.strips(); strip++) {
      REQUIRE(anew.has_changed(strip));
      REQUIRE(anew.render(strip, pixels, depths));
      std::copy_n(pixels.begin(), pixels.size(),
                  wanted.begin() + static_cast<std::ptrdiff_t>(strip * pixels.size()));
    }
    CAPTURE(step);
    CHECK(differences(shown, wanted) == 0);
    vTaskDelay(1);
  }
  MESSAGE(made << " of " << all << " strips");
  CHECK(made > all / 4);
  CHECK(made < all * 3 / 4);
}
