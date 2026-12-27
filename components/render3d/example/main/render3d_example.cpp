#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <string>
#include <string_view>
#include <vector>

#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

#include "logger.hpp"
#include "render3d.hpp"
#include "render3d_shapes.hpp"
#include "task.hpp"

namespace render3d = espp::render3d;
using espp::Vector3f;

/// Boards for a crate and tiles for a floor, 16 x 16 each, made when it is compiled: in flash.
constexpr auto kCrate = [] {
  std::array<uint16_t, 16 * 16> texels{};
  for (int y = 0; y < 16; y++) {
    for (int x = 0; x < 16; x++) {
      const bool rim = x < 2 || x > 13 || y < 2 || y > 13, gap = !rim && y % 4 == 1;
      const int shade = (gap ? 90 : (rim ? 200 : 170)) + (x * 7 + y * 13) % 5 * 6;
      texels[static_cast<size_t>(y * 16 + x)] =
          render3d::rgb565(static_cast<uint8_t>(shade), static_cast<uint8_t>(shade * 3 / 4),
                           static_cast<uint8_t>(shade * 2 / 5));
    }
  }
  return texels;
}();
constexpr auto kTiles = [] {
  std::array<uint16_t, 16 * 16> texels{};
  for (int y = 0; y < 16; y++) {
    for (int x = 0; x < 16; x++)
      texels[static_cast<size_t>(y * 16 + x)] =
          (x < 8) == (y < 8) ? render3d::rgb565(45, 52, 70) : render3d::rgb565(85, 95, 120);
  }
  return texels;
}();

extern "C" void app_main(void) {
  espp::Logger logger({.tag = "Render3D Example", .level = espp::Logger::Verbosity::INFO});

  //! [render3d example]
  // What there is to see. The crate and the bar are made from what would collide
  const espp::collision::Box3<float> crate{.half = Vector3f(0.45f, 0.45f, 0.45f), .radius = 0.05f};
  const espp::collision::Capsule3<float> bar{
      .from = Vector3f(0, -0.6f, 0), .to = Vector3f(0, 0.6f, 0), .radius = 0.15f};
  const render3d::Shape crate_shape = render3d::make_shape(crate);
  const render3d::Shape bar_shape = render3d::make_shape(bar);
  const render3d::Shape ball_shape = render3d::make_ball(0.4f);
  const render3d::Shape floor_shape = render3d::make_floor(4, 4, 8, 4);
  const render3d::Mesh crate_mesh = crate_shape.mesh(), bar_mesh = bar_shape.mesh(),
                       ball_mesh = ball_shape.mesh(), floor_mesh = floor_shape.mesh();
  const render3d::Texture boards{kCrate.data(), 4, 4}, tiles{kTiles.data(), 4, 4};

  render3d::Renderer renderer({.width = 320,
                               .height = 240,
                               .strip_height = 40,
                               .max_vertices = 512,
                               .max_triangles = 512,
                               .max_meshes = 8,
                               .background = render3d::rgb565(8, 12, 32)});
  if (!renderer.is_valid()) {
    logger.error("Could not make the renderer");
    return;
  }

  // Put everything into a picture. All of this is quick: what takes time are the pixels
  const auto place = [&](float seconds) {
    renderer.begin(render3d::Camera::looking(
        Vector3f(3 * std::sin(0.3f * seconds), 1.6f, 3 * std::cos(0.3f * seconds)),
        Vector3f(0, 0.4f, 0)));
    const auto turned = [](const Vector3f &at, const Vector3f &axis, float angle) {
      return render3d::Frame::from(at, espp::Quaternion<float>::from_axis_angle(axis, angle));
    };
    renderer.draw(floor_mesh, {}, {.texture = &tiles, .lit = false});
    renderer.draw(crate_mesh, turned(Vector3f(-0.7f, 0.5f, 0), Vector3f(0, 1, 0), seconds),
                  {.texture = &boards});
    renderer.draw(bar_mesh,
                  turned(Vector3f(0.8f, 0.8f, 0.3f), Vector3f(1, 0, 0), 0.7f + 2 * seconds),
                  {.color = render3d::rgb565(90, 200, 120)});
    renderer.draw(ball_mesh, {.origin = Vector3f(0.2f, 0.4f, 0.9f)},
                  {.color = render3d::rgb565(230, 80, 60)});
  };

  // Make some of the strips: whichever is next, until there are no more. `done` gets each of
  // them, with the pixels to send to a display
  using Buffers = std::array<std::vector<uint16_t>, 2>; // the pixels of a strip, and their depths
  std::atomic<size_t> next_strip{0};
  const auto make_strips = [&](Buffers &buffers, const auto &done) {
    for (size_t strip; (strip = next_strip++) < renderer.strips();) {
      renderer.render(strip, buffers[0], buffers[1]);
      done(strip, buffers[0]);
    }
  };
  //! [render3d example]

  Buffers mine{std::vector<uint16_t>(renderer.strip_pixels()),
               std::vector<uint16_t>(renderer.strip_pixels())};
  Buffers others = mine;
  const auto nowhere = [](size_t, const std::vector<uint16_t> &) {}; // there is no display here

  // the other core, if there is one, does its part when it is told to
  SemaphoreHandle_t begin = xSemaphoreCreateBinary(), done = xSemaphoreCreateBinary();
  espp::Task helper({.callback =
                         [&](auto &, auto &, auto &) {
                           if (xSemaphoreTake(begin, pdMS_TO_TICKS(100)) == pdTRUE) {
                             make_strips(others, nowhere);
                             xSemaphoreGive(done);
                           }
                           return false; // go on
                         },
                     // (with priority 0 it would share the core with the idle task)
                     .task_config = {.name = "strips",
                                     .stack_size_bytes = 4096,
                                     .priority = 1,
                                     .core_id = portNUM_PROCESSORS - 1}});
  helper.start();

  const auto milliseconds = [] { return static_cast<float>(esp_timer_get_time()) / 1000; };
  constexpr int kPictures = 50;
  float placing = 0, alone = 0, together = 0;
  for (int i = 0; i < kPictures; i++) {
    const float start = milliseconds();
    place(0.1f * static_cast<float>(i));
    const float placed = milliseconds();
    next_strip = 0;
    make_strips(mine, nowhere);
    const float once = milliseconds();
    next_strip = 0;
    xSemaphoreGive(begin);
    make_strips(mine, nowhere);
    xSemaphoreTake(done, portMAX_DELAY);
    placing += placed - start;
    alone += once - placed;
    together += milliseconds() - once;
  }
  helper.stop();
  const auto &counts = renderer.counts();
  logger.info("{} of {} triangles are in view and face the camera", counts.triangles_drawn,
              counts.triangles);
  logger.info("a picture of {} x {} takes {:.1f} ms with one task and {:.1f} ms with two, on {} "
              "core{}",
              renderer.config().width, renderer.config().height, (placing + alone) / kPictures,
              (placing + together) / kPictures, portNUM_PROCESSORS,
              portNUM_PROCESSORS > 1 ? "s" : "");

  // the last one, for want of a display: a character for each 5 x 10 pixels
  std::vector<std::string> text(24, std::string(64, ' '));
  next_strip = 0;
  make_strips(mine, [&](size_t strip, const std::vector<uint16_t> &pixels) {
    constexpr std::string_view kShades = " .:-=+*#%@";
    for (size_t row = 0; row < 4; row++) {
      for (size_t column = 0; column < 64; column++) {
        const uint16_t pixel = pixels[(row * 10 + 5) * 320 + column * 5 + 2];
        const size_t bright = 2U * (pixel >> 11) + 2U * ((pixel >> 5) & 63) + (pixel & 31);
        text[strip * 4 + row][column] = kShades[std::min<size_t>(bright / 15, 9)]; // (up to 219)
      }
    }
  });
  for (const auto &line : text)
    logger.info("{}", line);
  logger.info("Render3D example complete!");
}
