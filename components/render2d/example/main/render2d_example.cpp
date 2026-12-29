#include <algorithm>
#include <array>
#include <cmath>
#include <string>
#include <string_view>
#include <vector>

#include <esp_timer.h>

#include "logger.hpp"
#include "render2d.hpp"

#include "scene.hpp"

extern "C" void app_main(void) {
  espp::Logger logger({.tag = "Render2D Example", .level = espp::Logger::Verbosity::INFO});

  //! [render2d example]
  render2d::Renderer renderer({.width = 320, .height = 240, .strip_height = 24});
  if (!renderer.is_valid()) {
    logger.error("Could not make the renderer");
    return;
  }
  std::vector<uint16_t> pixels(renderer.strip_pixels());

  // Make those strips in which anything is not as it was. `done` gets each of them, with the pixels
  // to send to a display. (One that is still being sent to when `done` returns takes a second
  // buffer for the next strip: see the README of the component)
  const auto make_picture = [&](float seconds, const auto &done) {
    draw_scene(renderer, seconds); // begin(), and draw() for each thing: see scene.hpp
    for (size_t strip = 0; strip < renderer.strips(); strip++) {
      if (!renderer.has_changed(strip))
        continue;
      renderer.render(strip, pixels);
      done(strip);
    }
  };
  //! [render2d example]

  constexpr int kPictures = 100;
  for (const bool all : {true, false}) {
    size_t strips = 0;
    const int64_t start = esp_timer_get_time();
    for (int i = 0; i < kPictures; i++) {
      if (all)
        renderer.forget();
      make_picture(0.04f * static_cast<float>(i), [&](size_t) { strips++; });
    }
    logger.info("{}: {:.1f} ms for each of {} pictures, with {:.1f} of {} strips",
                all ? "all of the picture" : "only what changes ",
                static_cast<float>(esp_timer_get_time() - start) / 1000 / kPictures, kPictures,
                static_cast<float>(strips) / kPictures, renderer.strips());
  }

  // the last one, for want of a display: a character for each 5 x 12 pixels
  std::vector<std::string> text(20, std::string(64, ' '));
  renderer.forget();
  make_picture(0.04f * (kPictures - 1), [&](size_t strip) {
    constexpr std::string_view kShades = " .:-=+*#%@";
    for (size_t row = 0; row < 2; row++) {
      for (size_t column = 0; column < 64; column++) {
        const uint16_t pixel = pixels[(row * 12 + 6) * 320 + column * 5 + 2];
        const size_t bright = 2U * (pixel >> 11) + 2U * ((pixel >> 5) & 63) + (pixel & 31);
        text[strip * 2 + row][column] = kShades[std::min<size_t>(bright / 22, 9)]; // (up to 219)
      }
    }
  });
  for (const auto &line : text)
    logger.info("{}", line);
  logger.info("Render2D example complete!");
}
