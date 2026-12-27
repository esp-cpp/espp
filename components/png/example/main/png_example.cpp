#include <algorithm>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include <esp_timer.h>

#include "logger.hpp"
#include "png.hpp"

// island.png, which is a part of the program: see CMakeLists.txt
extern const uint8_t island_begin[] asm("_binary_island_png_start");
extern const uint8_t island_end[] asm("_binary_island_png_end");

extern "C" void app_main(void) {
  espp::Logger logger({.tag = "PNG Example", .level = espp::Logger::Verbosity::INFO});
  const auto start = esp_timer_get_time();

  //! [png example]
  const std::span<const uint8_t> file(island_begin, island_end);
  const auto info = espp::png::info(file);
  if (!info) {
    logger.error("This is no PNG");
    return;
  }
  // each row as it comes: here they go into one picture, in the colors of a display
  std::vector<uint16_t> picture;
  picture.reserve(static_cast<size_t>(info->width) * static_cast<size_t>(info->height));
  const auto result = espp::png::decode(file, [&](int, std::span<const uint8_t> pixels) {
    for (size_t i = 0; i < pixels.size(); i += 4)
      picture.push_back(espp::png::to_rgb565(&pixels[i]));
    return true; // go on
  });
  if (result != espp::png::Result::Good) {
    logger.error("It is damaged, or of a kind that is not read");
    return;
  }
  //! [png example]

  logger.info("{} bytes are {} x {} pixels, decoded in {:.1f} ms", file.size(), info->width,
              info->height, static_cast<float>(esp_timer_get_time() - start) / 1000);
  // for want of a display: a character for each 2 x 4 pixels
  constexpr std::string_view kShades = " .:-=+*#%@";
  const auto width = static_cast<size_t>(info->width);
  for (size_t y = 2; y < static_cast<size_t>(info->height); y += 4) {
    std::string line;
    for (size_t x = 0; x < width; x += 2) {
      const uint16_t pixel = picture[y * width + x];
      const size_t bright = 2U * (pixel >> 11) + 2U * ((pixel >> 5) & 63) + (pixel & 31);
      line += kShades[std::min<size_t>(bright / 22, 9)];
    }
    logger.info("{}", line);
  }
  logger.info("PNG example complete!");
}
