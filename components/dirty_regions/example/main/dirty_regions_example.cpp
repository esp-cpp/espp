#include <algorithm>
#include <cmath>
#include <cstdint>
#include <span>
#include <string>
#include <vector>

#include <esp_timer.h>

#include "dirty_regions.hpp"
#include "logger.hpp"

constexpr int kWidth = 160, kHeight = 80, kStripHeight = 40;

/// Something that draws a picture in strips: a ball that goes to and fro on a line, and in the
/// corner a bar that grows.
void draw(std::span<uint16_t> pixels, int first_line, int picture) {
  std::fill(pixels.begin(), pixels.end(), 0x0010); // dark blue
  const auto box = [&](int x, int y, int width, int height, uint16_t color) {
    for (int line = std::max(y, first_line); line < std::min(y + height, first_line + kStripHeight);
         line++)
      std::fill_n(pixels.begin() + (line - first_line) * kWidth + x, width, color);
  };
  box(0, 74, kWidth, 2, 0xffff);
  box(144, 4, 1 + picture / 10 % 12, 6, 0xffe0);
  const int middle = 60 + static_cast<int>(50 * std::sin(static_cast<float>(picture) * 0.1f));
  for (int line = -8; line < 8; line++) {
    const int half = static_cast<int>(std::sqrt(64.0f - static_cast<float>(line * line)));
    box(middle - half, 66 + line, 2 * half, 1, 0xf800);
  }
}

extern "C" void app_main(void) {
  espp::Logger logger({.tag = "Dirty Regions Example", .level = espp::Logger::Verbosity::INFO});

  // This stands for a display, so that the example runs on any board. It has what it is sent at
  // once. To one on SPI the pixels are still on their way after that, and it takes a second buffer
  // to draw the next strip into: see the README of the component.
  std::vector<uint16_t> display(kWidth * kHeight);
  std::string sent(40 * 10, '.'); // where something was sent, for each 4 x 8 pixels
  const auto send = [&](const espp::DirtyRegions::Region &region) {
    for (int line = 0; line < region.height; line++) {
      std::copy_n(region.pixels + line * region.width, region.width,
                  display.begin() + (region.y + line) * kWidth + region.x);
      std::fill_n(sent.begin() + (region.y + line) / 8 * 40 + region.x / 4, region.width / 4, '#');
    }
  };

  constexpr int kPictures = 201;
  size_t pixels_sent = 0, regions_sent = 0;
  int64_t time = 0;

  //! [dirty regions example]
  espp::DirtyRegions dirty({.width = kWidth, .height = kHeight, .strip_height = kStripHeight});
  std::vector<uint16_t> pixels(kWidth * kStripHeight);
  for (int picture = 0; picture < kPictures; picture++) {
    std::fill(sent.begin(), sent.end(), '.');
    for (size_t strip = 0; strip < dirty.strips(); strip++) {
      draw(pixels, static_cast<int>(strip) * kStripHeight, picture);
      const int64_t start = esp_timer_get_time();
      const auto regions = dirty.take(strip, pixels); // only what is not as in the last picture
      time += esp_timer_get_time() - start;
      // (This is sent when the call returns. A display on SPI is still being sent to then: draw the
      // next strip into a second buffer, and change to it only if there were regions)
      for (const auto &region : regions)
        send(region);
      regions_sent += regions.size();
      pixels_sent += regions.count();
    }
  }
  //! [dirty regions example]

  logger.info("{} pictures of {} x {}: {:.1f} % of the pixels were sent, in {:.1f} regions each",
              kPictures, kWidth, kHeight,
              100.0f * static_cast<float>(pixels_sent) / (kWidth * kHeight * kPictures),
              static_cast<float>(regions_sent) / kPictures);
  logger.info("to find them took {:.0f} us for each picture", static_cast<float>(time) / kPictures);
  bool same = true;
  for (int first = 0; first < kHeight; first += kStripHeight) {
    draw(pixels, first, kPictures - 1);
    same = same && std::equal(pixels.begin(), pixels.end(), display.begin() + first * kWidth);
  }
  if (same)
    logger.info("the display shows the last picture, for which this was sent:");
  else
    logger.error("the display does not show the last picture");
  for (size_t row = 0; row < 10; row++)
    logger.info("  {}", sent.substr(row * 40, 40));
  logger.info("Dirty Regions example complete!");
}
