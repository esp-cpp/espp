#include <algorithm>
#include <array>
#include <cstdint>
#include <numeric>

#if defined(ESP_PLATFORM)
#include "logger.hpp"
#else
#include <cstdio>
#endif

#include "lcars.hpp"
#include "render2d_canvas.hpp"
#include "render2d_instruments.hpp"

namespace {
using namespace espp;
using namespace espp::render2d;
constexpr int kWidth = 240, kHeight = 240, kRows = 8;
std::array<uint16_t, kWidth * kRows> pixels{};

//! [lcars example]
enum class Page { Contacts, Range };
enum class Action { Hold, Save };
using Screen = lcars::Display<Page, Action>;
constexpr Screen::Page kPages[] = {{Page::Contacts, "CONTACTS", "HOLD", Action::Hold},
                                   {Page::Range, "RANGE", "SAVE", Action::Save}};

void picture(auto send) {
  Screen screen({.width = kWidth, .height = kHeight, .pages = kPages});
  const lcars::Status status{.badge = "LIVE", .message = "3 RETURNS", .tick = 3};
  const auto draw = [](Page page, const auto &canvas, Rect body, const lcars::Theme &theme) {
    const PixelPoint center{body.x + body.width / 2, body.y + body.height / 2};
    if (page == Page::Contacts) {
      constexpr PixelPoint contacts[] = {{166, 81}, {106, 145}, {141, 126}};
      instruments::Radar{.center = center, .radius = 77}.draw(canvas, .7f, {}, contacts);
      canvas.line(174, 73, 196, 51, theme.footer);
      canvas.line(196, 51, 231, 51, theme.footer);
      widgets::Label{.at = {231, 40}, .align = widgets::Align::Right}.draw(canvas, "A-01",
                                                                           theme.footer);
      canvas.line(98, 153, 72, 179, theme.header);
      canvas.line(72, 179, 33, 179, theme.header);
      widgets::Label{.at = {33, 184}}.draw(canvas, "A-02", theme.header);
      for (auto p : contacts)
        instruments::Target{.center = p, .radius = 8, .arm = 4, .width = 1}.draw(canvas,
                                                                                 theme.footer);
    } else {
      widgets::Label{.at = center, .align = widgets::Align::Center, .scale = 3}.readout(
          canvas, 145, "CM", theme.accent);
    }
  };
  for (int y = 0; y < kHeight; y += kRows) {
    const Raster canvas(Rect{0, y, kWidth, kRows}, [y](int x, int row, int count, uint16_t ink) {
      std::fill_n(pixels.data() + (row - y) * kWidth + x, count, ink);
    });
    screen.draw(canvas, status, draw);
    send(y, pixels);
  }
}
//! [lcars example]
} // namespace

#if defined(ESP_PLATFORM)
extern "C" void app_main(void) {
  espp::Logger logger({.tag = "LCARS Example", .level = espp::Logger::Verbosity::INFO});
  uint32_t sum = 0;
  // Replace the checksum with a synchronous write to the display.
  picture([&](int, const auto &strip) {
    sum = std::accumulate(strip.begin(), strip.end(), sum,
                          [](uint32_t hash, uint16_t pixel) { return hash * 31 + pixel; });
  });
  logger.info("Frame checksum {:#010x}", sum);
}
#else
int main() {
  FILE *file = std::fopen("lcars.rgb565", "wb");
  if (!file)
    return 1;
  picture([&](int, const auto &strip) {
    std::fwrite(strip.data(), sizeof(uint16_t), strip.size(), file);
  });
  const bool failed = std::ferror(file);
  return std::fclose(file) != 0 || failed;
}
#endif
