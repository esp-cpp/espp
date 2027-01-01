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
constexpr int kWidth = 320, kHeight = 176, kRows = 8;
std::array<uint16_t, kWidth * kRows> pixels{};

//! [console example]
enum class Page { Signal, Power };
enum class Action { Charge };
using Console = lcars::Display<Page, Action>;
constexpr Console::Page kPages[] = {{Page::Signal, "SIGNAL"},
                                    {Page::Power, "POWER", "CHRG", Action::Charge}};

void picture(auto send) {
  Console console({.width = kWidth,
                   .height = kHeight,
                   .pages = kPages,
                   .theme = {.header = 0xfcae, .footer = 0xabdf, .accent = 0x77d9}});
  console.press(lcars::Key::Next);
  const auto request = console.press(lcars::Key::Activate);
  const lcars::Status status{.badge = "PWR",
                             .message = request == Action::Charge ? "CHARGING" : "ON CELL",
                             .action = lcars::Visibility::Disabled};
  Renderer renderer({.width = kWidth, .height = kHeight, .strip_height = kRows});
  renderer.begin();
  console.draw(
      RendererCanvas(renderer), status,
      [](Page page, const auto &canvas, Rect, const lcars::Theme &theme) {
        if (page == Page::Power) {
          const widgets::Theme colors{.accent = theme.accent};
          widgets::Ring{.center = {84, 81}, .radius = 43, .width = 8}.draw(canvas, .76f, colors);
          widgets::Label{.at = {84, 74}, .align = widgets::Align::Center, .scale = 2}.readout(
              canvas, 76, "%", theme.text);
          widgets::Label{.at = {143, 51}, .font = lcars::kPanelFont}.draw(canvas, "CELL 01",
                                                                          theme.header);
          widgets::Segments{.bounds = {143, 76, 143, 14}, .count = 15, .gap = 2}.draw(canvas, .76f,
                                                                                      colors);
          widgets::Label{.at = {143, 101}}.draw(canvas, "USB   /   4.08 V", theme.text);
          widgets::Label{.at = {286, 55}, .align = widgets::Align::Right}.draw(canvas, "PWR-01",
                                                                               theme.footer);
          canvas.fill({143, 115, 110, 3}, theme.muted);
          canvas.fill({256, 115, 30, 3}, theme.header);
        } else {
          widgets::Label{.at = {32, 72}, .scale = 2}.readout(canvas, -42, "DBM", theme.accent);
        }
      });
  for (size_t i = 0; i < renderer.strips(); ++i)
    if (renderer.has_changed(i) && renderer.render(i, pixels))
      send(renderer.first_line(i), pixels);
}
//! [console example]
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
  FILE *file = std::fopen("console.rgb565", "wb");
  if (!file)
    return 1;
  picture([&](int, const auto &strip) {
    std::fwrite(strip.data(), sizeof(uint16_t), strip.size(), file);
  });
  const bool failed = std::ferror(file);
  return std::fclose(file) != 0 || failed;
}
#endif
