#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <numeric>

#if defined(ESP_PLATFORM)
#include "logger.hpp"
#else
#include <cstdio>
#endif

#include "render2d_widgets.hpp"

namespace {
using namespace espp::render2d;
constexpr int kWidth = 320, kHeight = 176, kStripHeight = 8;
constexpr uint16_t kBlue = 0x5d5f, kGrey = 0x94f6;
constexpr widgets::Theme kTheme{};
std::array<uint16_t, kWidth * kStripHeight> pixels;
/// Draw one picture and pass each strip to send() before reusing its storage.
void draw(auto send) {
  std::array<float, 160> samples;
  for (size_t i = 0; i < samples.size(); ++i) {
    const float t = static_cast<float>(i);
    samples[i] = .5f + .3f * std::sin(t * .09f) + .12f * std::cos(t * .31f);
  }

  for (int y = 0; y < kHeight; y += kStripHeight) {
    //! [raster example]
    Raster canvas(Rect{0, y, kWidth, kStripHeight}, [y](int x, int row, int count, uint16_t color) {
      std::fill_n(pixels.data() + (row - y) * kWidth + x, count, color);
    });
    canvas.gradient({0, 0, kWidth, kHeight}, 0x0864, 0x1085);
    //! [raster example]
    widgets::indicator(canvas, {264, 12, 7, 7}, true, kTheme);
    widgets::Panel{.bounds = {6, 30, 116, 140}, .radius = 8}.draw(canvas, 0x10e6);
    //! [widgets example]
    widgets::Ring{.center = {64, 100}, .radius = 34, .width = 6}.draw(canvas, .75f, kTheme);
    widgets::Label{.at = {64, 92}, .align = widgets::Align::Center, .scale = 2}.readout(
        canvas, 75, "%", kTheme.text);
    //! [widgets example]
    widgets::pill(canvas, {40, 149, 48, 5}, kBlue);
    widgets::Panel{.bounds = {128, 30, 186, 76}, .radius = 8}.draw(canvas, 0x10e6);
    widgets::sparkline(canvas, {139, 58, 164, 39}, samples, kTheme.accent);
    widgets::Panel{.bounds = {128, 112, 186, 58}, .radius = 8}.draw(canvas, 0x10e6);
    widgets::Segments{.bounds = {139, 142, 166, 14}, .count = 15, .gap = 2}.draw(
        canvas, .6f, {.accent = kTheme.highlight});
    widgets::Label{.at = {303, 42}, .align = widgets::Align::Right}.readout(canvas, -42, "DBM",
                                                                            kTheme.accent);
    widgets::Label{.at = {303, 123}, .align = widgets::Align::Right}.readout(canvas, 60, "%",
                                                                             kTheme.highlight);
    widgets::Label{.at = {10, 8}, .scale = 2}.draw(canvas, "ESPP", kTheme.text);
    widgets::Label{.at = {69, 12}}.draw(canvas, "WIDGETS  /  01", kGrey);
    widgets::Label{.at = {277, 12}}.draw(canvas, "LIVE", kTheme.accent);
    widgets::Label{.at = {18, 42}}.draw(canvas, "CHARGE", kTheme.text);
    widgets::Label{.at = {139, 42}}.draw(canvas, "SIGNAL", kTheme.text);
    widgets::Label{.at = {139, 123}}.draw(canvas, "LEVEL", kTheme.text);
    send(y, pixels);
  }
}
} // namespace

#if defined(ESP_PLATFORM)
extern "C" void app_main(void) {
  espp::Logger logger({.tag = "Widgets Example", .level = espp::Logger::Verbosity::INFO});
  // Replace this checksum sink with a synchronous LCD write on your board.
  uint32_t sum = 0;
  draw([&](int, const auto &strip) {
    sum = std::accumulate(strip.begin(), strip.end(), sum,
                          [](uint32_t hash, uint16_t pixel) { return hash * 31 + pixel; });
  });
  logger.info("Frame checksum {:#010x}", sum);
}
#else
int main() {
  FILE *file = std::fopen("widgets.rgb565", "wb");
  if (!file)
    return 1;
  draw([&](int, const auto &strip) {
    std::fwrite(strip.data(), sizeof(uint16_t), strip.size(), file);
  });
  const bool failed = std::ferror(file);
  return std::fclose(file) != 0 || failed;
}
#endif
