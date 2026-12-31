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

#include "render2d_instruments.hpp"

namespace {
using namespace espp::render2d;
constexpr int kWidth = 320, kHeight = 176, kStripHeight = 8;
constexpr uint16_t kBlue = 0x5d5f, kGrey = 0x94f6;
constexpr widgets::Theme kTheme{};
std::array<uint16_t, kWidth * kStripHeight> pixels;
/// Draw one picture and pass each strip to send() before reusing its storage.
void draw(int number, auto send) {
  using namespace instruments;
  // Generate a repeatable set of readings for the host preview and the board.
  const float angle = kTau * number / 48;
  std::array<float, 120> trace;
  std::array<float, 20> bins;
  std::array<uint16_t, 64> zones;
  for (int i = 0; i < 120; i++)
    trace[i] = .5f + .32f * std::sin(i * .13f - angle * 2) + .11f * std::sin(i * .32f + angle);
  for (int i = 0; i < 20; i++)
    bins[i] = .08f + .86f * std::pow(.5f + .5f * std::sin(i * .48f - angle), 3.f);
  for (int i = 0; i < 64; i++) {
    float x = i % 8 - 3.5f - 2 * std::cos(angle), y = i / 8 - 3.5f - 2 * std::sin(angle);
    float d = x * x + y * y;
    zones[i] = d < 2    ? kTheme.highlight
               : d < 5  ? kTheme.accent
               : d < 10 ? kBlue
               : d < 18 ? kTheme.muted
                        : kTheme.grid;
  }

  constexpr PixelPoint contacts[] = {{43, 84}, {84, 80}, {80, 118}, {50, 107}};

  for (int y = 0; y < kHeight; y += kStripHeight) {
    Raster canvas(Rect{0, y, kWidth, kStripHeight}, [y](int x, int row, int count, uint16_t color) {
      std::fill_n(pixels.data() + (row - y) * kWidth + x, count, color);
    });
    canvas.gradient({0, 0, kWidth, kHeight}, 0x0864, 0x1085);
    for (auto r : {Rect{6, 30, 116, 140}, Rect{128, 30, 186, 72}, Rect{128, 105, 110, 65},
                   Rect{244, 105, 70, 65}})
      widgets::Panel{.bounds = r, .radius = 8}.draw(canvas, 0x10e6);
    widgets::indicator(canvas, {264, 12, 7, 7}, true, kTheme);
    //! [instruments example]
    Radar{.center = {64, 98}, .radius = 46}.draw(canvas, angle, kTheme, contacts);
    widgets::Segments{.bounds = {15, 154, 99, 7}, .count = 11, .gap = 2}.draw(canvas, trace[0],
                                                                              kTheme);
    for (int j = 54; j < 98; j += 10)
      canvas.fill({138, j, 166, 1}, kTheme.grid);
    scope(canvas, {138, 50, 166, 46}, trace, kTheme.accent);
    spectrum(canvas, {138, 125, 92, 37}, bins, kTheme);
    Heatmap{.bounds = {259, 125, 40, 40}}.draw(canvas, zones);
    //! [instruments example]
    widgets::Label{.at = {10, 8}, .scale = 2}.draw(canvas, "ESPP", kTheme.text);
    widgets::Label{.at = {69, 12}}.draw(canvas, "INSTRUMENTS  /  01", kGrey);
    widgets::Label{.at = {277, 12}}.draw(canvas, "LIVE", kTheme.accent);
    widgets::Label{.at = {14, 37}}.draw(canvas, "RADAR", kTheme.text);
    widgets::Label{.at = {100, 37}}.draw(canvas, "04", kTheme.highlight);
    widgets::Label{.at = {138, 37}}.draw(canvas, "SIGNAL", kTheme.text);
    widgets::Label{.at = {138, 112}}.draw(canvas, "SPECTRUM", kTheme.text);
    widgets::Label{.at = {254, 112}}.draw(canvas, "DEPTH", kTheme.text);
    send(y, pixels);
  }
}
} // namespace

#if defined(ESP_PLATFORM)
extern "C" void app_main(void) {
  espp::Logger logger({.tag = "Instruments Example", .level = espp::Logger::Verbosity::INFO});
  // Replace this checksum sink with a synchronous LCD write on your board.
  uint32_t sum = 0;
  draw(0, [&](int, const auto &strip) {
    sum = std::accumulate(strip.begin(), strip.end(), sum,
                          [](uint32_t hash, uint16_t pixel) { return hash * 31 + pixel; });
  });
  logger.info("Frame checksum {:#010x}", sum);
}
#else
int main() {
  FILE *file = std::fopen("dashboard.rgb565", "wb");
  if (!file)
    return 1;
  for (int n = 0; n < 48; n++)
    draw(n, [&](int, const auto &strip) {
      std::fwrite(strip.data(), sizeof(uint16_t), strip.size(), file);
    });
  const bool failed = std::ferror(file);
  return std::fclose(file) != 0 || failed;
}
#endif
