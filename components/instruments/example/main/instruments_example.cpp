#include <array>
#include <cmath>
#include <cstdint>
#include <numeric>
#include <optional>

#if defined(ESP_PLATFORM)
#include "logger.hpp"
#else
#include <cstdio>
#endif

#include "instruments.hpp"

namespace {
using namespace espp;
constexpr int kWidth = 320, kHeight = 176, kStripHeight = 8;
constexpr uint16_t kWhite = 0xe75e, kMint = 0x57d7, kAmber = 0xfda6, kBlue = 0x5d5f, kGrey = 0x94f6;
constexpr widgets::Theme kTheme{0x19c9, 0x22ec, kMint, kAmber};
std::array<uint16_t, kWidth * kStripHeight> pixels;
render2d::Renderer labels({.width = kWidth,
                           .height = kHeight,
                           .strip_height = kStripHeight,
                           .max_things = 10,
                           .max_corners = 0,
                           .max_letters = 100,
                           .background = std::nullopt});

/// Draw one picture and pass each strip to send() before reusing its storage.
void draw(int number, auto send) {
  using namespace instruments;
  // Generate a repeatable set of readings for the host preview and the board.
  const float angle = tau * number / 48;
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
    zones[i] = d < 2    ? kAmber
               : d < 5  ? kMint
               : d < 10 ? kBlue
               : d < 18 ? kTheme.muted
                        : kTheme.background;
  }

  // Queue text once per picture, then draw it on top of each completed strip.
  labels.begin();
  widgets::label(labels, 10, 8, "ESPP", kWhite, 2);
  widgets::label(labels, 69, 12, "INSTRUMENTS  /  01", kGrey);
  widgets::label(labels, 277, 12, "LIVE", kMint);
  widgets::label(labels, 14, 37, "RADAR", kWhite);
  widgets::label(labels, 100, 37, "04", kAmber);
  widgets::label(labels, 138, 37, "SIGNAL", kWhite);
  widgets::label(labels, 138, 112, "SPECTRUM", kWhite);
  widgets::label(labels, 254, 112, "DEPTH", kWhite);
  constexpr PixelPoint contacts[] = {{43, 84}, {84, 80}, {80, 118}, {50, 107}};

  for (int y = 0; y < kHeight; y += kStripHeight) {
    render2d::Raster c(
        render2d::Rect{0, y, kWidth, kStripHeight},
        [y](int x, int row, uint16_t color) { pixels[(row - y) * kWidth + x] = color; });
    c.gradient({0, 0, kWidth, kHeight}, 0x0864, 0x1085);
    for (auto r : {Rect{6, 30, 116, 140}, Rect{128, 30, 186, 72}, Rect{128, 105, 110, 65},
                   Rect{244, 105, 70, 65}})
      widgets::panel(c, r, 8, 0x10e6);
    widgets::indicator(c, {264, 12, 7, 7}, true, kTheme);
    Radar{64, 98, 46}.draw(c, angle, kTheme, contacts);
    widgets::segments(c, {15, 154, 99, 7}, 11, 2, trace[0], kMint, kTheme.muted);
    for (int j = 54; j < 98; j += 10)
      c.fill({138, j, 166, 1}, kTheme.background);
    scope(c, {138, 50, 166, 46}, trace, kMint);
    spectrum(c, {138, 125, 92, 37}, bins, kTheme);
    heatmap(c, {259, 125, 40, 40}, 8, 8, zones);
    labels.render(y / kStripHeight, pixels);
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
