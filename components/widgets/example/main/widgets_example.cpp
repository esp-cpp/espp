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

#include "widgets.hpp"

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
void draw(auto send) {
  std::array<float, 160> samples;
  for (size_t i = 0; i < samples.size(); ++i) {
    const float t = static_cast<float>(i);
    samples[i] = .5f + .3f * std::sin(t * .09f) + .12f * std::cos(t * .31f);
  }

  // A transparent background lets the same renderer add text to every strip.
  labels.begin();
  widgets::label(labels, 10, 8, "ESPP", kWhite, 2);
  widgets::label(labels, 69, 12, "WIDGETS  /  01", kGrey);
  widgets::label(labels, 277, 12, "LIVE", kMint);
  widgets::label(labels, 18, 42, "CHARGE", kWhite);
  widgets::readout(labels, 45, 97, 75, "%", kWhite);
  widgets::label(labels, 139, 42, "SIGNAL", kWhite);
  widgets::readout(labels, 253, 42, -42, "DBM", kMint);
  widgets::label(labels, 139, 123, "LEVEL", kWhite);
  widgets::readout(labels, 271, 123, 60, "%", kAmber);

  for (int y = 0; y < kHeight; y += kStripHeight) {
    render2d::Raster canvas(
        render2d::Rect{0, y, kWidth, kStripHeight},
        [y](int x, int row, uint16_t color) { pixels[(row - y) * kWidth + x] = color; });
    canvas.gradient({0, 0, kWidth, kHeight}, 0x0864, 0x1085);
    widgets::indicator(canvas, {264, 12, 7, 7}, true, kTheme);
    widgets::panel(canvas, {6, 30, 116, 140}, 8, 0x10e6);
    widgets::ring(canvas, 64, 100, 34, 6, .75f, kTheme);
    widgets::pill(canvas, {40, 149, 48, 5}, kBlue);
    widgets::panel(canvas, {128, 30, 186, 76}, 8, 0x10e6);
    widgets::sparkline(canvas, {139, 58, 164, 39}, samples, kMint);
    widgets::panel(canvas, {128, 112, 186, 58}, 8, 0x10e6);
    widgets::segments(canvas, {139, 142, 166, 14}, 15, 2, .6f, kAmber, kTheme.muted);
    labels.render(y / kStripHeight, pixels);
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
