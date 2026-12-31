// Same strip renderer on the microcontroller and in the host preview.
#include "instruments.hpp"
#include <array>
#include <cstdio>

namespace {
using namespace espp;
constexpr int demo_width = 320, demo_height = 176, demo_rows = 8;
constexpr uint16_t white = 0xe75e, mint = 0x57d7, amber = 0xfda6, blue = 0x5d5f, grey = 0x94f6;
constexpr widgets::Theme theme{0x19c9, 0x22ec, mint, amber};
std::array<uint16_t, demo_width * demo_rows> demo_pixels;
render2d::Renderer labels({.width = demo_width,
                           .height = demo_height,
                           .strip_height = demo_rows,
                           .max_things = 10,
                           .max_corners = 0,
                           .max_letters = 100,
                           .background = std::nullopt});
void frame(int number, auto send) {
  using namespace instruments;
  float angle = tau * number / 48;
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
    zones[i] = d < 2    ? amber
               : d < 5  ? mint
               : d < 10 ? blue
               : d < 18 ? theme.muted
                        : theme.background;
  }
  labels.begin();
  widgets::label(labels, 10, 8, "ESPP", white, 2);
  widgets::label(labels, 69, 12, "INSTRUMENTS  /  01", grey);
  widgets::label(labels, 277, 12, "LIVE", mint);
  widgets::label(labels, 14, 37, "RADAR", white);
  widgets::label(labels, 100, 37, "04", amber);
  widgets::label(labels, 138, 37, "SIGNAL", white);
  widgets::label(labels, 138, 112, "SPECTRUM", white);
  widgets::label(labels, 254, 112, "DEPTH", white);
  constexpr PixelPoint contacts[] = {{43, 84}, {84, 80}, {80, 118}, {50, 107}};
  for (int y = 0; y < demo_height; y += demo_rows) {
    render2d::Raster c(
        render2d::Rect{0, y, demo_width, demo_rows},
        [y](int x, int row, uint16_t color) { demo_pixels[(row - y) * demo_width + x] = color; });
    c.gradient({0, 0, demo_width, demo_height}, 0x0864, 0x1085);
    for (auto r : {Rect{6, 30, 116, 140}, Rect{128, 30, 186, 72}, Rect{128, 105, 110, 65},
                   Rect{244, 105, 70, 65}})
      widgets::panel(c, r, 8, 0x10e6);
    widgets::indicator(c, {264, 12, 7, 7}, true, theme);
    Radar{64, 98, 46}.draw(c, angle, theme, contacts);
    widgets::segments(c, {15, 154, 99, 7}, 11, 2, trace[0], mint, theme.muted);
    for (int j = 54; j < 98; j += 10)
      c.fill({138, j, 166, 1}, theme.background);
    scope(c, {138, 50, 166, 46}, trace, mint);
    spectrum(c, {138, 125, 92, 37}, bins, theme);
    heatmap(c, {259, 125, 40, 40}, 8, 8, zones);
    labels.render(y / demo_rows, demo_pixels);
    send(y, demo_pixels);
  }
}
} // namespace

#ifdef ESP_PLATFORM
extern "C" void app_main() {
  // Replace this checksum sink with a synchronous LCD write on your board.
  uint32_t sum = 0;
  frame(0, [&](int, const auto &strip) {
    for (auto p : strip)
      sum = sum * 31 + p;
  });
  std::printf("Instrument frame checksum %08lx\n", static_cast<unsigned long>(sum));
}
#else
int main() {
  FILE *file = std::fopen("dashboard.rgb565", "wb");
  if (!file)
    return 1;
  for (int n = 0; n < 48; n++)
    frame(n, [&](int, const auto &strip) { std::fwrite(strip.data(), 2, strip.size(), file); });
  return std::fclose(file);
}
#endif
