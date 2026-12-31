#include "instruments.hpp"
#include <array>
#include <cstdlib>
#include <limits>
using namespace espp;
static void require(bool ok) {
  if (!ok)
    std::abort();
}

int main() {
  using namespace render2d;
  using namespace instruments;
  constexpr widgets::Theme colors{1, 2, 3, 4};
  std::array<uint16_t, 64 * 64> image{}, strips{};
  auto surface = [](auto &dest, int y, int h) {
    return Raster(Rect{0, y, 64, h}, [&dest, y, h](int x, int row, uint16_t color) {
      require(row >= y && row < y + h && x >= 0 && x < 64);
      dest[row * 64 + x] = color;
    });
  };
  auto c = surface(image, 0, 64);
  c.clipped({-5, 2, 10, 2}).fill({0, 0, 64, 64}, 9);
  require(std::count(image.begin(), image.end(), 9) == 10);
  c.gradient({1, 0, 2, 8}, 0xf800, 0x001f);
  require(image[1] == 0xf800 && image[449] == 0x001f);
  c.rounded({8, 8, 16, 16}, {8, 0, 0, 0}, 6, 2);
  require(image[8 * 64 + 8] == 0 && image[8 * 64 + 23] == 6 && image[16 * 64 + 16] == 0);
  c.arc(32, 32, 8, 0, -tau / 4, 7, 2);
  require(image[32 * 64 + 40] == 7 && image[24 * 64 + 32] == 7 && image[40 * 64 + 32] == 0);
  constexpr uint16_t palette[] = {1, 2, 3, 4};
  require(!heatmap(c, {0, 0, 4, 4}, 3, 2, palette));
  require(heatmap(c, {0, 0, 4, 4}, 2, 2, palette) && image[3 * 64 + 3] == 4);
  require(!heatmap(c, {0, 0, 0, 4}, 2, 2, palette));
  image.fill(0);
  c.arc(32, 32, 0, 0, tau, 7, 20);
  for (int y = 0; y < 64; ++y)
    for (int x = 0; x < 64; ++x) {
      int d = (x - 32) * (x - 32) + (y - 32) * (y - 32);
      require(image[y * 64 + x] == (d <= 19 * 20 ? 7 : 0));
    }
  image.fill(0);
  c.arc(32, 32, 4, 0, 3 * tau / 4, 7, 5);
  require(image[32 * 64 + 32] == 0 && image[36 * 64 + 36] == 7 && image[28 * 64 + 36] == 0);
  c.arc(32, 32, 0, 0, 0, 6, 8);
  require(image[32 * 64 + 32] == 0);
  image.fill(0);
  c.line(-4, 0, 20, 12, 1);
  auto forward = image;
  image.fill(0);
  c.line(20, 12, -4, 0, 1);
  require(image == forward);
  c.line(-32760, 12, 32760, 12, 1);
  require(image[12 * 64 + 63] == 1);
  image.fill(0);
  constexpr float gap = std::numeric_limits<float>::quiet_NaN();
  constexpr float trace[] = {-1, gap, 2};
  scope(c, {0, 0, 3, 3}, trace, 3);
  require(image[128] == 3 && image[2] == 3 && std::count(image.begin(), image.end(), 3) == 2);
  spectrum(c, {1, 0, 0, 4}, trace, colors);
  require(image[1] == 0);
  constexpr float bins[] = {1, 0, gap, .25f};
  spectrum(c, {4, 0, 2, 4}, bins, colors);
  require(image[4] == 4 && image[5] == 0 && image[3 * 64 + 5] == 3);
  widgets::segments(c, {0, 5, 12, 1}, 3, 1, .5f, 6, 7);
  require(image[320] == 6 && image[323] == 0 && image[324] == 6 && image[328] == 7);
  widgets::ring(c, 10, 20, 4, 2, .25f, colors);
  require(image[16 * 64 + 10] == 3 && image[20 * 64 + 6] == 2);
  widgets::indicator(c, {16, 16, 8, 6}, false, colors);
  require(image[19 * 64 + 20] == 2 && image[16 * 64 + 16] == 0);
  compass(c, 32, 32, 12, 0, colors);
  require(image[20 * 64 + 32] == 4 && image[32 * 64 + 44] == 2);
  image.fill(0);
  constexpr PixelPoint points[] = {{12, 14}, {60, 60}};
  Radar{16, 16, 12}.draw(c, 0, colors, points);
  require(image[14 * 64 + 12] == 4 && image[60 * 64 + 60] == 0 && image[16 * 64 + 28] == 4);
  horizon(c, {32, 0, 32, 16}, 0, 0, colors);
  require(image[8 * 64 + 36] == 3 && image[8 * 64 + 48] == 4);
  target(c, 32, 32, 14, 8);
  require(image[46 * 64 + 46] == 8);
  auto demo = [&](const auto &view) {
    constexpr PixelPoint contacts[] = {{21, 27}, {23, 25}};
    constexpr float samples[] = {0, .2f, .9f, .4f, 1};
    Radar{24, 24, 23}.draw(view, .9f, colors, contacts);
    compass(view, 54, 10, 8, .4f, colors);
    horizon(view, {4, 10, 25, 20}, -.3f, .9f, colors);
    view.polyline(contacts, 8);
    scope(view, {0, 32, 64, 16}, samples, 4);
    spectrum(view, {32, 16, 32, 16}, samples, colors);
    target(view, 32, 32, 16, 6);
    widgets::segments(view, {0, 52, 55, 6}, 11, 1, .7f, 1, 2);
    widgets::ring(view, 46, 44, 8, 2, .75f, colors);
    widgets::indicator(view, {0, 0, 9, 6}, true, colors);
  };
  image.fill(0);
  demo(c);
  for (int i = 0; i < 64; i += 8)
    demo(surface(strips, i, 8));
  require(image == strips);
  Renderer renderer({.width = 64, .height = 64, .strip_height = 8, .background = std::nullopt});
  renderer.begin();
  require(!widgets::readout(renderer, 0, 0, 42,
                            "abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789",
                            0xffff));
  require(renderer.counts().things == 0);
  require(widgets::readout(renderer, 0, 16, -42, "", 0xffff));
  require(widgets::readout(renderer, 0, 0, 42, "mm", 0xffff));
  require(renderer.counts().things == 2);
  require(renderer.render(0, std::span(image).first(512)));
  require(std::count(image.begin(), image.end(), 0xffff) > 0);
}
