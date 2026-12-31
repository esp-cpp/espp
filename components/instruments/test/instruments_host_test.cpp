#include "instruments.hpp"
#include <array>
#include <cstdlib>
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
  require(widgets::readout(renderer, 0, 0, 42, "mm", 0xffff));
  require(renderer.render(0, std::span(image).first(512)));
  require(std::count(image.begin(), image.end(), 0xffff) > 0);
}
