#include <doctest/doctest.h>

#include <algorithm>
#include <array>
#include <cstdint>
#include <limits>
#include <span>
#include <string>

#include "raster_fixture.hpp"
#include "render2d_widgets.hpp"

namespace {
constexpr espp::render2d::widgets::Theme colors{1, 2, 3, 4};
} // namespace
using namespace espp::render2d;

TEST_CASE_FIXTURE(RasterFixture,
                  "Meters and indicators use the theme and leave gaps between segments") {
  auto c = surface(image);
  const widgets::Segments meter{.bounds = {0, 5, 12, 1}, .count = 3};
  CHECK(meter.draw(c, .5f, {.muted = 7, .accent = 6}));
  CHECK(image[320] == 6);
  CHECK(image[323] == 0);
  CHECK(image[324] == 6);
  CHECK(image[328] == 7);
  widgets::Ring{.center = {10, 20}, .radius = 4, .width = 2}.draw(c, .25f, colors);
  CHECK(image[16 * 64 + 10] == 3);
  CHECK(image[20 * 64 + 6] == 2);
  widgets::indicator(c, {16, 16, 8, 6}, false, colors);
  CHECK(image[19 * 64 + 20] == 2);
  CHECK(image[16 * 64 + 16] == 0);
}

TEST_CASE_FIXTURE(RasterFixture, "A sparkline clamps values and breaks at a missing sample") {
  auto c = surface(image);
  constexpr float gap = std::numeric_limits<float>::quiet_NaN();
  constexpr float trace[] = {-1, gap, 2};
  widgets::sparkline(c, {0, 0, 3, 3}, trace, 3);
  CHECK(image[128] == 3);
  CHECK(image[2] == 3);
  CHECK(std::count(image.begin(), image.end(), 3) == 2);
}

TEST_CASE_FIXTURE(RasterFixture, "Text readouts reject overflow and allow empty units") {

  auto c = surface(image);
  static_assert(Canvas<decltype(c)>);
  constexpr widgets::Label label{.at = {0, 0}};
  CHECK_FALSE(
      label.readout(c, 42, "abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789"));
  CHECK(image == Image{});
  CHECK(label.readout(c, -42));
  CHECK(std::count(image.begin(), image.end(), colors.text) > 0);
  image.fill(0);
  CHECK(label.readout(c, 42, "mm"));
  Image expected{};
  REQUIRE(surface(expected).text(0, 0, "42 mm", colors.text));
  CHECK(image == expected);
}

TEST_CASE_FIXTURE(RasterFixture,
                  "Aligned readouts scale about their anchor and respect draw order") {
  auto c = surface(image);
  for (auto align : {widgets::Align::Center, widgets::Align::Right}) {
    const widgets::Label label{.at = {36, 4}, .align = align, .scale = 2};
    for (int value : {7, 75, 100}) {
      image.fill(0);
      REQUIRE(label.readout(c, value, {}, 9));
      const auto text = std::to_string(value);
      const int width = static_cast<int>(kSmallFont.size_of(text, 2).x());
      Image expected{};
      REQUIRE(surface(expected).text(36 - width / (align == widgets::Align::Center ? 2 : 1), 4,
                                     text, 9, 2));
      CHECK(image == expected);
      c.fill({0, 4, 64, 16}, 0);
      CHECK(image == Image{});
    }
  }
}

TEST_CASE_FIXTURE(RasterFixture,
                  "Custom glyphs use the high bit first, clip, and fall back to the first glyph") {
  constexpr uint8_t rows[] = {0x80, 0x40, 0xc0, 0x00};
  const Font font{.lines = rows, .width = 2, .height = 2, .first = 'A'};
  auto c = surface(image);
  CHECK(c.text(-1, 0, "B\n?", 7, 2, font));
  CHECK(image[0] == 7);
  CHECK(image[2] == 7);
  CHECK(image[3] == 0);
  CHECK(image[4 * 64] == 7);
  CHECK(image[6 * 64] == 0);
  CHECK(image[6 * 64 + 2] == 7);
  CHECK(std::count(image.begin(), image.end(), 7) == 12);
  Image strips{};
  for (int y = 0; y < 64; ++y)
    REQUIRE(surface(strips, y, 1).text(-1, 0, "B\n?", 7, 2, font));
  CHECK(image == strips);
  CHECK_FALSE(c.text(0, 0, "A", 1, 0));
  CHECK_FALSE(c.text(0, 0, "A", 1, 1, Font{}));
}

TEST_CASE_FIXTURE(RasterFixture, "Empty traces and invalid segment layouts make no writes") {
  auto c = surface(image);
  widgets::sparkline(c, {0, 0, 32, 8}, {}, 1);
  for (const auto &meter :
       {widgets::Segments{{0, 0, 32, 8}, 0, 0}, widgets::Segments{{0, 0, 32, 8}, 4, -1},
        widgets::Segments{{0, 0, 3, 8}, 4, 0}, widgets::Segments{{0, 0, 8, 8}, 4, 2}}) {
    CHECK_FALSE(meter.draw(c, 1, colors));
  }
  CHECK(image == Image{});
}

TEST_CASE_FIXTURE(RasterFixture, "Tiny ring values do not light the opposite ray") {
  const widgets::Ring ring{.center = {32, 32}, .radius = 22, .width = 6};
  ring.draw(surface(image), 6e-8f, colors);
  CHECK(std::count(image.begin(), image.end(), colors.accent) == 0);
  CHECK(image[54 * 64 + 32] == colors.muted);
}
