#include <doctest/doctest.h>

#include <algorithm>
#include <array>
#include <cstdint>
#include <limits>
#include <numbers>
#include <span>

#include "raster_fixture.hpp"
#include "widgets.hpp"

namespace {
constexpr espp::widgets::Theme colors{1, 2, 3, 4};
} // namespace
using namespace espp;

TEST_CASE_FIXTURE(RasterFixture,
                  "Meters and indicators use the theme and leave gaps between segments") {
  auto c = surface(image);
  widgets::segments(c, {0, 5, 12, 1}, 3, 1, .5f, 6, 7);
  CHECK(image[320] == 6);
  CHECK(image[323] == 0);
  CHECK(image[324] == 6);
  CHECK(image[328] == 7);
  widgets::ring(c, 10, 20, 4, 2, .25f, colors);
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
  render2d::Renderer renderer(
      {.width = 64, .height = 64, .strip_height = 8, .background = std::nullopt});
  renderer.begin();
  CHECK(!widgets::readout(renderer, 0, 0, 42,
                          "abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789",
                          0xffff));
  CHECK(renderer.counts().things == 0);
  REQUIRE(widgets::readout(renderer, 0, 16, -42, "", 0xffff));
  REQUIRE(widgets::readout(renderer, 0, 0, 42, "mm", 0xffff));
  CHECK(renderer.counts().things == 2);
  REQUIRE(renderer.render(0, std::span(image).first(512)));
  CHECK(std::count(image.begin(), image.end(), 0xffff) > 0);
}

TEST_CASE_FIXTURE(RasterFixture, "An empty sample set and invalid meters make no writes") {
  auto c = surface(image);
  widgets::sparkline(c, {0, 0, 32, 8}, {}, 1);
  widgets::segments(c, {0, 0, 32, 8}, 0, 0, 1, 2, 3);
  widgets::segments(c, {0, 0, 32, 8}, 4, -1, 1, 2, 3);
  CHECK(image == Image{});
}
