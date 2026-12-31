#include <doctest/doctest.h>

#include <algorithm>
#include <array>
#include <cstdint>
#include <limits>
#include <numbers>
#include <span>

#include "instruments.hpp"
#include "raster_fixture.hpp"

namespace {
constexpr espp::widgets::Theme colors{1, 2, 3, 4};
} // namespace
using namespace espp;
using namespace espp::instruments;

TEST_CASE_FIXTURE(RasterFixture, "Heat maps check dimensions and preserve row-major order") {
  auto c = surface(image);
  constexpr uint16_t palette[] = {1, 2, 3, 4};
  CHECK(!heatmap(c, {0, 0, 4, 4}, 3, 2, palette));
  CHECK(heatmap(c, {0, 0, 4, 4}, 2, 2, palette));
  CHECK(image[3 * 64 + 3] == 4);
  CHECK(!heatmap(c, {0, 0, 0, 4}, 2, 2, palette));
}

TEST_CASE_FIXTURE(RasterFixture, "Scopes skip gaps and spectra preserve peaks in narrow columns") {
  auto c = surface(image);
  constexpr float gap = std::numeric_limits<float>::quiet_NaN();
  constexpr float trace[] = {-1, gap, 2};
  scope(c, {0, 0, 3, 3}, trace, 3);
  CHECK(image[128] == 3);
  CHECK(image[2] == 3);
  CHECK(std::count(image.begin(), image.end(), 3) == 2);
  spectrum(c, {1, 0, 0, 4}, trace, colors);
  CHECK(image[1] == 0);
  constexpr float bins[] = {1, 0, gap, .25f};
  spectrum(c, {4, 0, 2, 4}, bins, colors);
  CHECK(image[4] == 4);
  CHECK(image[5] == 0);
  CHECK(image[3 * 64 + 5] == 3);
}

TEST_CASE_FIXTURE(RasterFixture,
                  "Compass, radar and horizon place their marks in screen coordinates") {
  auto c = surface(image);
  compass(c, 32, 32, 12, 0, colors);
  CHECK(image[20 * 64 + 32] == 4);
  CHECK(image[32 * 64 + 44] == 2);
  image.fill(0);
  constexpr PixelPoint points[] = {{12, 14}, {60, 60}};
  Radar{16, 16, 12}.draw(c, 0, colors, points);
  CHECK(image[14 * 64 + 12] == 4);
  CHECK(image[60 * 64 + 60] == 0);
  CHECK(image[16 * 64 + 28] == 4);
  horizon(c, {32, 0, 32, 16}, 0, 0, colors);
  CHECK(image[8 * 64 + 36] == 3);
  CHECK(image[8 * 64 + 48] == 4);
  target(c, 32, 32, 14, 8);
  CHECK(image[46 * 64 + 46] == 8);
}

TEST_CASE_FIXTURE(RasterFixture,
                  "Strip rendering matches the whole instrument panel pixel for pixel") {
  auto c = surface(image);
  Image strips{};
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
  demo(c);
  for (int i = 0; i < 64; i += 8)
    demo(surface(strips, i, 8));
  CHECK(image == strips);
}

TEST_CASE_FIXTURE(RasterFixture, "Non-finite attitude and empty data are ignored") {
  auto c = surface(image);
  constexpr float gap = std::numeric_limits<float>::quiet_NaN();
  horizon(c, {0, 0, 32, 32}, gap, 0, colors);
  horizon(c, {0, 0, 32, 32}, 0, gap, colors);
  spectrum(c, {0, 0, 32, 32}, {}, colors);
  Radar{8, 8, 0}.draw(c, 0, colors);
  CHECK(image == Image{});
}
