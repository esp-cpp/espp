#include <doctest/doctest.h>

#include <algorithm>
#include <array>
#include <cstdint>
#include <limits>
#include <numbers>
#include <span>
#include <vector>

#include "raster_fixture.hpp"
#include "render2d_instruments.hpp"

namespace {
constexpr espp::render2d::widgets::Theme colors{1, 2, 3, 4};
} // namespace
using namespace espp::render2d;
using namespace espp::render2d::instruments;

TEST_CASE_FIXTURE(RasterFixture, "Heat maps check dimensions and preserve row-major order") {
  auto c = surface(image);
  constexpr uint16_t palette[] = {1, 2, 3, 4};
  Heatmap map{.bounds = {0, 0, 4, 4}, .columns = 3, .rows = 2};
  CHECK_FALSE(map.draw(c, palette));
  map.columns = 2;
  CHECK(map.draw(c, palette));
  CHECK(image[3 * 64 + 3] == 4);
  map.bounds.width = 1;
  CHECK_FALSE(map.draw(c, palette));
  map.bounds.width = 0;
  CHECK_FALSE(map.draw(c, palette));
}

TEST_CASE_FIXTURE(RasterFixture, "Scopes skip gaps and spectra preserve peaks in narrow columns") {
  auto c = surface(image);
  constexpr float gap = std::numeric_limits<float>::quiet_NaN();
  constexpr float trace[] = {-1, gap, 2};
  scope(c, {0, 0, 3, 3}, trace, 3);
  CHECK(image[128] == 3);
  CHECK(image[2] == 3);
  CHECK(std::count(image.begin(), image.end(), 3) == 2);
  CHECK_FALSE(spectrum(c, {1, 0, 0, 4}, trace, colors));
  CHECK(image[1] == 0);
  constexpr float bins[] = {1, 0, gap, .25f};
  CHECK(spectrum(c, {4, 0, 2, 4}, bins, colors));
  CHECK(image[4] == 4);
  CHECK(image[5] == 0);
  CHECK(image[3 * 64 + 5] == 3);
}

TEST_CASE_FIXTURE(RasterFixture,
                  "Compass, radar and horizon place their marks in screen coordinates") {
  auto c = surface(image);
  Compass{.center = {32, 32}, .radius = 12}.draw(c, 0, colors);
  CHECK(image[20 * 64 + 32] == 4);
  CHECK(image[32 * 64 + 44] == 2);
  image.fill(0);
  constexpr PixelPoint points[] = {{12, 14}, {60, 60}};
  Radar{.center = {16, 16}, .radius = 12}.draw(c, 0, colors, points);
  CHECK(image[14 * 64 + 12] == 4);
  CHECK(image[60 * 64 + 60] == 0);
  CHECK(image[16 * 64 + 28] == 4);
  Horizon{.bounds = {32, 0, 32, 16}}.draw(c, 0, 0, colors);
  CHECK(image[8 * 64 + 36] == 3);
  CHECK(image[8 * 64 + 48] == 4);
  Target{.center = {32, 32}, .radius = 14}.draw(c, 8);
  CHECK(image[46 * 64 + 46] == 8);
}

TEST_CASE_FIXTURE(RasterFixture,
                  "Strip rendering matches the whole instrument panel pixel for pixel") {
  auto c = surface(image);
  Image strips{};
  auto demo = [&](const auto &view) {
    constexpr PixelPoint contacts[] = {{21, 27}, {23, 25}};
    constexpr float samples[] = {0, .2f, .9f, .4f, 1};
    Radar{.center = {24, 24}, .radius = 23}.draw(view, .9f, colors, contacts);
    Compass{.center = {54, 10}, .radius = 8}.draw(view, .4f, colors);
    Horizon{.bounds = {4, 10, 25, 20}}.draw(view, -.3f, .9f, colors);
    view.polyline(contacts, 8);
    scope(view, {0, 32, 64, 16}, samples, 4);
    spectrum(view, {32, 16, 32, 16}, samples, colors);
    Target{.center = {32, 32}, .radius = 16}.draw(view, 6);
    widgets::Segments{.bounds = {0, 52, 55, 6}, .count = 11}.draw(view, .7f,
                                                                  {.muted = 2, .accent = 1});
    widgets::Ring{.center = {46, 44}, .radius = 8, .width = 2}.draw(view, .75f, colors);
    widgets::Label{.at = {12, 6}}.readout(view, 25, "C", colors.text);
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
  Horizon{.bounds = {0, 0, 32, 32}}.draw(c, gap, 0, colors);
  Horizon{.bounds = {0, 0, 32, 32}}.draw(c, 0, gap, colors);
  CHECK_FALSE(spectrum(c, {0, 0, 32, 32}, {}, colors));
  Radar{.center = {8, 8}, .radius = 0}.draw(c, 0, colors);
  CHECK(image == Image{});
}

TEST_CASE_FIXTURE(RasterFixture,
                  "Pitch remains perpendicular at a quarter turn and intermediate rolls") {
  const Horizon horizon{.bounds = {-8, -8, 81, 81}};
  for (float pitch : {-.5f, .5f}) {
    for (float angle : {0.f, kTau / 8, kTau * 80 / 360, kTau / 4}) {
      image.fill(0);
      horizon.draw(surface(image), pitch, angle, colors);
      int count = 0;
      for (int y = 0; y < 64; ++y)
        for (int x = 0; x < 64; ++x)
          if (image[y * 64 + x] == colors.accent) {
            ++count;
            const float normal = (y - 32) * std::cos(angle) - (x - 32) * std::sin(angle);
            CHECK(std::abs(normal - pitch * 40) < 1.5f);
          }
      CHECK(count > 20);
      if (angle == kTau / 4)
        CHECK(image[32 * 64 + (pitch > 0 ? 12 : 52)] == colors.accent);
    }
  }
}

TEST_CASE_FIXTURE(RasterFixture, "The horizon stays visible at full pitch") {
  for (int height : {20, 21})
    for (float pitch : {-3.f, -1.f, 1.f, 3.f}) {
      image.fill(0);
      Horizon{.bounds = {4, 10, 40, height}}.draw(surface(image), pitch, 0, colors);
      CHECK(std::count(image.begin(), image.end(), colors.accent) == 40);
      const int edge = pitch > 0 ? 10 + height - 1 : 10;
      CHECK(image[edge * 64 + 4] == colors.accent);
    }
}

TEST_CASE_FIXTURE(RasterFixture, "A level horizon goes through its center mark") {
  for (int height : {20, 21})
    for (float roll : {0.f, kTau / 2}) {
      image.fill(0);
      Horizon{.bounds = {4, 10, 40, height}, .marker = 0}.draw(surface(image), 0, roll, colors);
      const int row = 10 + height / 2;
      CHECK(std::count(image.begin(), image.end(), colors.accent) == 39);
      CHECK(image[row * 64 + 4] == colors.accent);
      CHECK(image[row * 64 + 24] == colors.highlight);
    }
}

TEST_CASE_FIXTURE(RasterFixture, "A target reaches equally far in each direction") {
  for (int width : {1, 2, 5}) {
    image.fill(0);
    Target{.center = {32, 32}, .radius = 16, .arm = 9, .width = width}.draw(surface(image), 8);
    int wrong = 0;
    for (int y = 1; y < 64; ++y)
      for (int x = 1; x < 64; ++x) {
        const int dx = std::abs(x - 32), dy = std::abs(y - 32);
        const bool expected =
            std::max(dx, dy) <= 16 && std::min(dx, dy) > 16 - 9 && std::max(dx, dy) > 16 - width;
        wrong += expected != (image[y * 64 + x] == 8);
      }
    CHECK(wrong == 0);
  }
}

TEST_CASE_FIXTURE(RasterFixture, "The needle tip rounds to the nearest pixel") {
  Needle{.pivot = {32, 32}, .length = 8}.draw(surface(image), kTau / 8, 9);
  CHECK(image[38 * 64 + 38] == 9);
}

TEST_CASE_FIXTURE(RasterFixture, "The leading edge of a sweep is unbroken from the center") {
  for (int radius : {6, 12, 31})
    for (int step = 0; step < 32; ++step) {
      const float angle = step * kTau / 32 + .05f;
      image.fill(0);
      Radar{.center = {32, 32}, .radius = radius}.draw(surface(image), angle, colors);
      Image edge{};
      Needle{.pivot = {32, 32}, .length = radius}.draw(surface(edge), angle, 1);
      int missing = 0;
      for (size_t i = 0; i < edge.size(); ++i)
        missing += edge[i] && image[i] != colors.highlight;
      REQUIRE(missing == 0);
    }
}

TEST_CASE("The outer half of each radar sweep is solid at multiple radii") {
  for (int radius : {46, 110, 160}) {
    const int side = 2 * radius + 1;
    std::vector<uint16_t> pixels(side * side);
    Raster canvas(Rect{0, 0, side, side}, [&](int x, int y, int count, uint16_t color) {
      std::fill_n(pixels.data() + y * side + x, count, color);
    });
    const Radar radar{.center = {radius, radius}, .radius = radius};
    for (float angle : {0.f, 1.f, 3.2f, 5.95f}) {
      std::fill(pixels.begin(), pixels.end(), 0);
      radar.draw(canvas, angle, colors);
      int checked = 0;
      for (int y = -radius; y <= radius; ++y)
        for (int x = -radius; x <= radius; ++x) {
          const int squared = x * x + y * y;
          if (squared < radius * radius / 4 || squared > radius * radius)
            continue;
          const auto delta = std::remainder(angle - std::atan2(float(y), float(x)), kTau);
          if (delta < 0.0001f || delta > .5099f)
            continue;
          const auto ink = pixels[(y + radius) * side + x + radius];
          REQUIRE(ink >= colors.muted);
          ++checked;
        }
      CHECK(checked > radius * radius / 6);
    }
  }
}
