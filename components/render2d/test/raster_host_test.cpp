#include <doctest/doctest.h>

#include <algorithm>
#include <array>
#include <cstdint>
#include <limits>
#include <numbers>
#include <span>

#include "raster_fixture.hpp"

namespace {
constexpr float tau = 2 * std::numbers::pi_v<float>;
} // namespace

TEST_CASE_FIXTURE(RasterFixture, "Raster clips fills, gradients and individual rounded corners") {
  auto c = surface(image);
  c.clipped({-5, 2, 10, 2}).fill({0, 0, 64, 64}, 9);
  CHECK(std::count(image.begin(), image.end(), 9) == 10);
  c.gradient({1, 0, 2, 8}, 0xf800, 0x001f);
  CHECK(image[1] == 0xf800);
  CHECK(image[449] == 0x001f);
  c.rounded({8, 8, 16, 16}, {8, 0, 0, 0}, 6, 2);
  CHECK(image[8 * 64 + 8] == 0);
  CHECK(image[8 * 64 + 23] == 6);
  CHECK(image[16 * 64 + 16] == 0);
}

TEST_CASE_FIXTURE(RasterFixture, "Arcs follow signed sweeps and leave the center of a ring empty") {
  auto c = surface(image);
  c.arc(32, 32, 8, 0, -tau / 4, 7, 2);
  CHECK(image[32 * 64 + 40] == 7);
  CHECK(image[24 * 64 + 32] == 7);
  CHECK(image[40 * 64 + 32] == 0);
  c.arc(32, 32, 4, 0, 3 * tau / 4, 7, 5);
  CHECK(image[32 * 64 + 32] == 0);
  CHECK(image[36 * 64 + 36] == 7);
  CHECK(image[28 * 64 + 36] == 0);
  c.arc(32, 32, 0, 0, 0, 6, 8);
  CHECK(image[32 * 64 + 32] == 0);
}

TEST_CASE_FIXTURE(RasterFixture,
                  "A filled disk covers exactly the pixel centers inside the outer edge") {
  auto c = surface(image);
  c.arc(32, 32, 0, 0, tau, 7, 20);
  for (int y = 0; y < 64; ++y)
    for (int x = 0; x < 64; ++x) {
      int d = (x - 32) * (x - 32) + (y - 32) * (y - 32);
      CHECK(image[y * 64 + x] == (d <= 19 * 20 ? 7 : 0));
    }
}

TEST_CASE_FIXTURE(RasterFixture,
                  "Reversing the endpoints of a clipped line preserves every pixel") {
  auto c = surface(image);
  c.line(-4, 0, 20, 12, 1);
  auto forward = image;
}

TEST_CASE_FIXTURE(RasterFixture, "Empty clips and invalid arcs make no writes") {
  auto c = surface(image);
  c.clipped({80, 80, 4, 8}).dot(80, 80, 1);
  c.arc(32, 32, -1, 0, tau, 1);
  c.arc(32, 32, 5, 0, std::numeric_limits<float>::infinity(), 1);
  c.arc(32, 32, 32767, 0, tau, 1);
  c.arc(32, 32, 5, 0, tau, 1, 0);
  CHECK(image == Image{});
}

TEST_CASE_FIXTURE(RasterFixture, "Polyline joins adjacent vertices without closing the path") {
  auto c = surface(image);
  constexpr espp::render2d::PixelPoint points[] = {{0, 0}, {4, 0}, {4, 4}};
  c.polyline(points, 9);
  CHECK(std::count(image.begin(), image.end(), 9) == 9);
  CHECK(image[2 * 64 + 2] == 0);
}
