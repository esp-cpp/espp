#include <doctest/doctest.h>

#include <algorithm>
#include <array>
#include <cstdint>
#include <limits>
#include <numbers>
#include <random>
#include <span>

#include "raster_fixture.hpp"

namespace {
constexpr float kTau = 2 * std::numbers::pi_v<float>;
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
  c.arc(32, 32, 8, 0, -kTau / 4, 7, 2);
  CHECK(image[32 * 64 + 40] == 7);
  CHECK(image[24 * 64 + 32] == 7);
  CHECK(image[40 * 64 + 32] == 0);
  c.arc(32, 32, 4, 0, 3 * kTau / 4, 7, 5);
  CHECK(image[32 * 64 + 32] == 0);
  CHECK(image[36 * 64 + 36] == 7);
  CHECK(image[28 * 64 + 36] == 0);
  c.arc(32, 32, 0, 0, 0, 6, 8);
  CHECK(image[32 * 64 + 32] == 0);
}

TEST_CASE_FIXTURE(RasterFixture,
                  "A filled disk covers exactly the pixel centers inside the outer edge") {
  auto c = surface(image);
  c.arc(32, 32, 0, 0, kTau, 7, 20);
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
  const auto forward = image;
  CHECK(std::count(image.begin(), image.end(), 1) > 0);
  image.fill(0);
  c.line(20, 12, -4, 0, 1);
  CHECK(image == forward);
}

TEST_CASE_FIXTURE(RasterFixture, "Empty clips and invalid arcs make no writes") {
  auto c = surface(image);
  c.clipped({80, 80, 4, 8}).dot(80, 80, 1);
  c.arc(32, 32, -1, 0, kTau, 1);
  c.arc(32, 32, 5, 0, std::numeric_limits<float>::infinity(), 1);
  c.arc(32, 32, 32767, 0, kTau, 1);
  c.arc(32, 32, 5, 0, kTau, 1, 0);
  CHECK(image == Image{});
}

TEST_CASE_FIXTURE(RasterFixture, "Polyline joins adjacent vertices without closing the path") {
  auto c = surface(image);
  constexpr espp::render2d::PixelPoint points[] = {{0, 0}, {4, 0}, {4, 4}};
  c.polyline(points, 9);
  CHECK(std::count(image.begin(), image.end(), 9) == 9);
  CHECK(image[2 * 64 + 2] == 0);
}

TEST_CASE_FIXTURE(RasterFixture, "Clipped lines keep the rounding of a full Bresenham walk") {
  std::mt19937 rng(125);
  auto coordinate = [&] { return static_cast<int>(rng() % 200) - 70; };
  for (int i = 0; i < 2000; ++i) {
    int x = coordinate(), y = coordinate(), a = coordinate(), b = coordinate();
    if (x > a || (x == a && y > b)) {
      std::swap(x, a);
      std::swap(y, b);
    }
    image.fill(0);
    for (int row = 0; row < 64; row += 8)
      surface(image, row, 8).line(a, b, x, y, 9);
    Image expected{};
    const int dx = a - x, dy = -std::abs(b - y), step = y < b ? 1 : -1;
    int error = dx + dy;
    for (;;) {
      if (x >= 0 && x < 64 && y >= 0 && y < 64)
        expected[y * 64 + x] = 9;
      if (x == a && y == b)
        break;
      const int twice = 2 * error;
      if (twice >= dy) {
        error += dy;
        ++x;
      }
      if (twice <= dx) {
        error += dx;
        y += step;
      }
    }
    REQUIRE(image == expected);
  }
}

TEST_CASE_FIXTURE(RasterFixture, "Distant endpoints are clipped before walking the line") {
  constexpr auto low = std::numeric_limits<int>::min(), high = std::numeric_limits<int>::max();
  auto c = surface(image);
  c.line(low, low, high, high, 1);
  CHECK(std::count(image.begin(), image.end(), 1) == 64);
  c.line(5, high, 5, low, 2);
  CHECK(std::count(image.begin(), image.end(), 2) == 64);
  c.line(high, 31, low, 31, 3);
  CHECK(std::count(image.begin(), image.end(), 3) == 64);
}

TEST_CASE("A gradient visits only its strip and does not copy the callback") {
  struct Sink {
    int &calls;
    int &copies;
    Sink(int &n, int &c)
        : calls(n)
        , copies(c) {}
    Sink(const Sink &other)
        : calls(other.calls)
        , copies(other.copies) {
      ++copies;
    }
    void operator()(int x, int row, int count, uint16_t) const {
      CHECK(x == 0);
      CHECK(row == 80 + calls);
      CHECK(count == 320);
      ++calls;
    }
  };
  int calls = 0, copies = 0;
  espp::render2d::Raster c(espp::render2d::Rect{0, 80, 320, 8}, Sink(calls, copies));
  copies = 0;
  c.gradient({0, 0, 320, 176}, 0, 0xffff);
  CHECK(calls == 8);
  calls = 0;
  c.fill({-10, 0, 400, 176}, 2);
  CHECK(calls == 8);
  CHECK(copies == 0);
}
