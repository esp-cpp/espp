#include <doctest/doctest.h>

#include <algorithm>
#include <array>
#include <cmath>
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

TEST_CASE_FIXTURE(RasterFixture, "Sectors match a test of every pixel's angle") {
  std::mt19937 rng(31);
  auto between = [&](int low, int high) {
    return low + static_cast<int>(rng() % static_cast<unsigned>(high - low + 1));
  };
  for (int i = 0; i < 600; ++i) {
    const int x = between(-10, 74), y = between(-10, 74);
    const int radius = between(0, 40), thickness = between(1, 30);
    // Every third pair of rays lies on an axis or a diagonal, where rounding matters most.
    const float start = i % 3 ? between(-900, 900) * .01f : between(-8, 8) * kTau / 8;
    const float sweep = i % 3 ? between(-620, 620) * .01f : between(-7, 7) * kTau / 8;
    if (sweep == 0)
      continue;
    image.fill(0);
    for (int row = 0; row < 64; row += 8)
      surface(image, row, 8).arc(x, y, radius, start, sweep, 9, thickness);
    const double first = sweep < 0 ? double{start} + sweep : double{start};
    const int outer = radius + thickness - 1;
    int wrong = 0;
    for (int row = 0; row < 64; ++row)
      for (int column = 0; column < 64; ++column) {
        const int dx = column - x, dy = row - y, squared = dx * dx + dy * dy;
        bool expected =
            squared <= outer * (outer + 1) && (!radius || squared > radius * (radius - 1));
        if (expected && squared) {
          double turned = std::remainder(std::atan2(double(dy), double(dx)) - first, double{kTau});
          if (turned < 0)
            turned += kTau;
          const double length = std::abs(double{sweep});
          // A pixel on a ray may go either way.
          if (turned < 1e-3 || turned > kTau - 1e-3 || std::abs(turned - length) < 1e-3)
            continue;
          expected = turned < length;
        }
        wrong += expected != (image[row * 64 + column] == 9);
      }
    REQUIRE(wrong == 0);
  }
}

TEST_CASE("Rounding at a pixel on a ray changes no other pixel of its row") {
  // Whether a pixel on a ray belongs to the sector may depend on how a compiler rounds, and that
  // may differ between two places that compute the same: such as with fused multiply-adds on an
  // ESP32-S3. (CMakeLists.txt asks for those here too.) Look for rows where a ray crosses so close
  // to a pixel that this decides, and test only those.
  constexpr int kRadius = 160;
  std::mt19937 rng(33);
  int tested = 0, wrong = 0;
  for (int i = 0; i < 100000; ++i) {
    const float start = static_cast<float>(rng() >> 8) * (kTau / 16777216);
    const float sweep = i % 2 ? .238f : 4.5f;
    const float a = std::cos(start), b = std::sin(start);
    const float u = std::cos(start + sweep), v = std::sin(start + sweep);
    if (std::abs(b) < 1e-3f || std::abs(v) < 1e-3f)
      continue; // The tolerance is a part of a pixel across a ray, and many along a row.
    const auto is_close = [](float column, float slope) {
      return std::abs(column) < kRadius &&
             std::abs(column - std::round(column)) * std::abs(slope) < 2e-5f;
    };
    for (int dy = -kRadius; dy <= kRadius; ++dy) {
      // The tolerance of the two half-planes is 0.0001.
      if (!is_close((a * dy + .0001f) / b, b) && !is_close((u * dy - .0001f) / v, v))
        continue;
      ++tested;
      std::array<uint8_t, 2 * kRadius + 1> drawn{};
      espp::render2d::Raster row(espp::render2d::Rect{-kRadius, dy, 2 * kRadius + 1, 1},
                                 [&drawn](int x, int, int count, uint16_t) {
                                   std::fill_n(drawn.data() + x + kRadius, count, uint8_t{1});
                                 });
      row.arc(0, 0, 0, start, sweep, 9, kRadius + 1);
      int differ = 0;
      for (int dx = -kRadius; dx <= kRadius; ++dx) {
        const float after = a * dy - b * dx, before = v * dx - u * dy;
        const bool expected = dx * dx + dy * dy <= kRadius * (kRadius + 1) &&
                              (i % 2 ? after > 0 && before > 0 : after > 0 || before > 0);
        differ += expected != (drawn[dx + kRadius] != 0);
      }
      wrong += differ > 2; // The pixels on the two rays.
    }
  }
  CHECK(tested > 2000);
  CHECK(wrong == 0);
}

TEST_CASE_FIXTURE(RasterFixture, "Rounded fills and borders match a test of every pixel") {
  std::mt19937 rng(32);
  auto between = [&](int low, int high) {
    return low + static_cast<int>(rng() % static_cast<unsigned>(high - low + 1));
  };
  for (int i = 0; i < 600; ++i) {
    const espp::render2d::Rect r{between(-20, 50), between(-20, 50), between(1, 60),
                                 between(1, 60)};
    const espp::render2d::Radii corners{between(-2, 32), between(-2, 32), between(-2, 32),
                                        between(-2, 32)};
    const int stroke = i % 2 ? between(1, 12) : 0;
    image.fill(0);
    for (int row = 0; row < 64; row += 8)
      surface(image, row, 8).rounded(r, corners, 9, stroke);
    // Inside a rectangle that is smaller by the inset, whose corners keep their centers
    auto inside = [&](int x, int y, int inset) {
      const int dx = std::min(x, r.width - 1 - x), dy = std::min(y, r.height - 1 - y);
      const bool left = x < r.width / 2, top = y < r.height / 2;
      const int radius = std::clamp(top ? (left ? corners.top_left : corners.top_right)
                                        : (left ? corners.bottom_left : corners.bottom_right),
                                    0, std::min(r.width, r.height) / 2);
      if (dx < inset || dy < inset)
        return false;
      if (dx >= radius || dy >= radius)
        return true;
      return std::hypot(radius - dx - .5, radius - dy - .5) <= radius - inset;
    };
    int wrong = 0;
    for (int row = 0; row < 64; ++row)
      for (int column = 0; column < 64; ++column) {
        const int x = column - r.x, y = row - r.y;
        const bool expected = x >= 0 && y >= 0 && x < r.width && y < r.height && inside(x, y, 0) &&
                              (!stroke || !inside(x, y, stroke));
        wrong += expected != (image[row * 64 + column] == 9);
      }
    REQUIRE(wrong == 0);
  }
}

TEST_CASE_FIXTURE(RasterFixture, "Only the visible part of a very large corner is searched") {
  // Most of these rows would take thousands of steps from the edge of the rectangle.
  constexpr int kLarge = 16000;
  auto c = surface(image);
  for (int i = 0; i < 2000; ++i)
    c.rounded({-kLarge + 32, 0, 2 * kLarge, 2 * kLarge}, {kLarge, kLarge, kLarge, kLarge}, 9,
              i % 3);
  CHECK(image[32] == 9);
  image.fill(0);
  c.rounded({-kLarge, -kLarge, 2 * kLarge, 2 * kLarge}, {0, 0, kLarge, 0}, 9);
  CHECK(std::count(image.begin(), image.end(), 9) == 64 * 64);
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

TEST_CASE("Gradients and fills visit only their strip with a move-only callback") {
  struct Sink {
    int &calls;
    explicit Sink(int &n)
        : calls(n) {}
    Sink(Sink &&) = default;
    Sink(const Sink &) = delete;

    void operator()(int x, int row, int count, uint16_t) const {
      CHECK(x == 0);
      CHECK(row == 80 + calls);
      CHECK(count == 320);
      ++calls;
    }
  };
  int calls = 0;
  espp::render2d::Raster c(espp::render2d::Rect{0, 80, 320, 8}, Sink(calls));
  SUBCASE("Gradient") { c.gradient({0, 0, 320, 176}, 0, 0xffff); }
  SUBCASE("Fill") { c.fill({-10, 0, 400, 176}, 2); }
  CHECK(calls == 8);
}
