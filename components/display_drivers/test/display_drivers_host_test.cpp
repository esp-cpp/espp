// Host-buildable unit tests for espp::display_drivers' pure helpers. From the
// repository root:
//   ./run_host_tests.sh display_drivers_host_test
//
// No ESP-IDF headers required.

#include <cstddef>
#include <vector>

#include <doctest/doctest.h>

#include "display_region.hpp"

using espp::display_drivers::for_each_fill_chunk;
using espp::display_drivers::Region;

namespace {
std::vector<Region> chunks_of(size_t x, size_t y, size_t width, size_t height, size_t max_pixels) {
  std::vector<Region> chunks;
  for_each_fill_chunk(x, y, width, height, max_pixels,
                      [&](const Region &r) { chunks.push_back(r); });
  return chunks;
}

size_t pixels(const Region &r) {
  return static_cast<size_t>(r.xe - r.xs + 1) * static_cast<size_t>(r.ye - r.ys + 1);
}

// Every pixel of the rectangle is covered by exactly one chunk, no chunk
// reaches outside it, and no chunk exceeds max_pixels.
void check_exact_cover(const std::vector<Region> &chunks, size_t x, size_t y, size_t width,
                       size_t height, size_t max_pixels) {
  std::vector<int> hits(width * height, 0);
  for (const auto &r : chunks) {
    REQUIRE(r.xs <= r.xe);
    REQUIRE(r.ys <= r.ye);
    REQUIRE(r.xs >= static_cast<int>(x));
    REQUIRE(r.ys >= static_cast<int>(y));
    REQUIRE(r.xe < static_cast<int>(x + width));
    REQUIRE(r.ye < static_cast<int>(y + height));
    CHECK(pixels(r) <= max_pixels);
    for (int row = r.ys; row <= r.ye; row++) {
      for (int col = r.xs; col <= r.xe; col++) {
        hits[(row - y) * width + (col - x)]++;
      }
    }
  }
  for (size_t i = 0; i < hits.size(); i++) {
    REQUIRE(hits[i] == 1);
  }
}
} // namespace

TEST_CASE("a region that fits the buffer is a single chunk with inclusive end coordinates") {
  const auto chunks = chunks_of(10, 20, 30, 4, 1024);
  REQUIRE(chunks.size() == 1);
  CHECK(chunks[0].xs == 10);
  CHECK(chunks[0].ys == 20);
  CHECK(chunks[0].xe == 39); // x + width - 1
  CHECK(chunks[0].ye == 23); // y + height - 1
}

TEST_CASE("a full screen is split into bands of whole rows, each its own window") {
  // 240x320 (ST7789) with the 1024-pixel clear buffer: 4 rows per chunk
  const auto chunks = chunks_of(0, 0, 240, 320, 1024);
  REQUIRE(chunks.size() == 80);
  for (size_t i = 0; i < chunks.size(); i++) {
    CHECK(chunks[i].xs == 0);
    CHECK(chunks[i].xe == 239);
    CHECK(chunks[i].ys == static_cast<int>(i * 4));
    CHECK(chunks[i].ye == static_cast<int>(i * 4 + 3));
  }
  check_exact_cover(chunks, 0, 0, 240, 320, 1024);
}

TEST_CASE("the last band holds the remaining rows") {
  // 320 wide: 3 rows per 1024 pixels; 10 rows = 3 + 3 + 3 + 1
  const auto chunks = chunks_of(0, 5, 320, 10, 1024);
  REQUIRE(chunks.size() == 4);
  CHECK(chunks.back().ys == 14);
  CHECK(chunks.back().ye == 14);
  check_exact_cover(chunks, 0, 5, 320, 10, 1024);
}

TEST_CASE("rows wider than the buffer are split into row segments") {
  const auto chunks = chunks_of(3, 7, 2500, 2, 1024);
  // each row: 1024 + 1024 + 452
  REQUIRE(chunks.size() == 6);
  CHECK(chunks[0].xs == 3);
  CHECK(chunks[0].xe == 3 + 1023);
  CHECK(chunks[2].xe == 3 + 2499);
  CHECK(chunks[2].ys == 7);
  CHECK(chunks[2].ye == 7);
  CHECK(chunks[3].ys == 8);
  check_exact_cover(chunks, 3, 7, 2500, 2, 1024);
}

TEST_CASE("various shapes are covered exactly once") {
  const size_t sizes[][2] = {{1, 1},   {1, 3000}, {3000, 1},  {1024, 1}, {1025, 1},
                             {512, 3}, {7, 13},   {128, 128}, {466, 466}};
  for (const auto &s : sizes) {
    for (size_t max_pixels : {1u, 7u, 1024u}) {
      CAPTURE(s[0]);
      CAPTURE(s[1]);
      CAPTURE(max_pixels);
      check_exact_cover(chunks_of(2, 1, s[0], s[1], max_pixels), 2, 1, s[0], s[1], max_pixels);
    }
  }
}

TEST_CASE("an empty region or buffer produces no chunks") {
  CHECK(chunks_of(0, 0, 0, 10, 1024).empty());
  CHECK(chunks_of(0, 0, 10, 0, 1024).empty());
  CHECK(chunks_of(0, 0, 10, 10, 0).empty());
}
