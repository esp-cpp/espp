#pragma once

#include <doctest/doctest.h>

#include <algorithm>
#include <array>
#include <cstdint>

#include "render2d_raster.hpp"

/// Record absolute pixel writes and fail before indexing outside the current strip.
struct RasterFixture {
  using Image = std::array<uint16_t, 64 * 64>;
  Image image{};

  static auto surface(Image &dest, int y = 0, int height = 64) {
    return espp::render2d::Raster(espp::render2d::Rect{0, y, 64, height},
                                  [&dest, y, height](int x, int row, int count, uint16_t color) {
                                    if (row < y || row >= y + height || x < 0 || count <= 0 ||
                                        count > 64 - x)
                                      FAIL("Write outside strip at (" << x << ", " << row << ")");
                                    else
                                      std::fill_n(dest.data() + row * 64 + x, count, color);
                                  });
  }
};
