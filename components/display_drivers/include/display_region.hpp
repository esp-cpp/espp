#pragma once

#include <algorithm>
#include <cstddef>

namespace espp {
namespace display_drivers {
/**
 * @brief Common rectangle used by the reusable display-driver base classes.
 * @note The end coordinates are inclusive.
 */
struct Region {
  int xs{0};
  int ys{0};
  int xe{0};
  int ye{0};
};

/**
 * @brief Split a rectangle into chunks of at most @p max_pixels pixels, each
 *        of which is itself a rectangle, in raster order.
 * @details A chunk is a band of whole rows when a row fits in @p max_pixels,
 *          otherwise a segment of one row. Each chunk can then be written as
 *          its own window followed by a memory write (RAMWR) of exactly its
 *          pixels: RAMWR restarts at the window's start, so a rectangle larger
 *          than the pixel buffer cannot be sent as several RAMWRs into one
 *          window.
 * @param x Left column of the rectangle.
 * @param y Top row of the rectangle.
 * @param width Width of the rectangle in pixels (0: nothing to do).
 * @param height Height of the rectangle in pixels (0: nothing to do).
 * @param max_pixels Maximum number of pixels in one chunk (0: nothing to do).
 * @param f Called with each chunk's Region (inclusive end coordinates).
 */
template <typename F>
void for_each_fill_chunk(size_t x, size_t y, size_t width, size_t height, size_t max_pixels,
                         F &&f) {
  if (width == 0 || height == 0 || max_pixels == 0) {
    return;
  }
  const size_t cols_per_chunk = std::min(width, max_pixels);
  const size_t rows_per_chunk = width <= max_pixels ? max_pixels / width : 1;
  for (size_t row = 0; row < height; row += rows_per_chunk) {
    const size_t rows = std::min(rows_per_chunk, height - row);
    for (size_t col = 0; col < width; col += cols_per_chunk) {
      const size_t cols = std::min(cols_per_chunk, width - col);
      f(Region{.xs = static_cast<int>(x + col),
               .ys = static_cast<int>(y + row),
               .xe = static_cast<int>(x + col + cols - 1),
               .ye = static_cast<int>(y + row + rows - 1)});
    }
  }
}
} // namespace display_drivers
} // namespace espp
