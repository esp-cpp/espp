#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <optional>
#include <span>

namespace espp {
/// Reads PNG pictures.
namespace png {
/// @brief What there is to know of a picture before it is decoded.
struct Info {
  int width{0};            ///< pixels
  int height{0};           ///< pixels
  bool transparent{false}; ///< whether some of its pixels may be, more or less
};

/// @brief How it went.
enum class Result {
  Good,        ///< there it is, all of it
  NotPng,      ///< the file is of another kind
  Unsupported, ///< it is interlaced, or larger than 32767 pixels
  Damaged,     ///< it ends too early, or it is not what it was
  NoMemory,    ///< there is not enough for the decoder
  Stopped,     ///< the function that takes the rows said so, or there is none
};

/// @brief Takes a row of a picture.
/// @param y Which one, from 0 at the top. They come one after another.
/// @param pixels Four bytes for each of them: red, green, blue, and how opaque it is. They are only
///        there during the call.
/// @return Whether to go on.
using RowFunction = std::function<bool(int y, std::span<const uint8_t> pixels)>;

/// @brief Look at the beginning of a file.
/// @param file The file's bytes; its first 33 are enough, but for whether it is transparent.
/// @return What picture it is, or nothing if it is none.
std::optional<Info> info(std::span<const uint8_t> file);

/**
 * @brief Decode a picture, one row after another.
 *
 * It holds no more of the picture than a few rows, so a large one can go to a display, or be made
 * smaller, where there is no room for all of it. It does need the 32 KB that the format looks back
 * by, or less for a small picture, 4 KB more, and up to 12 bytes for each pixel of a row. It gives
 * them back when it is done.
 *
 * It reads all kinds of pixels: grey, color, with a palette, with 1 to 16 bits (of which it keeps
 * 8), and with more or less transparent ones. It does not read interlaced pictures.
 *
 * What it is given can be anything: a damaged file is told as one, and does no harm. That may show
 * only at its end, so what the rows were used for is worth nothing if the result is not
 * Result::Good. A small file can have a very large picture in it, so look at its info() first
 * where that matters.
 *
 * \section png_ex1 Example
 * \snippet png_example.cpp png example
 *
 * @param file The file's bytes, which can be in flash.
 * @param row What to do with each row.
 * @return How it went.
 */
Result decode(std::span<const uint8_t> file, const RowFunction &row);

/// @brief A color as displays take it: 5 bits of red, 6 of green and 5 of blue.
/// @param pixel The four bytes of a pixel.
/// @return The color, RGB565.
constexpr uint16_t to_rgb565(const uint8_t *pixel) {
  return static_cast<uint16_t>((pixel[0] >> 3) << 11 | (pixel[1] >> 2) << 5 | pixel[2] >> 3);
}
} // namespace png
} // namespace espp
