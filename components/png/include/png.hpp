#pragma once

#include <array>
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
  Unsupported, ///< it is interlaced, or larger than 32767 pixels, or has no palette to give
  Damaged,     ///< it ends too early, or it is not what it was
  NoMemory,    ///< there is not enough for the decoder
  Stopped,     ///< the function that takes the rows said so, or there is none
};

/// @brief Takes a row of a picture.
/// @param y Which one, from 0 at the top. They come one after another.
/// @param pixels Four bytes for each of them: red, green, blue, and how opaque it is. (Or what
///        decode_indices() says.) They are only there during the call.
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

/// @brief The colors of a picture that has a palette.
struct Palette {
  std::array<uint16_t, 256> colors{}; ///< RGB565, and black beyond the last one
  std::array<uint8_t, 256> opacity{}; ///< from 0, not to be seen, to 255
  size_t count{0};                    ///< how many colors there are, 1 to 256
  /// How many of the first ones it takes to have all that are not opaque: 0 if all are.
  size_t opacities{0};
};

/// @brief The palette of a picture. Gray ones of up to 8 bits have one too, of all grays.
/// @param file The file's bytes.
/// @return It, or nothing if the picture has none, or if it is one that cannot be read.
std::optional<Palette> palette(std::span<const uint8_t> file);

/**
 * @brief Decode a picture that has a palette() into the numbers of its colors.
 *
 * As decode(), but a pixel is a byte, and not four. Or it is half of one, if there are no more than
 * 16 colors: then the left one of two is the upper half, and each row begins with a new byte, so
 * that from one to the next it is an even number of pixels.
 *
 * Those are what render2d::Image and render3d::Texture take as `indices`.
 *
 * @param file The file's bytes, which can be in flash.
 * @param row What to do with each row.
 * @param bits How many bits a number has in it: 8 or 4.
 * @return How it went. Result::Unsupported also if it has no palette, or too many colors for 4
 *         bits. With 4 bits Result::Damaged also if a pixel has a number that they cannot say,
 *         though there is no such color.
 */
Result decode_indices(std::span<const uint8_t> file, const RowFunction &row, int bits = 8);
} // namespace png
} // namespace espp
