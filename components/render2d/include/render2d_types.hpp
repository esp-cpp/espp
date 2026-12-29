#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string_view>

#include "collision_shapes.hpp"
#include "vector2d.hpp"

namespace espp {
/// A small 2D renderer that needs no frame buffer.
namespace render2d {
using Vector = Vector2d<float>; ///< a point or a direction: x to the right, y down
/// Where a thing is, and how it is turned: clockwise, as y is down. It is the type that collision
/// uses, so what is drawn at a frame collides there as well.
using Frame = collision::Frame2<float>;

/// @brief The frame of a thing at a place.
/// @param place Where it is.
/// @param angle How far it is turned, clockwise, rad.
/// @return The frame.
inline Frame frame_at(const Vector &place, float angle = 0) {
  return {.origin = place, .along = Vector(std::cos(angle), std::sin(angle))};
}

/// @brief A color as displays take it: 5 bits of red, 6 of green and 5 of blue.
/// @param red Red, 0 to 255.
/// @param green Green, 0 to 255.
/// @param blue Blue, 0 to 255.
/// @return The color, RGB565.
constexpr uint16_t rgb565(uint8_t red, uint8_t green, uint8_t blue) {
  return static_cast<uint16_t>((red >> 3) << 11 | (green >> 2) << 5 | blue >> 3);
}

/// @brief A picture of any size. The pixels stay where they are, such as in flash.
struct Image {
  const uint16_t *pixels{nullptr}; ///< RGB565, line by line from the top
  int width{0};                    ///< pixels, up to 32767
  int height{0};                   ///< pixels, up to 32767
  int stride{0}; ///< pixels from one line to the next, or 0 if there are none between
  /// Pixels of this color are left out.
  std::optional<uint16_t> transparent{};

  /// @brief How many pixels it is from one line to the next.
  constexpr int line() const { return stride != 0 ? stride : width; }
  /// @brief Whether there are pixels, and not too many.
  constexpr bool is_valid() const {
    return pixels != nullptr && width > 0 && height > 0 && width < 32768 && height < 32768 &&
           line() >= width;
  }
  /// @brief A part of it, such as one of the many pictures on a sheet.
  /// @param x Its first column.
  /// @param y Its first line.
  /// @param part_width How many columns.
  /// @param part_height How many lines.
  /// @return The part. One that is not in the image is not valid.
  constexpr Image part(int x, int y, int part_width, int part_height) const {
    if (!is_valid() || x < 0 || y < 0 || part_width < 1 || part_height < 1 ||
        part_width > width - x || part_height > height - y)
      return {};
    return {.pixels = pixels + static_cast<ptrdiff_t>(y) * line() + x,
            .width = part_width,
            .height = part_height,
            .stride = line(),
            .transparent = transparent};
  }
};

/// @brief How an image is drawn.
struct Sprite {
  float scale{1};      ///< how large it is: 2 is twice as wide and high
  bool flip_x{false};  ///< left and right the other way round
  bool flip_y{false};  ///< top and bottom the other way round
  float opacity{1.0f}; ///< from 0, not to be seen, to 1
};

/// @brief How a tile map is drawn.
struct Layer {
  float scale{1};      ///< how large it is: 2 is twice as wide and high
  float opacity{1.0f}; ///< from 0, not to be seen, to 1
};

/// @brief What a shape, a line or a text is drawn with.
struct Paint {
  uint16_t color{0xffff}; ///< RGB565
  float opacity{1.0f};    ///< from 0, not to be seen, to 1
};

/// @brief A large picture that is made of small ones: each number in the map is one of the tiles on
///        a sheet. The map and the sheet stay where they are, such as in flash.
struct TileMap {
  std::span<const uint8_t> tiles{}; ///< which tile, row by row from the top: columns * rows of them
  int columns{0};                   ///< how many tiles there are next to each other
  int rows{0};                      ///< and one below the other
  /// The tiles, side by side and then row by row: number 0 is at the top left.
  Image sheet{};
  int tile_width{16};             ///< pixels
  int tile_height{16};            ///< pixels
  std::optional<uint8_t> empty{}; ///< the number for which there is nothing
  bool repeat{false};             ///< whether it goes on for ever, each way

  /// @brief How wide it is, pixels.
  constexpr int width() const { return columns * tile_width; }
  /// @brief How high it is, pixels.
  constexpr int height() const { return rows * tile_height; }
  /// @brief Whether there are as many numbers as it says, and not too many. (Where a number has no
  ///        tile on the sheet there is nothing.)
  constexpr bool is_valid() const {
    return sheet.is_valid() && columns > 0 && rows > 0 && tile_width > 0 && tile_height > 0 &&
           tile_width <= sheet.width && tile_height <= sheet.height && columns < 32768 &&
           rows < 32768 && int64_t{columns} * tile_width < 32768 &&
           int64_t{rows} * tile_height < 32768 &&
           tiles.size() >= static_cast<size_t>(columns) * static_cast<size_t>(rows);
  }
};

/// @brief A font whose letters are all as wide, up to 8 pixels. Its lines stay where they are, such
///        as in flash.
struct Font {
  /// A byte for each line of a letter, with its leftmost pixel in the highest bit, and one letter
  /// after the other.
  std::span<const uint8_t> lines{};
  int width{0};    ///< from one letter to the next, pixels
  int height{0};   ///< from one line of text to the next, pixels, and bytes for each letter
  char first{' '}; ///< the first letter that it has. For one that it has not it takes this one

  /// @brief How much room a text takes.
  /// @param text The text, which can have several lines.
  /// @param size How large it is written: 2 is twice as wide and high.
  /// @return The width of its longest line and the height of all, pixels.
  Vector size_of(std::string_view text, int size = 1) const {
    size_t longest = 0, lines_of_text = 1, letters = 0;
    for (const char letter : text) {
      if (letter == '\n') {
        lines_of_text++;
        letters = 0;
      } else {
        longest = std::max(longest, ++letters);
      }
    }
    return Vector(static_cast<float>(longest) * static_cast<float>(width * size),
                  static_cast<float>(lines_of_text) * static_cast<float>(height * size));
  }
};

/// @brief Where the scene is seen from.
///
/// As it is at first, one unit of the world is one pixel, and its (0, 0) is the top left corner of
/// the picture.
struct Camera {
  Vector at{};       ///< a place in the world
  Vector on{};       ///< where in the picture that is, pixels from its top left corner
  float zoom{1.0f};  ///< how many pixels one unit of the world has, > 0
  float angle{0.0f}; ///< how far the camera is turned about that place, clockwise, rad

  /// @brief Whether a picture can be made with it.
  bool is_valid() const {
    return zoom > 0 && std::isfinite(zoom) && std::isfinite(angle) &&
           std::isfinite(at.x() + at.y() + on.x() + on.y());
  }
};
} // namespace render2d
} // namespace espp
