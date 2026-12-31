#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <numbers>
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

inline constexpr float kTau = 2 * std::numbers::pi_v<float>; ///< One turn in radians.

/// @brief A point in screen coordinates.
struct PixelPoint {
  int x = 0; ///< Column, increasing to the right.
  int y = 0; ///< Row, increasing downwards.
};

/// @brief A rectangle that includes its top and left edges and excludes its bottom and right edges.
struct Rect {
  int x = 0;      ///< First column.
  int y = 0;      ///< First row.
  int width = 0;  ///< Width in pixels.
  int height = 0; ///< Height in pixels.
};

/// @brief What two rectangles have in common.
/// @param a One of them.
/// @param b The other one.
/// @return That part, whose width or height is 0 if there is none.
constexpr Rect intersection(const Rect &a, const Rect &b) {
  const int x = std::max(a.x, b.x), y = std::max(a.y, b.y);
  return {x, y, std::max(0, std::min(a.x + a.width, b.x + b.width) - x),
          std::max(0, std::min(a.y + a.height, b.y + b.height) - y)};
}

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

/// @brief A color between two others.
/// @param from The one at 0.
/// @param to The one at `all`.
/// @param part How far it is from the first to the second, 0 to `all`.
/// @param all How far that is in all, 1 to a million.
/// @return The nearest one that there is, RGB565.
constexpr uint16_t mix(uint16_t from, uint16_t to, int part, int all) {
  const auto between = [&](int shift, int most) {
    return ((from >> shift & most) * (all - part) + (to >> shift & most) * part + all / 2) / all
           << shift;
  };
  return static_cast<uint16_t>(between(11, 31) | between(5, 63) | between(0, 31));
}

/// @brief The colors of an image whose pixels are only the numbers of them.
///
/// It looks at them, so they can be in flash, and have to stay where they are. They may be others
/// in the next picture, also in the same place, as Renderer::has_changed() looks at them. But from
/// draw() until the last strip of a picture is rendered they have to stay as they are.
struct Palette {
  std::span<const uint16_t> colors{}; ///< RGB565: 256 of them, or 16 with Image::bits of 4
  /// How opaque the first of them are, from 0, not to be seen, to 255. The colors for which there
  /// is none are opaque, so those that are not are best the first ones.
  std::span<const uint8_t> opacity{};
};

/// @brief A picture of any size. The pixels stay where they are, such as in flash.
///
/// They are either `pixels`, or `indices` with a `palette`, which take a half or a quarter of the
/// memory, and can be more or less transparent.
struct Image {
  const uint16_t *pixels{nullptr}; ///< RGB565, line by line from the top
  int width{0};                    ///< pixels, up to 32767
  int height{0};                   ///< pixels, up to 32767
  int stride{0}; ///< pixels from one line to the next, or 0 if there are none between
  /// Those of `pixels` that have this color are left out.
  std::optional<uint16_t> transparent{};
  /// Which color of the palette each pixel has, line by line from the top. It counts where there
  /// are no `pixels`.
  const uint8_t *indices{nullptr};
  size_t first{0}; ///< how many others there are in `indices` before the first one
  /// How many bits each of `indices` has: 8, or 4. With 4 there are two pixels in a byte, the left
  /// one in its upper half, and a line can begin with either.
  int bits{8};
  Palette palette{}; ///< the colors of `indices`, all that such a number can say

  /// @brief How many pixels it is from one line to the next.
  constexpr int line() const { return stride != 0 ? stride : width; }
  /// @brief Whether there are pixels, and not too many, and a color for each number.
  constexpr bool is_valid() const {
    const bool indexed = indices != nullptr && (bits == 4 || bits == 8) &&
                         palette.colors.size() >= size_t{1} << bits;
    return (pixels != nullptr || indexed) && width > 0 && height > 0 && width < 32768 &&
           height < 32768 && line() >= width;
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
    const ptrdiff_t place = static_cast<ptrdiff_t>(y) * line() + x;
    Image image = *this;
    if (pixels != nullptr)
      image.pixels += place;
    else
      image.first += static_cast<size_t>(place);
    image.width = part_width;
    image.height = part_height;
    image.stride = line();
    return image;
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
  /// How wide a line along the edge of a shape is drawn, on its inner side, in the world's units.
  /// With 0 all of the shape is. (It does not count for an Arc, a polyline and a text.)
  float outline{0.0f};
};

/// @brief A ring or a disk, or the part of one that is between two angles, such as for a gauge.
struct Arc {
  Vector center{};   ///< where its middle is in the body that has it
  float inner{0.0f}; ///< the radius of the hole in the middle, or 0 if there is none
  float outer{1.0f}; ///< the radius of all of it
  float start{0.0f}; ///< where it begins, clockwise from the right, rad
  float sweep{kTau}; ///< how far it goes on clockwise, or the other way if it is less than 0, rad:
                     ///< a full turn or more is all the way round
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

  /// @brief Whether its sizes make sense, and it has a letter.
  constexpr bool is_valid() const {
    return width > 0 && width <= 64 && height > 0 && height <= 64 &&
           lines.size() >= static_cast<size_t>(height);
  }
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
