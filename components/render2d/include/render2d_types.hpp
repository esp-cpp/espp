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

/// @brief A letter of a font whose letters are not all as wide.
///
/// Its pixels can reach beyond its place, over those of the letters beside it. But what is above or
/// below its line of text is not drawn, and a Renderer leaves out what is left or right of the room
/// that the whole text takes: see Font::size_of().
struct Glyph {
  uint32_t start{0};  ///< where its pixels begin in Font::lines
  uint8_t advance{0}; ///< from this letter to the next one, pixels
  int8_t left{0};     ///< from the letter's left edge to its first pixels
  int16_t top{0};     ///< from the top of the line of text to its first pixels
  uint8_t width{0};   ///< of its pixels. Each line of them begins with a byte of its own
  uint8_t height{0};  ///< of its pixels
};

/// @brief A font. What it looks at stays where it is, such as in flash.
///
/// Either its letters are all as wide, up to 8 pixels, with a bit for each pixel: then it needs
/// only `lines`, `width`, `height` and `first`, and each byte of a text is a letter. Or it has
/// `glyphs`, each of its own size. Then a text is UTF-8, and with more than one bit for a pixel its
/// edges are smooth.
struct Font {
  /// The pixels of the letters, the leftmost one of a line in the highest bits. Without `glyphs` it
  /// is a byte for each line of a letter, and one letter after the other.
  std::span<const uint8_t> lines{};
  int width{0};    ///< from one letter to the next, pixels. (With `glyphs` they say it)
  int height{0};   ///< from one line of text to the next, pixels
  char first{' '}; ///< the first of the letters that follow each other. For one that it has not it
                   ///< takes the first one that it has
  int bits{1};     ///< for each pixel: 1, or with `glyphs` also 2 or 4, how much of it is covered
  std::span<const Glyph> glyphs{};  ///< the letters from `first` on, and then those of `more`
  std::span<const char16_t> more{}; ///< which letters the last of the glyphs are, in rising order

  /// A letter as it is drawn, in pixels of the font.
  struct Letter {
    const uint8_t *lines{nullptr}; ///< its pixels
    int stride{0};                 ///< bytes for each line of them
    int bits{1};                   ///< for each pixel
    int left{0}, top{0};           ///< where they begin in the letter
    int width{0}, height{0};       ///< how many there are
    int advance{0};                ///< from this letter to the next one

    /// @brief How much of a pixel is covered, from 0 to 1, 3 or 15 with 1, 2 or 4 bits.
    constexpr int at(int column, int row) const {
      const int place = column * bits;
      return lines[row * stride + (place >> 3)] >> (8 - bits - (place & 7)) & ((1 << bits) - 1);
    }
    /// @brief Find the pixels next to each other in a line that are alike.
    /// @param row The line.
    /// @param from The first pixel to look at.
    /// @param to The one behind the last one, up to `width`.
    /// @param look What to make of how much a pixel is covered: 0 if it is not seen.
    /// @param run Called with the first pixel, how many there are, and what look() has made of
    /// them.
    template <typename Look, typename Run>
    constexpr void each_run(int row, int from, int to, const Look &look, const Run &run) const {
      if (from >= to)
        return;
      const uint8_t *next = lines + row * stride + (from * bits >> 3);
      const int skipped = from * bits & 7, in_a_byte = 8 >> (bits >> 1);
      uint32_t parts = static_cast<uint32_t>(*next) << skipped & 0xffU; // the rest of a byte
      int start = from, before = 0;
      for (int column = from, end = from + ((8 - skipped) >> (bits >> 1));;) {
        end = std::min(end, to);
        while (column < end) {
          if (parts == 0 && before == 0) // most of a line is empty
            break;
          const int now = look(static_cast<int>(parts >> (8 - bits)));
          if (now != before) {
            if (before != 0)
              run(start, column - start, before);
            start = column;
            before = now;
          }
          parts = parts << bits & 0xffU;
          column++;
        }
        column = end;
        if (column >= to)
          break;
        parts = *++next;
        end += in_a_byte;
      }
      if (before != 0)
        run(start, to - start, before);
    }
  };

  /// @brief Whether its sizes make sense, and it has a letter.
  constexpr bool is_valid() const {
    if (!glyphs.empty())
      return height > 0 && height <= 255 && (bits == 1 || bits == 2 || bits == 4) &&
             more.size() <= glyphs.size();
    return width > 0 && width <= 64 && height > 0 && height <= 64 && bits == 1 &&
           lines.size() >= static_cast<size_t>(height);
  }
  /// @brief Take the first letter from a text.
  /// @param text The text, which is not empty. It begins with the next letter then.
  /// @return The letter: a byte, or with `glyphs` what it is in Unicode. A byte that does not
  /// belong
  ///         to one in UTF-8 is a letter of its own.
  constexpr char32_t take(std::string_view &text) const {
    char32_t code = static_cast<uint8_t>(text.front());
    size_t bytes = 1;
    if (code >= 0xc2 && code < 0xf5 && !glyphs.empty()) {
      const size_t wanted = code < 0xe0 ? 2 : code < 0xf0 ? 3 : 4;
      char32_t all = code & (0x7fU >> wanted);
      while (bytes < wanted && bytes < text.size() &&
             (static_cast<uint8_t>(text[bytes]) & 0xc0U) == 0x80)
        all = all << 6 | (static_cast<uint8_t>(text[bytes++]) & 0x3fU);
      if (bytes == wanted && all >= (wanted == 3 ? 0x800U : wanted == 4 ? 0x10000U : 0x80U))
        code = all;
      else
        bytes = 1;
    }
    text.remove_prefix(bytes);
    return code;
  }
  /// @brief A letter of the font, or its first one if it has not got that. The font is_valid().
  /// @param code The letter, as from take().
  constexpr Letter letter(char32_t code) const {
    const char32_t number = code - static_cast<uint8_t>(first); // (very large if it is before that)
    if (glyphs.empty()) {
      const auto rows = static_cast<size_t>(height);
      const size_t start = number * rows; // (not too large for 32 bits: see is_valid() and take())
      return {.lines = lines.data() + (number < 256 && start + rows <= lines.size() ? start : 0),
              .stride = 1,
              .width = std::min(width, 8),
              .height = height,
              .advance = width};
    }
    const Glyph &glyph = glyphs[index_of(code, number)];
    const int stride = (glyph.width * bits + 7) / 8;
    const bool is_there = glyph.start <= lines.size() &&
                          static_cast<size_t>(stride * glyph.height) <= lines.size() - glyph.start;
    return {.lines = lines.data() + (is_there ? glyph.start : 0),
            .stride = stride,
            .bits = bits,
            .left = glyph.left,
            .top = glyph.top,
            .width = glyph.width,
            .height = is_there ? glyph.height : 0,
            .advance = glyph.advance};
  }
  /// @brief Which bits of a line of a letter without `glyphs` are in view.
  /// @param x Where the letter is.
  /// @param left The first pixel in view.
  /// @param right The one behind the last one, more than x.
  constexpr uint32_t bits_in_view(int x, int left, int right) const {
    uint32_t seen = 0xff00U >> std::min({width, 8, right - x}) & 0xffU;
    if (x < left)
      seen = left - x < 8 ? seen & 0xffU >> (left - x) : 0;
    return seen;
  }
  /// @brief Go through the letters of a text that may be in view. The font is_valid().
  /// @param text The text, which can have several lines.
  /// @param x Where it begins, in pixels of the picture.
  /// @param y Its top.
  /// @param size How large it is written: 2 is twice as wide and high.
  /// @param view What is to be seen of the picture. Nothing is, if it is empty.
  /// @param draw Called with each letter(), as from take(), and where it is: x and y. It returns
  /// how
  ///        far it is from there to the next one, pixels of the picture.
  template <typename Draw>
  constexpr void each_letter(std::string_view text, int x, int y, int size, const Rect &view,
                             const Draw &draw) const {
    if (view.width < 1)
      return;
    const int line_height = height * size;
    // a letter that begins right of what is seen can still reach back into it
    const int right = view.x + view.width + (glyphs.empty() ? 0 : 128 * size);
    int at = x;
    while (!text.empty() && y < view.y + view.height) {
      if (y + line_height <= view.y || at >= right) { // no more of this line is seen
        const size_t end = text.find('\n');
        if (end == std::string_view::npos)
          return;
        text.remove_prefix(end + 1);
      } else if (const char32_t code = take(text); code != '\n') {
        at += draw(code, at, y);
        continue;
      }
      y += line_height;
      at = x;
    }
  }
  /// @brief How much room a text takes.
  /// @param text The text, which can have several lines.
  /// @param size How large it is written: 2 is twice as wide and high.
  /// @return The width of its longest line and the height of all, pixels.
  Vector size_of(std::string_view text, int size = 1) const {
    size_t longest = 0, lines_of_text = 1, now = 0;
    while (!text.empty()) {
      const char32_t code = take(text);
      if (code == '\n') {
        lines_of_text++;
        now = 0;
      } else {
        now += glyphs.empty() ? static_cast<size_t>(width)
                              : glyphs[index_of(code, code - static_cast<uint8_t>(first))].advance;
        longest = std::max(longest, now);
      }
    }
    return Vector(static_cast<float>(longest) * static_cast<float>(size),
                  static_cast<float>(lines_of_text) * static_cast<float>(height * size));
  }

private:
  /// Which of the glyphs a letter is.
  constexpr size_t index_of(char32_t code, char32_t number) const {
    const size_t in_a_row = glyphs.size() - more.size();
    if (number < in_a_row)
      return number;
    const auto short_code = static_cast<char16_t>(code);
    const auto found = std::lower_bound(more.begin(), more.end(), short_code);
    return found != more.end() && *found == short_code && code <= 0xffff
               ? in_a_row + static_cast<size_t>(found - more.begin())
               : 0;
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
