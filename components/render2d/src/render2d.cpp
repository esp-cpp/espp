#include "render2d.hpp"

#include <algorithm>
#include <bit>
#include <cstring>
#include <limits>
#include <numeric>
#include <type_traits>
#include <variant>

using namespace espp::render2d;
using espp::detail::Checksum;

namespace {
constexpr int kMostPixels = 2048;   // each way
constexpr size_t kMostCorners = 16; // (each takes 80 bytes of stack in render())
/// How many steps there are from nothing to a color that covers what is behind it.
constexpr uint32_t kFull = 32;
/// How far from the edge of a shape the middle of a pixel is that has just so much of it that it is
/// seen.
constexpr float kSeen = 0.5f - 0.5f / static_cast<float>(kFull);
/// Where something is further from the picture than this it is not drawn: its edges would not be
/// known well enough.
constexpr float kFarBeside = 1e6f;

#if defined(__GNUC__)
typedef uint32_t __attribute__((__may_alias__)) TwoPixels; // (clang takes it only like that)
#define ESPP_RENDER2D_NOINLINE __attribute__((noinline))   // a loop needs the registers for itself
// (A call stores all floats that are still needed, on an ESP32)
#define ESPP_RENDER2D_INLINE __attribute__((always_inline)) inline
#else
using TwoPixels = uint32_t;
#define ESPP_RENDER2D_NOINLINE
#define ESPP_RENDER2D_INLINE inline
#endif

/// The next whole number that is not above it. (std::floor() is a call on some microcontrollers.)
ESPP_RENDER2D_INLINE int whole(float v) {
  const int cut = static_cast<int>(v);
  return cut - (v < static_cast<float>(cut) ? 1 : 0);
}
/// The first pixel whose middle is not before a place.
ESPP_RENDER2D_INLINE int first_pixel(float place) { return -whole(0.5f - place); }

/// 1 / the square root of what is more than 0, to 1/100000 of itself: a call takes several times as
/// long on an ESP32.
ESPP_RENDER2D_INLINE float one_over_root(float v) {
  float inverse = std::bit_cast<float>(0x5f3759df - (std::bit_cast<uint32_t>(v) >> 1));
  for (int step = 0; step < 2; step++)
    inverse *= 1.5f - 0.5f * v * inverse * inverse;
  return inverse;
}
ESPP_RENDER2D_INLINE float root(float v) { return v > 1e-12f ? v * one_over_root(v) : 0; }

inline uint32_t to_weight(float part) {
  return part > 0 ? static_cast<uint32_t>(std::min(part, 1.0f) * static_cast<float>(kFull) + 0.5f)
                  : 0;
}

/// With 16 bits below the whole number. One that does not fit is as large as can be.
ESPP_RENDER2D_INLINE int32_t to_fixed(float v) {
  const float steps = v * 65536.0f;
  return steps > -2147483520.0f && steps < 2147483520.0f ? static_cast<int32_t>(steps)
                                                         : (steps > 0 ? 2147483520 : -2147483520);
}

inline int32_t nearest_fixed(float v) { return to_fixed(v + (v < 0 ? -0.5f : 0.5f) / 65536.0f); }

/// The colors of a pixel with room between them, so that all can be multiplied at once.
constexpr uint32_t kSpread = 0x07e0f81f;
inline uint32_t spread(uint16_t color) {
  return (color | static_cast<uint32_t>(color) << 16) & kSpread;
}
inline uint16_t together(uint32_t colors) { return static_cast<uint16_t>(colors | colors >> 16); }
/// A color over another one, `weight` of kFull.
inline uint16_t blend(uint32_t over, uint16_t under, uint32_t weight) {
  const uint32_t below = spread(under);
  return together((below + ((over - below) * weight >> 5)) & kSpread);
}

/// Pixels next to each other, all of one color.
ESPP_RENDER2D_NOINLINE void fill(uint16_t *to, int count, uint16_t color, uint32_t weight) {
  if (count <= 0)
    return;
  if (weight < kFull) {
    const uint32_t over = spread(color) * weight, rest = kFull - weight;
    for (const uint16_t *const end = to + count; to != end; to++)
      *to = together(((spread(*to) * rest + over) >> 5) & kSpread);
    return;
  }
  if (reinterpret_cast<uintptr_t>(to) % sizeof(TwoPixels) != 0) {
    *to++ = color;
    count--;
  }
  auto *two = reinterpret_cast<TwoPixels *>(to);
  const uint32_t both = color | static_cast<uint32_t>(color) << 16;
  int left = count / 2;
  for (; left >= 4; left -= 4, two += 4)
    two[0] = two[1] = two[2] = two[3] = both;
  for (; left > 0; left--)
    *two++ = both;
  if (count % 2 != 0)
    to[count - 1] = color;
}

/// Letters without glyphs whose pixels are as large as those of the picture.
/// @param line The first line in view.
/// @param width How many pixels there are from one line of the picture to the next.
/// @param x,y Where the text begins.
ESPP_RENDER2D_NOINLINE void draw_cells(uint16_t *line, int width, const Rect &view,
                                       const Font &font, std::string_view text, int x, int y,
                                       uint16_t color) {
  const int right = view.x + view.width, end = view.y + view.height;
  font.each_letter(text, x, y, 1, view, [&](char32_t code, int at, int top) {
    const uint32_t in_view = font.bits_in_view(at, view.x, right);
    if (in_view == 0)
      return font.width;
    const uint8_t *const lines = font.letter(code).lines;
    const int from = std::max(top, view.y), to = std::min(top + font.height, end);
    uint16_t *start = line + static_cast<ptrdiff_t>(from - view.y) * width;
    for (int row = from; row < to; row++, start += width) {
      int column = at;
      for (uint32_t bits = lines[row - top] & in_view; bits != 0; bits = bits << 1 & 0xff) {
        if ((bits & 0x80) != 0)
          start[column] = color;
        column++;
      }
    }
    return font.width;
  });
}

/// Some lines of a letter whose pixels are as large as those of the picture, all of it in view.
/// @param to Where its first pixel is.
/// @param width How many pixels there are from one line of the picture to the next.
/// @param weights What a pixel weighs that is covered so much.
ESPP_RENDER2D_NOINLINE void draw_letter(uint16_t *to, int width, const Font::Letter &letter,
                                        int first, int end, uint16_t color,
                                        const std::array<uint32_t, 16> &weights) {
  const int bits = letter.bits, in_a_byte = 8 >> (bits >> 1), stride = letter.stride;
  // what is right of the letter in its last byte does not count
  const uint32_t last = 0xff00U >> (letter.width - (stride - 1) * in_a_byte) * bits & 0xff;
  const uint8_t *from = letter.lines + first * stride;
  const uint32_t over = spread(color);
  for (int row = first; row < end; row++, to += width) {
    uint16_t *start = to;
    for (int byte = 1; byte <= stride; byte++, start += in_a_byte) {
      uint32_t parts = *from++;
      if (byte == stride)
        parts &= last;
      uint16_t *pixel = start;
      for (; parts != 0; parts = parts << bits & 0xff, pixel++) {
        const uint32_t weight = weights[parts >> (8 - bits)];
        if (weight == kFull)
          *pixel = color;
        else if (weight != 0)
          *pixel = blend(over, *pixel, weight);
      }
    }
  }
}

/// A letter of any size, or one that is not all in view.
/// @param line The first line in view.
/// @param width How many pixels there are from one line of the picture to the next.
/// @param left,top Where its pixels begin, in the picture.
/// @param weights What a pixel weighs that is covered so much.
ESPP_RENDER2D_NOINLINE void draw_large_letter(uint16_t *line, int width, const Rect &view,
                                              const Font::Letter &letter, int left, int top,
                                              int size, uint16_t color,
                                              const std::array<uint32_t, 16> &weights) {
  const int right = view.x + view.width, end = view.y + view.height;
  const int seen = std::max(view.x - left, 0) / size,
            unseen = std::min(letter.width, (right - left - 1) / size + 1);
  int row = (view.y - top) / size;
  for (int y = view.y, next = top + (row + 1) * size; y < end; row++, next += size) {
    const int lines = std::min(next, end) - y;
    letter.each_run(
        row, seen, unseen, [](int part) { return part; },
        [&](int column, int count, int part) {
          const int low = std::max(left + column * size, view.x),
                    pixels = std::min(left + (column + count) * size, right) - low;
          const uint32_t weight = weights[static_cast<size_t>(part)];
          uint16_t *to = line + low;
          for (int i = 0; i < lines; i++, to += width) {
            if (weight == kFull && pixels <= 8) // (a call takes longer than a few pixels)
              std::fill_n(to, pixels, color);
            else
              fill(to, pixels, color, weight);
          }
        });
    line += static_cast<ptrdiff_t>(lines) * width;
    y += lines;
  }
}

/// Pixels next to each other, as they are.
ESPP_RENDER2D_NOINLINE void copy(uint16_t *to, const uint16_t *from, int count) {
  if (count <= 0)
    return;
  if (reinterpret_cast<uintptr_t>(to) % sizeof(TwoPixels) != 0) {
    *to++ = *from++;
    count--;
  }
  auto *two = reinterpret_cast<TwoPixels *>(to);
  const int twos = count / 2;
  if (reinterpret_cast<uintptr_t>(from) % sizeof(TwoPixels) == 0) {
    const auto *next = reinterpret_cast<const TwoPixels *>(from);
    for (int left = twos; left > 0; left--)
      *two++ = *next++;
  } else if (twos > 0) {
    // The second one of two and the first one of the next two. (Two pixels are never read as one
    // from an address that is not a multiple of 4)
    const auto *next = reinterpret_cast<const TwoPixels *>(from + 1);
    uint32_t before = *from;
    for (int left = twos - 1; left > 0; left--) {
      const uint32_t now = *next++;
      *two++ = before | now << 16;
      before = now >> 16;
    }
    *two = before | static_cast<uint32_t>(from[twos * 2 - 1]) << 16;
  }
  if (count % 2 != 0)
    to[count - 1] = from[count - 1];
}

/// What pixels of an image go through on their way.
struct Through {
  uint32_t weight{kFull};
  bool keyed{false}; ///< whether one color is left out
  uint16_t key{0};
};

/// Where the pixels of an image come from. A place in it is how many there are before.
struct Source {
  const uint16_t *colors{nullptr}; ///< its pixels, or the colors of its palette
  const uint8_t *indices{nullptr}; ///< which of those each pixel has, or none
  const uint8_t *opacity{nullptr}; ///< of the first colors
  int stride{0};                   ///< from one line to the next
  size_t first{0};                 ///< the first place
  uint16_t opacities{0}, key{0};
  uint8_t bits{16};
  bool keyed{false};

  explicit Source(const Image &image)
      : stride(image.line()) {
    if (image.pixels != nullptr) {
      colors = image.pixels;
      keyed = image.transparent.has_value();
      key = image.transparent.value_or(0);
      return;
    }
    colors = image.palette.colors.data();
    indices = image.indices;
    first = image.first;
    opacity = image.palette.opacity.data();
    opacities = static_cast<uint16_t>(std::min<size_t>(image.palette.opacity.size(), 256));
    bits = static_cast<uint8_t>(image.bits);
  }
  Source() = default;
};
template <bool kKeyed, bool kBlended>
inline void put_pixel(uint16_t &to, uint16_t color, uint16_t key, uint32_t weight) {
  if constexpr (kKeyed) {
    if (color == key)
      return;
  }
  to = kBlended ? blend(spread(color), to, weight) : color;
}
/// Calls one of four, so that a loop does not have to ask for each pixel.
template <typename Loop> inline void with(const Through &through, const Loop &loop) {
  using Yes = std::true_type;
  using No = std::false_type;
  if (through.keyed)
    through.weight < kFull ? loop(Yes{}, Yes{}) : loop(Yes{}, No{});
  else
    through.weight < kFull ? loop(No{}, Yes{}) : loop(No{}, No{});
}

/// Pixels of an image next to each other, or the last one first.
ESPP_RENDER2D_NOINLINE void copy_through(uint16_t *to, const uint16_t *from, int step, int count,
                                         const Through &through) {
  if (step == 1 && !through.keyed && through.weight == kFull) {
    copy(to, from, count);
    return;
  }
  with(through, [&](auto keyed, auto blended) {
    const uint16_t key = through.key;
    const uint32_t weight = through.weight;
    const uint16_t *pixel = from;
    uint16_t *into = to;
    for (int left = count; left > 0; left--) {
      put_pixel<decltype(keyed)::value, decltype(blended)::value>(*into++, *pixel, key, weight);
      pixel += step;
    }
  });
}

/// How colors of a palette are drawn: as they are, or some of them more or less transparent, or
/// all of them.
enum class Cover { Full, Some, None };
/// The colors that indices stand for. (Each loop makes its own, which GCC keeps in registers.)
struct Colors {
  const uint16_t *colors;
  const uint8_t *opacity;
  uint32_t opacities;
  uint32_t weight; ///< of all of them, of kFull

  Colors(const Source &source, uint32_t weight_of_all)
      : colors(source.colors)
      , opacity(source.opacity)
      , opacities(source.opacities)
      , weight(weight_of_all) {}
  template <Cover kCover> ESPP_RENDER2D_INLINE void put(uint16_t &to, uint32_t index) const {
    if constexpr (kCover == Cover::None) {
      const uint32_t part =
          index < opacities ? (part_of(index) * weight + kFull / 2) / kFull : weight;
      if (part > 0)
        to = blend(spread(colors[index]), to, part);
    } else {
      if constexpr (kCover == Cover::Some) {
        if (index < opacities) {
          const uint32_t part = part_of(index);
          if (part < kFull) {
            if (part > 0)
              to = blend(spread(colors[index]), to, part);
            return;
          }
        }
      }
      to = colors[index];
    }
  }

private:
  /// How opaque a color is, of kFull.
  ESPP_RENDER2D_INLINE uint32_t part_of(uint32_t index) const {
    static_assert(kFull == 32);
    return (opacity[index] + 4U) >> 3;
  }
};
/// Calls one of three.
template <typename Loop> inline void with(const Source &source, uint32_t weight, const Loop &loop) {
  if (weight < kFull)
    loop(std::integral_constant<Cover, Cover::None>{});
  else if (source.opacities > 0)
    loop(std::integral_constant<Cover, Cover::Some>{});
  else
    loop(std::integral_constant<Cover, Cover::Full>{});
}

/// Pixels of an image with a palette next to each other, or the last one first.
template <int kBits, Cover kCover>
ESPP_RENDER2D_NOINLINE void copy_indexed(uint16_t *to, int count, const Source &source,
                                         size_t place, int step, uint32_t weight) {
  const Colors colors(source, weight);
  const uint8_t *const indices = source.indices;
  if constexpr (kBits == 8) {
    const uint8_t *index = indices + place;
    for (int left = count; left > 0; left--, index += step)
      colors.put<kCover>(*to++, *index);
  } else { // two at a time: the left one is the upper half
    const uint8_t *two = indices + place / 2;
    if (count > 0 && (place % 2 != 0) == (step > 0)) {
      colors.put<kCover>(*to++, step > 0 ? *two & 15 : *two >> 4);
      two += step;
      count--;
    }
    for (int left = count / 2; left > 0; left--, two += step, to += 2) {
      uint32_t both = *two;
      if (step < 0)
        both = both >> 4 | (both & 15) << 4;
      colors.put<kCover>(to[0], both >> 4);
      colors.put<kCover>(to[1], both & 15);
    }
    if (count > 0 && count % 2 != 0)
      colors.put<kCover>(*to, step > 0 ? *two >> 4 : *two & 15);
  }
}
/// (It is not inlined, so that an image without a palette takes no longer.)
ESPP_RENDER2D_NOINLINE void copy_palette(uint16_t *to, int count, const Source &source,
                                         size_t place, int step, uint32_t weight) {
  with(source, weight, [&]<Cover kCover>(std::integral_constant<Cover, kCover>) {
    if (source.bits == 8)
      copy_indexed<8, kCover>(to, count, source, place, step, weight);
    else
      copy_indexed<4, kCover>(to, count, source, place, step, weight);
  });
}

/// A place in an image, pixels with 16 bits below, and how far it is to that of the next pixel in
/// the picture. (Without a sign, as what is one step beyond may be too large for one.)
struct Walk {
  uint32_t u{0}, v{0}, step_u{0}, step_v{0};
};

/// Pixels of an image that is turned, or larger or smaller than it is.
ESPP_RENDER2D_NOINLINE void walk_through(uint16_t *to, int count, const uint16_t *pixels,
                                         int stride, const Walk &walk, const Through &through) {
  if (count <= 0)
    return;
  with(through, [&](auto keyed, auto blended) {
    const uint16_t key = through.key;
    const uint32_t weight = through.weight, step_u = walk.step_u, step_v = walk.step_v;
    uint32_t u = walk.u, v = walk.v;
    uint16_t *into = to;
    for (int left = count; left > 0; left--) {
      const uint16_t color = pixels[static_cast<int>(v >> 16) * stride + static_cast<int>(u >> 16)];
      u += step_u;
      v += step_v;
      put_pixel<decltype(keyed)::value, decltype(blended)::value>(*into++, color, key, weight);
    }
  });
}
/// And those of one with a palette.
template <int kBits, Cover kCover>
ESPP_RENDER2D_NOINLINE void walk_indexed(uint16_t *to, int count, const Source &source,
                                         size_t place, const Walk &walk, uint32_t weight) {
  const Colors colors(source, weight);
  const uint8_t *const indices = source.indices;
  const uint32_t step_u = walk.step_u, step_v = walk.step_v;
  const int stride = source.stride;
  uint32_t u = walk.u, v = walk.v;
  for (int left = count; left > 0; left--) {
    const size_t at =
        place + static_cast<size_t>(static_cast<int>(v >> 16) * stride + static_cast<int>(u >> 16));
    u += step_u;
    v += step_v;
    uint32_t index = kBits == 8 ? indices[at] : indices[at / 2];
    if constexpr (kBits == 4) // the left one is the upper half
      index = at % 2 == 0 ? index >> 4 : index & 15;
    colors.put<kCover>(*to++, index);
  }
}
ESPP_RENDER2D_NOINLINE void walk_palette(uint16_t *to, int count, const Source &source,
                                         size_t place, const Walk &walk, uint32_t weight) {
  with(source, weight, [&]<Cover kCover>(std::integral_constant<Cover, kCover>) {
    if (source.bits == 8)
      walk_indexed<8, kCover>(to, count, source, place, walk, weight);
    else
      walk_indexed<4, kCover>(to, count, source, place, walk, weight);
  });
}
} // namespace

/// From the picture back to an image or a tile map.
struct Renderer::Placed {
  bool upright{false}; ///< as large as it is, and not turned
  int x{0}, y{0};      ///< upright: its top left corner in the picture
  bool flip_x{false}, flip_y{false};
  /// Else its pixels: u = u0 + x * u_x + y * u_y, and v
  float u0{0}, u_x{0}, u_y{0}, v0{0}, v_x{0}, v_y{0};

  void add_to(Checksum &hash) const {
    hash.add(upright ? 1 : 0);
    if (upright) {
      hash.add(x);
      hash.add(y);
      hash.add((flip_x ? 1 : 0) + (flip_y ? 2 : 0));
      return;
    }
    for (const float v : {u0, u_x, u_y, v0, v_x, v_y})
      hash.add(v);
  }

  /// What it takes to go over the lines of an image, or of a tile map, of some size.
  struct Lines {
    const Placed &placed;
    float width, height;
    uint32_t limit_u, limit_v; ///< the first place beyond
    int32_t step_u, step_v;
    bool moves_u, moves_v;    ///< whether it is another one from pixel to pixel
    float across_u, across_v; ///< how many pixels one of its own has

    Lines(const Placed &of, int width_of, int height_of)
        : placed(of)
        , width(static_cast<float>(width_of))
        , height(static_cast<float>(height_of))
        , limit_u(static_cast<uint32_t>(width_of) << 16)
        , limit_v(static_cast<uint32_t>(height_of) << 16)
        , step_u(nearest_fixed(of.u_x))
        , step_v(nearest_fixed(of.v_x))
        , moves_u(std::abs(of.u_x) > 1e-9f)
        , moves_v(std::abs(of.v_x) > 1e-9f)
        , across_u(moves_u ? 1 / of.u_x : 0)
        , across_v(moves_v ? 1 / of.v_x : 0) {}

    /// The part of a line of the picture that is in it, and where in it that is.
    /// @param line Which one.
    /// @param first The first pixel that counts, and then the first one that is in it.
    /// @param end The one after the last, both ways.
    /// @return How to go over it from the first one on.
    ESPP_RENDER2D_INLINE Walk along(int line, int &first, int &end) const {
      const float middle = static_cast<float>(line) + 0.5f;
      const float u = placed.u0 + middle * placed.u_y, v = placed.v0 + middle * placed.v_y;
      float low = static_cast<float>(first), high = static_cast<float>(end);
      const auto keep = [&](float start, float across, float size) {
        const float a = -start * across, b = (size - start) * across;
        low = std::max(low, std::min(a, b));
        high = std::min(high, std::max(a, b));
      };
      if (moves_u)
        keep(u, across_u, width);
      if (moves_v)
        keep(v, across_v, height);
      if (!(low < high)) {
        end = first;
        return {};
      }
      first = first_pixel(low);
      end = first_pixel(high);
      const float before = static_cast<float>(first) + 0.5f;
      uint32_t from_u = static_cast<uint32_t>(to_fixed(u + before * placed.u_x)),
               from_v = static_cast<uint32_t>(to_fixed(v + before * placed.v_x));
      const auto steps_u = static_cast<uint32_t>(step_u), steps_v = static_cast<uint32_t>(step_v);
      // What was rounded may be a pixel off, and that would be beside the image. (What is less than
      // 0 is a very large number here)
      while (first < end && (from_u >= limit_u || from_v >= limit_v)) {
        first++;
        from_u += steps_u;
        from_v += steps_v;
      }
      while (first < end) {
        const auto steps = static_cast<uint32_t>(end - 1 - first);
        if (from_u + steps * steps_u < limit_u && from_v + steps * steps_v < limit_v)
          break;
        end--;
      }
      return {.u = from_u, .v = from_v, .step_u = steps_u, .step_v = steps_v};
    }
  };
};

/// A rectangle in the picture.
struct Renderer::Around {
  float left{0}, top{0}, right{0}, bottom{0};
  /// Whether it is not so far away that it is not drawn, and all are numbers.
  bool is_near() const {
    return std::abs(left) < kFarBeside && std::abs(top) < kFarBeside &&
           std::abs(right) < kFarBeside && std::abs(bottom) < kFarBeside;
  }
};

// What there is of each kind. (They are not in Thing, as a variant of what is in a class that is
// not complete yet has no default constructor with GCC before 15)
struct Renderer::Picture {
  Source source{};
  int width{0}, height{0};
  Placed placed{};
};
struct Renderer::Tiles {
  Source source{}; ///< the sheet
  const uint8_t *numbers{nullptr};
  int16_t columns{0}, rows{0}, tile_width{0}, tile_height{0};
  int16_t beside{0}; ///< how many tiles there are next to each other on the sheet
  int16_t tiles{0};  ///< and how many a number can be of
  int16_t empty{-1};
  bool repeat{false};
  Placed placed{};
};
struct Renderer::Outlined {
  enum class As : uint8_t {
    Shape,   ///< what is between its corners
    Part,    ///< and between two rays from the first one, which follow the corners
    WidePart ///< the same, where that is more than half a turn
  };
  /// What draws it. (So what draws a polyline is only in a program that has one)
  void (Renderer::*draw)(const Thing &, const Strip &) const {&Renderer::draw_shape};
  uint16_t color{0};
  As as{As::Shape};
  int16_t plain{0}, plain_end{0}; ///< lines that have whole pixels only: see draw_plain()
  float radius{0};
  float line{0};             ///< how wide a line along its edge is, or 0 for all of it
  size_t first{0}, count{0}; ///< its corners
};
/// An upright rectangle.
struct Renderer::Area {
  uint16_t top{0}, bottom{0}; ///< the colors of its first and its last line
  int first{0}, all{1};       ///< the first line, and how far it is from there to the last one
};
struct Renderer::Letters {
  uint16_t color{0};
  int x{0}, y{0}, size{1};
  Font font{};
  size_t first{0}, count{0};
};

struct Renderer::Thing {
  int left{0}, top{0}, right{0}, bottom{0}; ///< where it is in the picture, and not beside it
  uint32_t weight{kFull};
  std::variant<Picture, Tiles, Outlined, Letters, Area> what{};

  Through through(const Source &source) const {
    return {.weight = weight, .keyed = source.keyed, .key = source.key};
  }
};

/// Some lines of the picture.
struct Renderer::Lines {
  int first{0}, end{0};
};
/// The part of the picture that is made.
struct Renderer::Strip {
  uint16_t *pixels{nullptr};
  int width{0}, first{0}, end{0};
  uint16_t *line(int y) const { return pixels + static_cast<ptrdiff_t>(y - first) * width; }
};

Renderer::Renderer(const Config &config)
    : config_(config) {
  if (config.width < 1 || config.width > kMostPixels || config.height < 1 ||
      config.height > kMostPixels || config.strip_height < 1)
    return;
  config_.strip_height = std::min(config.strip_height, config.height);
  const auto strips =
      static_cast<size_t>((config_.height + config_.strip_height - 1) / config_.strip_height);
  things_ = std::make_unique<Thing[]>(config.max_things);
  corners_ = std::make_unique<Vector[]>(config.max_corners);
  letters_ = std::make_unique<char[]>(config.max_letters);
  now_ = std::make_unique<uint64_t[]>(strips);
  shown_ = std::make_unique<uint64_t[]>(strips); // (0, which is never in now_)
  valid_ = true;
  begin();
}

Renderer::~Renderer() = default;

void Renderer::begin(const Camera &camera) {
  things_used_ = corners_used_ = letters_used_ = 0;
  palettes_.begin();
  counts_ = {};
  std::fill_n(now_.get(), strips(), Checksum{}.sum());
  clip_ = {.width = config_.width, .height = config_.height};
  look(camera);
}

void Renderer::look(const Camera &camera) {
  seeing_ = valid_ && camera.is_valid();
  camera_ = {.origin = camera.at, .along = Vector(std::cos(camera.angle), std::sin(camera.angle))};
  on_ = camera.on;
  zoom_ = camera.zoom;
}

/// The part of an area that is in the picture.
Rect Renderer::in_view(const Rect &area) const {
  const auto part = [](int from, int size, int most) {
    const auto first = std::clamp<int64_t>(from, 0, most),
               end = std::clamp<int64_t>(int64_t{from} + size, first, most);
    return std::pair(static_cast<int>(first), static_cast<int>(end - first));
  };
  const auto [x, width] = part(area.x, area.width, config_.width);
  const auto [y, height] = part(area.y, area.height, config_.height);
  return {.x = x, .y = y, .width = width, .height = height};
}

void Renderer::clip(const Rect &area) {
  if (valid_)
    clip_ = in_view(area);
}

void Renderer::forget() { std::fill_n(shown_.get(), strips(), 0); }

Vector Renderer::to_picture(const Vector &place) const {
  return on_ + camera_.to_body(place) * zoom_;
}

Vector Renderer::to_world(const Vector &place) const {
  return camera_.to_world((place - on_) * (1 / zoom_));
}

/// Room for a thing that is in the picture between these places, or none.
Renderer::Thing *Renderer::put(const Around &around, float opacity) {
  if (!around.is_near())
    return nullptr;
  return put(whole(around.left), whole(around.top), whole(around.right) + 1,
             whole(around.bottom) + 1, opacity);
}

/// The same for a shape: for those pixels that have some of it.
/// @param low, high What its corners are between.
/// @param radius How far it reaches beyond them.
Renderer::Thing *Renderer::put_shape(const Vector &low, const Vector &high, float radius,
                                     float opacity) {
  const float reach = radius + kSeen;
  const Around around{.left = low.x() - reach,
                      .top = low.y() - reach,
                      .right = high.x() + reach,
                      .bottom = high.y() + reach};
  if (!around.is_near())
    return nullptr;
  return put(first_pixel(around.left), first_pixel(around.top), first_pixel(around.right),
             first_pixel(around.bottom), opacity);
}

/// The same for pixels: from the first ones up to those after the last ones.
Renderer::Thing *Renderer::put(int left, int top, int right, int bottom, float opacity) {
  const uint32_t weight = to_weight(opacity);
  left = std::max(left, clip_.x);
  top = std::max(top, clip_.y);
  right = std::min(right, clip_.x + clip_.width);
  bottom = std::min(bottom, clip_.y + clip_.height);
  if (left >= right || top >= bottom || weight == 0)
    return nullptr;
  if (things_used_ == config_.max_things) {
    counts_.left_out++;
    return nullptr;
  }
  Thing &thing = things_[things_used_];
  thing.weight = weight;
  thing.left = left;
  thing.right = right;
  thing.top = top;
  thing.bottom = bottom;
  return &thing;
}

/// It is in the picture now, and the strips that it is in are not what they were.
void Renderer::done(const Thing &thing, const Checksum &hash) {
  things_used_++;
  counts_.drawn++;
  Checksum place = hash; // (and which part of it there is, as clip() may leave out some)
  place.add(thing.left | thing.right << 16);
  place.add(thing.top | thing.bottom << 16);
  const auto last = static_cast<size_t>((thing.bottom - 1) / config_.strip_height);
  for (auto strip = static_cast<size_t>(thing.top / config_.strip_height); strip <= last; strip++) {
    Checksum all{now_[strip]};
    all.add(place);
    now_[strip] = std::max<uint64_t>(all.sum(), 1);
  }
}

/// What an image is, and what is in its palette: there may be other colors now than in the last
/// picture.
void Renderer::add_to(Checksum &hash, const Image &image) {
  hash.add(image.width);
  hash.add(image.height);
  hash.add(image.line());
  if (image.pixels != nullptr) {
    hash.add(image.pixels);
    hash.add(image.transparent ? int{*image.transparent} : -1);
    return;
  }
  hash.add(image.indices);
  hash.add(static_cast<uint32_t>(image.first));
  const size_t most = size_t{1} << image.bits;
  const auto opacity = image.palette.opacity.first(std::min(image.palette.opacity.size(), most));
  hash.add(palettes_.of(image.palette.colors.first(most), opacity));
}

/// Where an image is in the picture.
/// @param middle Its middle, in the picture.
/// @param along Its x axis there, a unit vector.
bool Renderer::place(const Vector &middle, const Vector &along, float width, float height,
                     float scale_x, float scale_y, float reach, Placed &placed, Around &around) {
  const float half_x = 0.5f * width, half_y = 0.5f * height;
  const float reach_x =
                  std::abs(along.x() * scale_x) * half_x + std::abs(along.y() * scale_y) * half_y,
              reach_y =
                  std::abs(along.y() * scale_x) * half_x + std::abs(along.x() * scale_y) * half_y;
  if (!std::isfinite(reach_x + reach_y + middle.x() + middle.y()))
    return false;
  around.left = middle.x() - reach_x;
  around.right = middle.x() + reach_x;
  around.top = middle.y() - reach_y;
  around.bottom = middle.y() + reach_y;
  // It is looked at a little to the right of the middle of each pixel, and a little less below it.
  // So a rim that is right on the middle of pixels has them on one side and not on the other, also
  // when it is turned by a quarter or an eighth, and images side by side have no gap between them
  constexpr float kRight = 1.0f / 512, kBelow = 0.6f / 512;
  // Turned or scaled by less than that nothing is a tenth of a pixel from where it would be
  const float most = 0.1f / reach;
  if (std::abs(along.y()) < most && along.x() > 0 && std::abs(std::abs(scale_x) - 1) < most &&
      std::abs(std::abs(scale_y) - 1) < most) {
    if (std::abs(middle.x()) + half_x > kFarBeside || std::abs(middle.y()) + half_y > kFarBeside)
      return false;
    placed.upright = true;
    placed.x = first_pixel(middle.x() - half_x - kRight);
    placed.y = first_pixel(middle.y() - half_y - kBelow);
    placed.flip_x = scale_x < 0;
    placed.flip_y = scale_y < 0;
    around.left = static_cast<float>(placed.x);
    around.top = static_cast<float>(placed.y);
    around.right = around.left + width - 0.5f;
    around.bottom = around.top + height - 0.5f;
    return true;
  }
  const float across = 1 / scale_x, down = 1 / scale_y;
  if (!(std::abs(across) < 16384) || !(std::abs(down) < 16384))
    return false; // smaller than a pixel
  placed.u_x = along.x() * across;
  placed.u_y = along.y() * across;
  placed.v_x = -along.y() * down;
  placed.v_y = along.x() * down;
  const float x = middle.x() - kRight, y = middle.y() - kBelow;
  placed.u0 = half_x - x * placed.u_x - y * placed.u_y;
  placed.v0 = half_y - x * placed.v_x - y * placed.v_y;
  return true;
}

bool Renderer::draw(const Image &image, const Frame &frame, const Sprite &how) {
  counts_.things++;
  if (!seeing_ || !image.is_valid() || !(how.scale > 0))
    return false;
  const float scale = zoom_ * how.scale;
  Placed placed;
  Around around;
  if (!place(to_picture(frame.origin), camera_.turn_to_body(frame.along),
             static_cast<float>(image.width), static_cast<float>(image.height),
             how.flip_x ? -scale : scale, how.flip_y ? -scale : scale,
             0.5f * static_cast<float>(std::max(image.width, image.height)), placed, around))
    return false;
  Thing *const thing = put(around, how.opacity);
  if (thing == nullptr)
    return false;
  thing->what = Picture{
      .source = Source(image), .width = image.width, .height = image.height, .placed = placed};
  Checksum hash;
  hash.add(0);
  add_to(hash, image);
  hash.add(thing->weight);
  placed.add_to(hash);
  done(*thing, hash);
  return true;
}

bool Renderer::draw(const TileMap &map, const Vector &at, const Layer &how) {
  counts_.things++;
  if (!seeing_ || !map.is_valid() || !(how.scale > 0))
    return false;
  const auto width = static_cast<float>(map.width()), height = static_cast<float>(map.height());
  Vector middle = at + Vector(0.5f * width, 0.5f * height) * how.scale;
  float reach = 0.5f * std::max(width, height);
  if (map.repeat) {
    // The one of all that there are that is in the middle of the picture, and it has to be right
    // all over that
    const Vector center = to_world(Vector(0.5f * static_cast<float>(config_.width),
                                          0.5f * static_cast<float>(config_.height)));
    const Vector size = Vector(width, height) * how.scale;
    middle += Vector(std::round((center.x() - middle.x()) / size.x()) * size.x(),
                     std::round((center.y() - middle.y()) / size.y()) * size.y());
    reach += static_cast<float>(config_.width + config_.height);
  }
  Placed placed;
  Around around;
  if (!place(to_picture(middle), camera_.turn_to_body(Vector::unit_x()), width, height,
             zoom_ * how.scale, zoom_ * how.scale, reach, placed, around))
    return false;
  if (map.repeat) {
    around.left = around.top = 0;
    around.right = static_cast<float>(config_.width);
    around.bottom = static_cast<float>(config_.height);
  }
  Thing *const thing = put(around, how.opacity);
  if (thing == nullptr)
    return false;
  const int beside = map.sheet.width / map.tile_width,
            tiles = beside * (map.sheet.height / map.tile_height);
  const auto small = [](int v) { return static_cast<int16_t>(v); };
  thing->what = Tiles{.source = Source(map.sheet),
                      .numbers = map.tiles.data(),
                      .columns = small(map.columns),
                      .rows = small(map.rows),
                      .tile_width = small(map.tile_width),
                      .tile_height = small(map.tile_height),
                      .beside = small(beside),
                      .tiles = small(std::min(tiles, 256)),
                      .empty = small(map.empty ? int{*map.empty} : -1),
                      .repeat = map.repeat,
                      .placed = placed};
  Checksum hash;
  hash.add(1);
  hash.add(map.tiles.data());
  hash.add(map.columns);
  hash.add(map.rows);
  add_to(hash, map.sheet);
  hash.add(map.tile_width);
  hash.add(map.tile_height);
  hash.add(map.empty ? int{*map.empty} : -1);
  hash.add(map.repeat ? 1 : 0);
  hash.add(thing->weight);
  placed.add_to(hash);
  done(*thing, hash);
  return true;
}

/// What fills an upright rectangle that has whole pixels only.
/// @return Whether any of it is where the thing is.
bool Renderer::put_area(Thing &thing, const Rect &area, uint16_t top, uint16_t bottom) {
  thing.left = std::max(thing.left, area.x);
  thing.right = std::min(thing.right, area.x + area.width);
  thing.top = std::max(thing.top, area.y);
  thing.bottom = std::min(thing.bottom, area.y + area.height);
  if (thing.left >= thing.right || thing.top >= thing.bottom)
    return false;
  thing.what =
      Area{.top = top, .bottom = bottom, .first = area.y, .all = std::max(area.height - 1, 1)};
  Checksum hash;
  hash.add(4);
  hash.add(int{top});
  hash.add(int{bottom});
  hash.add(thing.weight);
  if (top != bottom) { // (else it looks the same wherever it begins)
    hash.add(area.y);
    hash.add(area.height);
  }
  done(thing, hash);
  return true;
}

namespace {
/// Whether two numbers of pixels are the same, as far as that is seen.
bool is_same(float a, float b) { return std::abs(a - b) < 1.0f / 128; }
/// The pixels that there are between two places from left to right, and two from top to bottom, if
/// none is there only in part.
/// @param sides Left, top, right and bottom.
std::optional<Rect> whole_pixels(const std::array<float, 4> &sides) {
  std::array<int, 4> places;
  for (size_t i = 0; i < sides.size(); i++) {
    if (!(std::abs(sides[i]) < kFarBeside)) // (or no number)
      return std::nullopt;
    places[i] = whole(sides[i] + 0.5f);
    if (!is_same(sides[i], static_cast<float>(places[i])))
      return std::nullopt;
  }
  return Rect{places[0], places[1], places[2] - places[0], places[3] - places[1]};
}
/// The same for those between corners, and as far as `radius` beyond them, if those are all of an
/// upright rectangle, but for its own corners.
std::optional<Rect> whole_pixels(std::span<const Vector> corners, float radius, const Vector &low,
                                 const Vector &high) {
  if (corners.size() != 4)
    return std::nullopt;
  const Vector &a = corners[0], &b = corners[1], &c = corners[2], other = a + c - b;
  if (!((is_same(a.x(), b.x()) && is_same(b.y(), c.y())) ||
        (is_same(a.y(), b.y()) && is_same(b.x(), c.x()))) ||
      !is_same(corners[3].x(), other.x()) || !is_same(corners[3].y(), other.y()))
    return std::nullopt;
  return whole_pixels({low.x() - radius, low.y() - radius, high.x() + radius, high.y() + radius});
}
} // namespace

/// @param corners In the body's frame, in the order in which they follow round it: from x to y.
bool Renderer::draw_corners(std::span<const Vector> corners, float radius, const Frame &frame,
                            const Paint &paint) {
  counts_.things++;
  if (!seeing_ || corners.empty() || !(radius >= 0) || !(paint.outline >= 0))
    return false;
  std::array<Vector, kMostCorners> places;
  constexpr float kMost = std::numeric_limits<float>::max();
  Vector low(kMost, kMost), high(-kMost, -kMost);
  float sum = radius;
  size_t count = 0;
  const auto is_one = [](const Vector &a, const Vector &b) {
    return (a - b).magnitude_squared() < 1e-6f;
  };
  for (const Vector &corner : corners) {
    const Vector place = to_picture(frame.to_world(corner));
    sum += place.x() + place.y();
    // (two that are less than a thousandth of a pixel apart are one: an edge between them has no
    // direction that is known, and there must be no gap in its place)
    if (count > 0 && is_one(place, places[count - 1]))
      continue;
    places[count++] = place;
    low = Vector(std::min(low.x(), place.x()), std::min(low.y(), place.y()));
    high = Vector(std::max(high.x(), place.x()), std::max(high.y(), place.y()));
  }
  if (!std::isfinite(sum))
    return false;
  while (count > 1 && is_one(places[count - 1], places[0]))
    count--;
  const float round = radius * zoom_;
  Thing *const thing = put_shape(low, high, round, paint.opacity);
  if (thing == nullptr)
    return false;
  const float line = paint.outline * zoom_;
  const auto area = whole_pixels({places.data(), count}, round, low, high);
  if (area && round == 0 && line == 0)
    return put_area(*thing, *area, paint.color, paint.color);
  if (count > config_.max_corners - corners_used_) {
    counts_.left_out++;
    return false;
  }
  Outlined shape{
      .color = paint.color, .radius = round, .line = line, .first = corners_used_, .count = count};
  if (area && line < kMostPixels && is_same(line, static_cast<float>(whole(line + 0.5f)))) {
    shape.plain = static_cast<int16_t>(std::clamp(first_pixel(low.y() + line), 0, kMostPixels));
    shape.plain_end =
        static_cast<int16_t>(std::clamp(first_pixel(high.y() - line), 0, kMostPixels));
  }
  thing->what = shape;
  std::copy_n(places.data(), count, corners_.get() + corners_used_);
  corners_used_ += count;
  Checksum hash;
  hash.add(2);
  hash.add(int{paint.color});
  hash.add(thing->weight);
  hash.add(round);
  hash.add(line);
  for (size_t i = 0; i < count; i++) {
    hash.add(places[i].x());
    hash.add(places[i].y());
  }
  done(*thing, hash);
  return true;
}

bool Renderer::draw(const collision::Ball2<float> &shape, const Frame &frame, const Paint &paint) {
  return draw_corners({&shape.center, 1}, shape.radius, frame, paint);
}

bool Renderer::draw(const collision::Capsule2<float> &shape, const Frame &frame,
                    const Paint &paint) {
  const std::array<Vector, 2> ends{shape.from, shape.to};
  return draw_corners(ends, shape.radius, frame, paint);
}

bool Renderer::draw(const collision::Box2<float> &shape, const Frame &frame, const Paint &paint) {
  // Most of those of a user interface are upright and have whole pixels only
  if (shape.radius == 0 && paint.outline == 0 && frame.along == Vector::unit_x() &&
      camera_.along == Vector::unit_x() && seeing_) {
    const Vector middle = to_picture(frame.origin + shape.center), half = shape.half * zoom_;
    const std::array<float, 4> sides{middle.x() - half.x(), middle.y() - half.y(),
                                     middle.x() + half.x(), middle.y() + half.y()};
    if (const auto area = whole_pixels(sides); area && area->width > 0 && area->height > 0) {
      counts_.things++;
      Thing *const thing =
          put(area->x, area->y, area->x + area->width, area->y + area->height, paint.opacity);
      return thing != nullptr && put_area(*thing, *area, paint.color, paint.color);
    }
  }
  const Vector x(shape.half.x(), 0), y(0, shape.half.y());
  const std::array<Vector, 4> corners{shape.center - x - y, shape.center + x - y,
                                      shape.center + x + y, shape.center - x + y};
  return draw_corners(corners, shape.radius, frame, paint);
}

bool Renderer::draw(const collision::HullView2<float> &shape, const Frame &frame,
                    const Paint &paint) {
  if (shape.points.size() > kMostCorners) {
    counts_.things++;
    counts_.left_out++;
    return false;
  }
  // The points that are corners, one after another round it: first along one side from one end to
  // the other, and then back along the other
  std::array<Vector, kMostCorners> points;
  std::array<Vector, 2 * kMostCorners> corners;
  if (!std::all_of(shape.points.begin(), shape.points.end(), [](const Vector &point) {
        return std::isfinite(point.x()) && std::isfinite(point.y());
      })) {
    counts_.things++;
    return false;
  }
  const auto is_before = [](const Vector &a, const Vector &b) {
    return a.x() < b.x() || (a.x() == b.x() && a.y() < b.y());
  };
  auto end = points.begin();
  for (const Vector &point : shape.points) { // (so few are sorted in no time like that)
    auto to = end++;
    for (; to != points.begin() && is_before(point, *(to - 1)); to--)
      *to = *(to - 1);
    *to = point;
  }
  const auto count = static_cast<size_t>(std::unique(points.begin(), end) - points.begin());
  if (count < 3)
    return draw_corners({points.data(), count}, shape.radius, frame, paint);
  size_t used = 0;
  const auto add = [&](const Vector &point, size_t begin) {
    // One that lies on the line between its neighbors is no corner. (As far as that is known: else
    // rounding could make it one both on the way there and on the way back.) Where it goes back the
    // way that it came it is one: the end of a side that goes straight up or down
    const auto turns = [&] {
      const Vector before = corners[used - 1] - corners[used - 2],
                   after = point - corners[used - 1];
      const float turn = before.cross(after);
      return turn > 0 &&
             (before.dot(after) < 0 ||
              turn * turn > 1e-8f * before.magnitude_squared() * after.magnitude_squared());
    };
    while (used >= begin + 2 && !turns())
      used--;
    corners[used++] = point;
  };
  for (size_t i = 0; i < count; i++)
    add(points[i], 0);
  const size_t half = used - 1;
  for (size_t i = count - 1; i-- > 0;)
    add(points[i], half);
  return draw_corners({corners.data(), std::min(used - 1, count)}, shape.radius, frame, paint);
}

bool Renderer::draw(const Arc &arc, const Frame &frame, const Paint &paint) {
  counts_.things++;
  if (!seeing_ || !std::isfinite(arc.start) || !std::isfinite(arc.sweep) || arc.sweep == 0)
    return false;
  const Vector center = to_picture(frame.to_world(arc.center));
  const float outer = arc.outer * zoom_, inner = std::max(arc.inner, 0.0f) * zoom_;
  if (!std::isfinite(center.x() + center.y() + outer) || !(inner < outer))
    return false;
  const bool is_all = std::abs(arc.sweep) >= kTau;
  // The rays where it begins and ends, and where it goes furthest: at those, and wherever it is
  // right above, below or beside its middle
  const float begin = arc.start + std::min(arc.sweep, 0.0f), end = begin + std::abs(arc.sweep);
  const auto ray = [&](float angle) {
    return camera_.turn_to_body(frame.turn_to_world(Vector(std::cos(angle), std::sin(angle))));
  };
  const Vector from = is_all ? Vector() : ray(begin), to = is_all ? Vector() : ray(end);
  const bool is_wide = std::abs(arc.sweep) > 0.5f * kTau;
  if (!std::isfinite(from.x() + from.y() + to.x() + to.y()))
    return false;
  Vector low(-outer, -outer), high(outer, outer);
  if (!is_all) {
    low = Vector(std::min(from.x(), to.x()), std::min(from.y(), to.y()));
    high = Vector(std::max(from.x(), to.x()), std::max(from.y(), to.y()));
    low = Vector(low.x() * (low.x() < 0 ? outer : inner), low.y() * (low.y() < 0 ? outer : inner));
    high = Vector(high.x() * (high.x() > 0 ? outer : inner),
                  high.y() * (high.y() > 0 ? outer : inner));
    const auto has = [&](const Vector &way) {
      constexpr float kNear = -1e-3f; // (it may be a little more than there is)
      const bool after = from.cross(way) >= kNear, before = way.cross(to) >= kNear;
      return is_wide ? after || before : after && before;
    };
    if (has(Vector(-1, 0)))
      low = Vector(-outer, low.y());
    if (has(Vector(0, -1)))
      low = Vector(low.x(), -outer);
    if (has(Vector(1, 0)))
      high = Vector(outer, high.y());
    if (has(Vector(0, 1)))
      high = Vector(high.x(), outer);
  }
  Thing *const thing = put_shape(center + low, center + high, 0, paint.opacity);
  if (thing == nullptr)
    return false;
  const size_t count = is_all ? 1 : 3;
  if (count > config_.max_corners - corners_used_) {
    counts_.left_out++;
    return false;
  }
  const auto as = is_all    ? Outlined::As::Shape
                  : is_wide ? Outlined::As::WidePart
                            : Outlined::As::Part;
  const float line = inner > 0 ? outer - inner : 0;
  thing->what = Outlined{.color = paint.color,
                         .as = as,
                         .radius = outer,
                         .line = line,
                         .first = corners_used_,
                         .count = 1};
  const std::array<Vector, 3> corners{center, from, to};
  std::copy_n(corners.data(), count, corners_.get() + corners_used_);
  corners_used_ += count;
  Checksum hash;
  hash.add(5);
  hash.add(static_cast<int>(as));
  hash.add(int{paint.color});
  hash.add(thing->weight);
  hash.add(outer);
  hash.add(line);
  for (size_t i = 0; i < count; i++) {
    hash.add(corners[i].x());
    hash.add(corners[i].y());
  }
  done(*thing, hash);
  return true;
}

bool Renderer::draw_polyline(std::span<const Vector> points, float width, const Paint &paint,
                             const Frame &frame) {
  if (points.size() < 2)
    return draw_corners(points, 0.5f * width, frame,
                        {.color = paint.color, .opacity = paint.opacity});
  counts_.things++;
  if (!seeing_ || !(width >= 0))
    return false;
  constexpr float kMost = std::numeric_limits<float>::max();
  Vector low(kMost, kMost), high(-kMost, -kMost);
  float sum = width;
  const size_t room = config_.max_corners - corners_used_, count = points.size();
  Checksum hash;
  hash.add(6);
  for (size_t i = 0; i < count; i++) {
    const Vector place = to_picture(frame.to_world(points[i]));
    sum += place.x() + place.y();
    low = Vector(std::min(low.x(), place.x()), std::min(low.y(), place.y()));
    high = Vector(std::max(high.x(), place.x()), std::max(high.y(), place.y()));
    if (i < room)
      corners_[corners_used_ + i] = place;
    hash.add(place.x());
    hash.add(place.y());
  }
  if (!std::isfinite(sum))
    return false;
  const float radius = 0.5f * width * zoom_;
  Thing *const thing = put_shape(low, high, radius, paint.opacity);
  if (thing == nullptr)
    return false;
  if (count > room) {
    counts_.left_out++;
    return false;
  }
  thing->what = Outlined{.draw = &Renderer::draw_path,
                         .color = paint.color,
                         .radius = radius,
                         .first = corners_used_,
                         .count = count};
  corners_used_ += count;
  hash.add(int{paint.color});
  hash.add(thing->weight);
  hash.add(radius);
  done(*thing, hash);
  return true;
}

bool Renderer::draw_gradient(const Rect &area, uint16_t top, uint16_t bottom, float opacity) {
  counts_.things++;
  const auto left = static_cast<float>(area.x), above = static_cast<float>(area.y);
  const Around around{.left = left,
                      .top = above,
                      .right = left + static_cast<float>(area.width),
                      .bottom = above + static_cast<float>(area.height)};
  if (!seeing_ || area.width < 1 || area.height < 1 || !around.is_near())
    return false;
  Thing *const thing = put(area.x, area.y, area.x + area.width, area.y + area.height, opacity);
  return thing != nullptr && put_area(*thing, area, top, bottom);
}

bool Renderer::draw_line(const Vector &from, const Vector &to, float width, const Paint &paint) {
  return draw(collision::Capsule2<float>{.from = from, .to = to, .radius = 0.5f * width}, Frame{},
              paint);
}

bool Renderer::draw_text(std::string_view text, const Vector &at, const Paint &paint, int size,
                         const Font &font) {
  counts_.things++;
  if (!seeing_ || text.empty() || size < 1 || size > kMostPixels || !font.is_valid())
    return false;
  const Vector place = to_picture(at), room = font.size_of(text, size);
  if (!(std::abs(place.x()) < kFarBeside && std::abs(place.y()) < kFarBeside))
    return false;
  const int x = whole(place.x() + 0.5f), y = whole(place.y() + 0.5f);
  const auto left = static_cast<float>(x), top = static_cast<float>(y);
  Thing *const thing = put({.left = left,
                            .top = top,
                            .right = std::min(left + room.x() - 0.5f, 1.0f * kMostPixels),
                            .bottom = std::min(top + room.y() - 0.5f, 1.0f * kMostPixels)},
                           paint.opacity);
  if (thing == nullptr)
    return false;
  if (text.size() > config_.max_letters - letters_used_) {
    counts_.left_out++;
    return false;
  }
  thing->what = Letters{.color = paint.color,
                        .x = x,
                        .y = y,
                        .size = size,
                        .font = font,
                        .first = letters_used_,
                        .count = text.size()};
  std::copy(text.begin(), text.end(), letters_.get() + letters_used_);
  letters_used_ += text.size();
  Checksum hash;
  hash.add(3);
  hash.add(int{paint.color});
  hash.add(thing->weight);
  hash.add(size);
  hash.add(font.lines.data());
  hash.add(static_cast<uint32_t>(font.lines.size()));
  hash.add(font.width);
  hash.add(font.height);
  hash.add(int{font.first});
  hash.add(font.bits);
  hash.add(font.glyphs.data());
  hash.add(static_cast<uint32_t>(font.glyphs.size()));
  hash.add(font.more.data());
  hash.add(static_cast<uint32_t>(font.more.size()));
  hash.add(static_cast<uint32_t>(text.size()));
  for (const char letter : text)
    hash.add(int{letter});
  hash.add(x);
  hash.add(y);
  done(*thing, hash);
  return true;
}

bool Renderer::render(size_t strip, std::span<uint16_t> pixels) {
  const size_t count = static_cast<size_t>(config_.width) * static_cast<size_t>(lines(strip));
  if (count == 0 || pixels.size() < count)
    return false;
  const Strip into{.pixels = pixels.data(),
                   .width = config_.width,
                   .first = first_line(strip),
                   .end = first_line(strip) + lines(strip)};
  if (config_.background)
    fill(into.pixels, static_cast<int>(count), *config_.background, kFull);
  for (const Thing *thing = things_.get(), *const end = thing + things_used_; thing != end;
       thing++) {
    if (thing->top >= into.end || thing->bottom <= into.first)
      continue;
    if (const auto *const picture = std::get_if<Picture>(&thing->what); picture != nullptr)
      draw_image(*thing, *picture, into);
    else if (const auto *const tiles = std::get_if<Tiles>(&thing->what); tiles != nullptr)
      draw_tiles(*thing, *tiles, into);
    else if (const auto *const shape = std::get_if<Outlined>(&thing->what); shape != nullptr)
      (this->*shape->draw)(*thing, into);
    else if (const auto *const area = std::get_if<Area>(&thing->what); area != nullptr)
      draw_area(*thing, *area, into);
    else
      draw_letters(*thing, into);
  }
  shown_[strip] = now_[strip];
  return true;
}

void Renderer::draw_image(const Thing &thing, const Picture &picture, const Strip &strip) {
  const Source &source = picture.source;
  const Placed &placed = picture.placed;
  const Through through = thing.through(source);
  const int first = std::max(thing.top, strip.first), end = std::min(thing.bottom, strip.end);
  const uint16_t *const pixels = source.indices == nullptr ? source.colors : nullptr;
  const int stride = source.stride;
  if (placed.upright) {
    const int left = thing.left, count = thing.right - left, step = placed.flip_x ? -1 : 1;
    const int column = placed.flip_x ? picture.width - 1 - (left - placed.x) : left - placed.x;
    // (one line after another, and not a multiplication for each)
    const int line = placed.flip_y ? picture.height - 1 - (first - placed.y) : first - placed.y;
    const ptrdiff_t down = placed.flip_y ? -stride : stride;
    ptrdiff_t place = static_cast<ptrdiff_t>(line) * stride + column;
    uint16_t *to = strip.line(first) + left;
    for (int y = first; y < end; y++, place += down, to += strip.width) {
      if (pixels != nullptr)
        copy_through(to, pixels + place, step, count, through);
      else
        copy_palette(to, count, source, source.first + static_cast<size_t>(place), step,
                     through.weight);
    }
    return;
  }
  const Placed::Lines lines(placed, picture.width, picture.height);
  for (int y = first; y < end; y++) {
    int left = thing.left, right = thing.right;
    const Walk walk = lines.along(y, left, right);
    uint16_t *const to = strip.line(y) + left;
    if (pixels != nullptr)
      walk_through(to, right - left, pixels, stride, walk, through);
    else
      walk_palette(to, right - left, source, source.first, walk, through.weight);
  }
}

void Renderer::draw_tiles(const Thing &thing, const Tiles &map, const Strip &strip) {
  const Source &source = map.source;
  const Placed &placed = map.placed;
  const Through through = thing.through(source);
  const int stride = source.stride, columns = map.columns, tile_width = map.tile_width,
            tile_height = map.tile_height, beside = map.beside, tiles = map.tiles,
            empty = map.empty;
  const int width = columns * tile_width, height = map.rows * tile_height;
  const uint16_t *const pixels = source.indices == nullptr ? source.colors : nullptr;
  const bool as_it_is = pixels != nullptr && !through.keyed && through.weight == kFull;
  // (Numbers are less than 256, for which this is as good as a division, and takes less time)
  const int inverse = 65536 / beside + 1;
  const uint8_t *const numbers = map.numbers;
  const auto tile_lines = static_cast<size_t>(tile_height) * static_cast<size_t>(stride);
  constexpr size_t kNone = std::numeric_limits<size_t>::max();
  // The place of its first pixel
  const auto tile_at = [=, first_place = source.first](int column, int row) {
    const int tile = numbers[row * columns + column];
    if (tile >= tiles || tile == empty)
      return kNone;
    const int above = tile * inverse >> 16;
    return first_place + static_cast<size_t>(above) * tile_lines +
           static_cast<size_t>((tile - above * beside) * tile_width);
  };
  const auto around = [](int v, int size) { return v % size + (v % size < 0 ? size : 0); };
  const int first = std::max(thing.top, strip.first), end = std::min(thing.bottom, strip.end);
  if (placed.upright) {
    for (int y = first; y < end; y++) {
      const int line = map.repeat ? around(y - placed.y, height) : y - placed.y;
      const int row = line / tile_height, down = line % tile_height;
      const int from = map.repeat ? around(thing.left - placed.x, width) : thing.left - placed.x;
      int column = from / tile_width, across = from % tile_width;
      uint16_t *to = strip.line(y) + thing.left;
      for (int left = thing.right - thing.left; left > 0;) {
        const int count = std::min(tile_width - across, left);
        if (size_t place = tile_at(column, row); place != kNone) {
          place +=
              static_cast<size_t>(down) * static_cast<size_t>(stride) + static_cast<size_t>(across);
          if (as_it_is)
            copy(to, pixels + place, count);
          else if (pixels != nullptr)
            copy_through(to, pixels + place, 1, count, through);
          else
            copy_palette(to, count, source, place, 1, through.weight);
        }
        to += count;
        left -= count;
        across = 0;
        if (++column == columns)
          column = 0;
      }
    }
    return;
  }
  const Placed::Lines lines(placed, width, height);
  // Steps in a map that repeats, the shortest way
  const auto shortest = [](float v, int size) {
    const float all = static_cast<float>(size);
    return static_cast<uint32_t>(nearest_fixed(v - std::round(v / all) * all));
  };
  const uint32_t step_u = shortest(placed.u_x, width), step_v = shortest(placed.v_x, height);
  // Back into the map from less than its size beyond it (what is less than 0 is a very large
  // number)
  const auto wrap = [](uint32_t &place, uint32_t step, uint32_t limit) {
    if (place >= limit)
      place += static_cast<int32_t>(step) < 0 ? limit : 0U - limit;
  };
  // How many steps it is to the end of a tile, from a place in it
  const auto steps_to = [](uint32_t place, uint32_t step, uint32_t size) {
    const auto way = static_cast<int32_t>(step);
    if (way == 0)
      return std::numeric_limits<uint32_t>::max();
    return way > 0 ? (size - 1 - place) / step + 1 : place / (0U - step) + 1;
  };
  for (int y = first; y < end; y++) {
    int left = thing.left, right = thing.right;
    Walk walk;
    if (map.repeat) {
      // From where it is in the map
      const auto within = [](float v, int size) {
        const float turn = v / static_cast<float>(size);
        const float part = (turn - std::floor(turn)) * static_cast<float>(size);
        return static_cast<uint32_t>(
            std::clamp(to_fixed(part), int32_t{0}, static_cast<int32_t>((size << 16) - 1)));
      };
      const float across = static_cast<float>(left) + 0.5f, down = static_cast<float>(y) + 0.5f;
      walk = {.u = within(placed.u0 + across * placed.u_x + down * placed.u_y, width),
              .v = within(placed.v0 + across * placed.v_x + down * placed.v_y, height),
              .step_u = step_u,
              .step_v = step_v};
    } else {
      walk = lines.along(y, left, right);
    }
    uint16_t *to = strip.line(y) + left;
    while (left < right) {
      const int column = static_cast<int>(walk.u >> 16) / tile_width,
                row = static_cast<int>(walk.v >> 16) / tile_height;
      // Go on in this tile as long as it is the same one
      Walk in_tile = walk;
      in_tile.u -= static_cast<uint32_t>(column * tile_width) << 16;
      in_tile.v -= static_cast<uint32_t>(row * tile_height) << 16;
      const uint32_t steps =
          std::min({steps_to(in_tile.u, walk.step_u, static_cast<uint32_t>(tile_width) << 16),
                    steps_to(in_tile.v, walk.step_v, static_cast<uint32_t>(tile_height) << 16),
                    static_cast<uint32_t>(right - left)});
      if (const size_t place = tile_at(column, row); place != kNone) {
        const int count = static_cast<int>(steps);
        if (pixels != nullptr)
          walk_through(to, count, pixels + place, stride, in_tile, through);
        else
          walk_palette(to, count, source, place, in_tile, through.weight);
      }
      to += steps;
      left += static_cast<int>(steps);
      walk.u += steps * walk.step_u;
      walk.v += steps * walk.step_v;
      if (map.repeat) {
        wrap(walk.u, step_u, lines.limit_u);
        wrap(walk.v, step_v, lines.limit_v);
      }
    }
  }
}

namespace {
/// How much of a pixel there is of what is within a radius of something.
class Reach {
public:
  explicit Reach(float radius)
      : radius_(radius)
      , squared_(radius * radius + 0.25f)
      , half_part_(radius >= 4 ? 0.5f / radius : 0) {}

  /// Whether at_squared() does without a root, as it is as good near the edge of what is not small.
  bool is_large() const { return half_part_ > 0; }
  /// At a distance from it: 1 half a pixel inside, or more than that, and 0 half a pixel outside,
  /// or less.
  ESPP_RENDER2D_INLINE float at(float distance) const { return 0.5f + radius_ - distance; }
  /// @param squared The square of the distance.
  ESPP_RENDER2D_INLINE float at_squared(float squared) const {
    return is_large() ? 0.5f + (squared_ - squared) * half_part_ : at(root(squared));
  }

  /// The same for a line of pixels: what there is of one is `level + slope * across * across`.
  struct Rim {
    float level, slope;
  };
  /// @param squared The square of how far the line is from it.
  Rim rim(float squared) const {
    return {.level = 0.5f + (squared_ - squared) * half_part_, .slope = -half_part_};
  }
  /// What is beyond it, and not within.
  Rim beyond(float squared) const {
    return {.level = 0.5f - (squared_ - squared) * half_part_, .slope = half_part_};
  }

private:
  float radius_, squared_, half_part_;
};

/// A shape as it is in the picture: its corners, two or more, and all that is within a radius of
/// what is between them. It is made for a few lines, and then asked for each of them.
class Outline {
public:
  struct Edge {
    float from_x, from_y, to_x, to_y, along_x, along_y, out_x, out_y, length;
    float place; ///< how far out it is from (0, 0)
    float slope; ///< to the right from one line to the next
    bool level;  ///< there are no sides then
    /// Where it is, and from which line to which, if it is moved outward to where there may be some
    /// of a pixel.
    float outer_x, outer_y, low, high;
    /// How far out of it a place is, and how far along it from where it begins.
    ESPP_RENDER2D_INLINE float beyond(float x, float y) const {
      return out_x * x + out_y * y - place;
    }
    ESPP_RENDER2D_INLINE float along(float x, float y) const {
      return along_x * (x - from_x) + along_y * (y - from_y);
    }
  };

  /// @param room For as many edges as there are corners.
  Outline(std::span<const Vector> corners, float radius, Edge *room)
      : corners_(corners)
      , edges_(room)
      , radius_(radius)
      , reach_(radius) {
    float area = 0, round = 0; // twice the area, and how long all edges are together
    for (size_t i = 0; i < corners.size(); i++) {
      const Vector from = corners[i], to = corners[i + 1 < corners.size() ? i + 1 : 0],
                   way = to - from;
      const float squared = way.magnitude_squared(), // (no two are the same)
          inverse = one_over_root(squared);
      Edge &edge = edges_[i];
      edge.from_x = from.x();
      edge.from_y = from.y();
      edge.to_x = to.x();
      edge.to_y = to.y();
      edge.along_x = way.x() * inverse;
      edge.along_y = way.y() * inverse;
      edge.out_x = edge.along_y; // (the corners follow one another clockwise, as y is down)
      edge.out_y = -edge.along_x;
      edge.length = squared * inverse;
      round += edge.length;
      area += (from - corners[0]).cross(way);
      edge.place = edge.out_x * from.x() + edge.out_y * from.y();
      edge.level = std::abs(edge.along_y) < 1e-6f;
      if (edge.level)
        continue;
      edge.slope = edge.along_x / edge.along_y;
      const float reach = radius + kSeen, end = to.y() + edge.out_y * reach;
      edge.outer_x = from.x() + edge.out_x * reach;
      edge.outer_y = from.y() + edge.out_y * reach;
      edge.low = std::min(edge.outer_y, end);
      edge.high = std::max(edge.outer_y, end);
    }
    // (Two corners have none, and what is thinner than 1/500 of a pixel is as good without)
    has_inside_ = corners.size() > 2 && area > 2e-3f * round;
    deep_ = has_inside_ ? area / round : 0;
  }

  /// One with the same corners and another radius, which can also be less than 0: then it is only
  /// what is as far as that from all edges, or further. (It has not what some() needs.)
  Outline(const Outline &other, float radius)
      : Outline(other) {
    radius_ = radius;
    reach_ = Reach(radius);
  }

  /// How far the place in it that is furthest from its edge is from there, or a little more if it
  /// has more than three corners and is no rectangle.
  float depth() const {
    float deep = deep_; // as much as it is if a circle can touch all edges
    for (const Edge *edge = edges_, *const end = edge + corners_.size(); edge != end && deep > 0;
         edge++) {
      // and half as far as it is from an edge to what is on the other side
      const float wide = std::accumulate(
          corners_.begin(), corners_.end(), 0.0f, [edge](float most, const Vector &corner) {
            return std::max(most,
                            edge->place - edge->out_x * corner.x() - edge->out_y * corner.y());
          });
      deep = std::min(deep, 0.5f * wide);
    }
    return radius_ + deep;
  }

  /// How much of a pixel there is, from 0 to 1, or beyond those.
  ESPP_RENDER2D_INLINE float covered(float x, float y) const {
    // Next to an edge it is that which it is furthest out of, or least far in. (A line has two that
    // are the same)
    const Edge *nearest = edges_;
    float out = nearest->beyond(x, y);
    if (has_inside_) {
      const Edge *edge = nearest + 1;
      for (size_t left = corners_.size() - 1; left > 0; left--, edge++) {
        if (const float beyond = edge->beyond(x, y); beyond > out) {
          out = beyond;
          nearest = edge;
        }
      }
    }
    if (has_inside_ || corners_.size() == 2) {
      const float along = nearest->along(x, y);
      if (along >= 0 && along <= nearest->length)
        return reach_.at(has_inside_ ? out : std::abs(out));
      if (!has_inside_)
        return along < 0 ? at_corner(nearest->from_x, nearest->from_y, x, y)
                         : at_corner(nearest->to_x, nearest->to_y, x, y);
      if (out > 0) { // next to a corner it is beyond both of its edges
        const auto which = static_cast<size_t>(nearest - edges_), last = corners_.size() - 1;
        if (along < 0) {
          if (const Edge &before = edges_[which == 0 ? last : which - 1];
              before.along(x, y) >= before.length)
            return at_corner(nearest->from_x, nearest->from_y, x, y);
        } else if (edges_[which == last ? 0 : which + 1].along(x, y) <= 0) {
          return at_corner(nearest->to_x, nearest->to_y, x, y);
        }
      }
    }
    return covered_anywhere(x, y);
  }

  /// From where to where in a line there may be some of it. (Nothing, if `right` is before `left`.)
  ESPP_RENDER2D_INLINE void some(float y, float &left, float &right) const {
    left = std::numeric_limits<float>::max();
    right = -left;
    add_corners(y, radius_ + kSeen, left, right);
    for (const Edge *edge = edges_, *const end = edge + corners_.size(); edge != end; edge++) {
      if (edge->level || y < edge->low || y > edge->high)
        continue;
      const float x = edge->outer_x + (y - edge->outer_y) * edge->slope;
      left = std::min(left, x);
      right = std::max(right, x);
    }
  }

  /// From where to where in a line it is at most `beyond` out of it, or if that is less than 0, as
  /// far as that in it. (Nothing, if `right` is before `left`.)
  void within(float y, float beyond, float &left, float &right) const {
    const float reach = radius_ + beyond;
    constexpr float kMost = std::numeric_limits<float>::max();
    if (reach < 0) { // what is on the inner side of all edges
      left = has_inside_ ? -kMost : kMost;
      right = -left;
      for (const Edge *edge = edges_, *const end = edge + corners_.size(); edge != end; edge++) {
        // (The direction of one that is very short is not known well, and could cut off what is far
        // from it. If a longer one beside it goes the same way that tells as well)
        if (edge->length < 1.0f / 32 && (is_told_by(*edge, edge == edges_ ? end[-1] : edge[-1]) ||
                                         is_told_by(*edge, edge + 1 == end ? *edges_ : edge[1])))
          continue;
        const float line = edge->from_y + edge->out_y * reach;
        if (edge->level) {
          if (edge->out_y < 0 ? y < line : y > line)
            right = -kMost;
          continue;
        }
        const float x = edge->from_x + edge->out_x * reach + (y - line) * edge->slope;
        if (edge->out_x > 0)
          right = std::min(right, x);
        else
          left = std::max(left, x);
      }
      return;
    }
    left = kMost;
    right = -kMost;
    add_corners(y, reach, left, right);
    for (const Edge *edge = edges_, *const end = edge + corners_.size(); edge != end; edge++) {
      // (it ends right at the corner, and not where its direction and length say, which are
      // rounded: else a line of the picture could go between the two)
      const float from = edge->from_y + edge->out_y * reach, to = edge->to_y + edge->out_y * reach;
      if (edge->level || y < std::min(from, to) || y > std::max(from, to))
        continue;
      // (nor does one that is nearly level go beyond them)
      const float x = edge->out_x * reach + std::clamp(edge->from_x + (y - from) * edge->slope,
                                                       std::min(edge->from_x, edge->to_x),
                                                       std::max(edge->from_x, edge->to_x));
      left = std::min(left, x);
      right = std::max(right, x);
    }
  }

private:
  static ESPP_RENDER2D_INLINE float squared_distance(float x, float y) { return x * x + y * y; }
  /// Whether another edge is longer and has nearly the same direction.
  static bool is_told_by(const Edge &edge, const Edge &other) {
    return other.length > edge.length &&
           edge.along_x * other.along_x + edge.along_y * other.along_y > 0.99f;
  }
  ESPP_RENDER2D_INLINE float at_corner(float corner_x, float corner_y, float x, float y) const {
    return reach_.at_squared(squared_distance(x - corner_x, y - corner_y));
  }

  /// How much of a pixel there is, wherever it is, and also where edges are so short that their
  /// direction is not known well, which is a lot further along.
  ESPP_RENDER2D_NOINLINE float covered_anywhere(float x, float y) const {
    // The nearest edge tells, and also whether that is in or out. At a corner there are two of
    // them, and it is in if it is so for both
    constexpr float kBeside = 1.0f / 64;
    float nearest = std::numeric_limits<float>::max(); // squared
    float out = 0, past = 0; // how far out of it, and how far beyond its ends
    for (const Edge *edge = edges_, *const end = edge + corners_.size(); edge != end; edge++) {
      const float beyond = edge->beyond(x, y), along = edge->along(x, y);
      const float beside = std::max({-along, along - edge->length, 0.0f});
      const float squared = squared_distance(beyond, beside);
      const float same = 3e-4f + 5e-5f * squared; // as well as that is known
      if (squared >= nearest + same)
        continue;
      const bool nearer = squared < nearest - same;
      out = nearer ? beyond : std::max(out, beyond);
      past = nearer ? beside : std::min(past, beside);
      nearest = std::min(nearest, squared);
    }
    return has_inside_ && out <= 0 && past < kBeside ? reach_.at(out) : reach_.at_squared(nearest);
  }

  /// What of a line is as near as that to a corner.
  ESPP_RENDER2D_INLINE void add_corners(float y, float reach, float &least, float &most) const {
    for (const Vector &corner : corners_) {
      const float down = y - corner.y(), rest = reach * reach - down * down;
      if (rest < 0)
        continue;
      const float half = root(rest);
      least = std::min(least, corner.x() - half);
      most = std::max(most, corner.x() + half);
    }
  }

  std::span<const Vector> corners_;
  Edge *edges_;
  float radius_;
  Reach reach_;
  bool has_inside_{false};
  float deep_{0}; ///< how far it is from the edges to the middle, at most
};

/// The width of a line along an edge from which on no pixel is on both sides of it. (It is 1 but
/// for rounding)
constexpr float kThick = 0.999f;

/// Pixels next to each other, from one to that after the last one.
struct Span {
  int from{0}, to{0};
};
/// Those of some pixels that are between two places.
ESPP_RENDER2D_INLINE Span pixels_between(float left, float right, float low, float high) {
  left = std::max(left, low);
  right = std::min(right, high);
  return left < right ? Span{first_pixel(left), first_pixel(right)} : Span{};
}

/// Two rays from a place, and what is between them.
class Rays {
public:
  /// @param at Where they begin, and then their directions: from the first one it is clockwise.
  /// @param wide Whether there is more than half a turn between them.
  Rays(const Vector *at, bool wide)
      : at_(at[0])
      , from_(at[1])
      , to_(at[2])
      , wide_(wide)
      , same_(from_.dot(to_))
      , first_(from_, 1)
      , second_(to_, -1) {}

  /// How much of a pixel is between them, from 0 to 1.
  float covered(float x, float y) const {
    // On which side of each ray it is. Of less than half a turn that is what is on the right side
    // of both, and else it is all but what is on the wrong side of both
    const Vector place = Vector(x, y) - at_;
    const auto part = [&](float inward) { return std::clamp(0.5f + inward, 0.0f, 1.0f); };
    const float sign = wide_ ? -1.0f : 1.0f, a = part(sign * from_.cross(place)),
                b = part(sign * place.cross(to_));
    // Where both go through a pixel: as if they were next to each other, or at a right angle, or
    // one line, and what is between those
    const float across = a * b, other = same_ > 0 ? std::max(a + b - 1, 0.0f) : std::min(a, b),
                both = across + std::abs(same_) * (other - across);
    return wide_ ? 1 - both : both;
  }

  /// Some pixels of a line that are between them, or through which one of them goes.
  struct Zone {
    int from, to;
    bool on_ray;
  };
  /// @param y The line.
  /// @param some Which of its pixels to look at.
  /// @param zones What there is between them of those, one after another.
  /// @return How many zones that are.
  size_t find(float y, const Span &some, std::array<Zone, 5> &zones) const {
    const float down = y - at_.y(), low = static_cast<float>(some.from),
                high = static_cast<float>(some.to);
    const Side a = first_.in_line(at_.x(), down, low, high),
               b = second_.in_line(at_.x(), down, low, high);
    size_t count = 0;
    for (int x = some.from, end = 0; x < some.to; x = end) {
      end = some.to; // or where a ray begins or ends to go through a pixel
      for (const int next : {a.from, a.to, b.from, b.to}) {
        if (next > x && next < end)
          end = next;
      }
      const bool on_a = a.is_through(x), on_b = b.is_through(x);
      bool on_ray = on_a || on_b;
      // Which of them counts: with more than half a turn one side that is right is enough
      if ((!on_a && a.is_right(x) == wide_) || (!on_b && b.is_right(x) == wide_)) {
        if (!wide_)
          continue;
        on_ray = false;
      } else if (!on_ray && wide_) {
        continue;
      }
      zones[count++] = {x, end, on_ray};
    }
    return count;
  }

private:
  /// Where a ray goes through a line of pixels.
  struct Side {
    int from{0}, to{0};
    bool before{true}; ///< whether pixels before it are on its right side
    bool is_through(int x) const { return x >= from && x < to; }
    bool is_right(int x) const { return (x < from) == before; }
  };
  /// One of them. How far a place is on its right side is `level * down - slope * across`.
  struct Ray {
    float level, slope;
    float to_right,
        half; ///< how far it goes to the right in a line, and half of what it goes through

    Ray(const Vector &way, float sign)
        : level(sign * way.x())
        , slope(sign * way.y())
        , to_right(std::abs(slope) < 1e-6f ? 0 : level / slope)
        , half(std::abs(slope) < 1e-6f ? 0 : 0.5f / std::abs(slope)) {}

    /// Before it all of a pixel is on one side of it, and after it on the other.
    Side in_line(float x, float down, float low, float high) const {
      if (half > 0) {
        const float middle = x + down * to_right;
        return {first_pixel(std::clamp(middle - half, low, high)),
                first_pixel(std::clamp(middle + half, low, high)), slope > 0};
      }
      const float inward = level * down; // the same for all of the line
      const int first = static_cast<int>(low), end = static_cast<int>(high);
      return std::abs(inward) < 0.5f ? Side{first, end, false} : Side{end, end, inward > 0};
    }
  };

  Vector at_, from_, to_;
  bool wide_;
  float same_; ///< 1 if they are the same direction, and -1 if one is the other way round
  Ray first_, second_;
};

/// All that is within a radius of a place, or a ring of it, and of either the part that is between
/// two rays. What there is of a pixel is worked out from the outside to where there is all of one.
class Round {
public:
  /// What it is drawn with.
  struct Paint {
    uint32_t over; ///< its color, see spread()
    float part;    ///< how opaque it is, of kFull
  };

  /// @param line How wide the ring is, or 0 for all of it.
  Round(const Vector &center, float radius, float line, const Paint &paint)
      : x_(center.x())
      , y_(center.y())
      , paint_(paint)
      , outer_(radius)
      , inner_(radius - line)
      , has_hole_(line > 0 && line < radius)
      , is_large_(outer_.is_large() && (!has_hole_ || (inner_.is_large() && line > kThick)))
      , most_(std::min(2 * (radius - line), 1.0f))
      , some_(square(radius + kSeen))
      , all_(!has_hole_ && radius > 0.5f ? square(radius - 0.5f) : 0)
      , hole_(square(radius - line + 0.5f))
      , hollow_(radius - line > 0.5f ? square(radius - line - 0.5f) : 0) {}

  /// @param line The pixels of a line of the picture.
  /// @param middle Where it is.
  /// @param low, high Which of its pixels to look at.
  void draw(uint16_t *line, float middle, float low, float high, const Rays *rays, uint16_t color,
            uint32_t weight) const {
    const float squared = square(middle - y_);
    if (squared >= some_)
      return;
    const float reach = root(some_ - squared);
    const Span some = pixels_between(x_ - reach, x_ + reach, low, high);
    if (some.from >= some.to)
      return;
    // On each side of the hole, or of its middle if no pixel is all in it. Without it there is only
    // the left one
    const bool in_hole = has_hole_ && squared < hole_;
    Span left = some, right{some.to, some.to};
    if (in_hole) {
      const float half = squared < hollow_ ? root(hollow_ - squared) : 0;
      left.to = std::clamp(first_pixel(x_ - half), some.from, some.to);
      right.from = std::clamp(first_pixel(x_ + half), left.to, some.to);
    }
    const auto outside = outer_.rim(squared), inside = inner_.beyond(squared);
    std::array<Rays::Zone, 5> zones; // (not all set to anything, as that takes time)
    zones[0] = {some.from, some.to, false};
    const size_t count = rays != nullptr ? rays->find(middle, some, zones) : 1;
    for (size_t i = 0; i < count; i++) {
      const auto &zone = zones[i];
      for (const bool is_left : {true, false}) {
        const Span &side = is_left ? left : right;
        int from = std::max(side.from, zone.from), to = std::min(side.to, zone.to);
        if (from >= to)
          continue;
        if (zone.on_ray) {
          any(line, from, to, 1, middle, rays);
          continue;
        }
        // From the left up to the first one that is all there, and from the right down to the last
        // one
        if (!is_large_) {
          from = any(line, from, to, 1, middle, nullptr);
          if (from == to)
            continue;
          to = any(line, to - 1, from, -1, middle, nullptr);
        } else {
          // (each time only one of the edges is looked at, so if they are not the same the first
          // one that is there may still be in the other)
          from = rim(line, from, to, 1, is_left ? outside : inside);
          to = rim(line, to - 1, from - 1, -1, is_left && in_hole ? inside : outside);
        }
        fill(line + from, to + 1 - from, color, weight);
      }
    }
  }

private:
  static ESPP_RENDER2D_INLINE float square(float v) { return v * v; }
  ESPP_RENDER2D_INLINE void put(uint16_t &pixel, float covered) const {
    if (const auto weight = static_cast<uint32_t>(covered * paint_.part + 0.5f); weight > 0)
      pixel = blend(paint_.over, pixel, weight);
  }

  /// One pixel after another, as long as there is not all of one.
  /// @param x The first one.
  /// @param end The one after the last.
  /// @param step To the next one: 1 or -1.
  /// @return The first one of which there is all, or `end`.
  ESPP_RENDER2D_NOINLINE int rim(uint16_t *line, int x, int end, int step,
                                 const Reach::Rim &of) const {
    const float center = x_ - 0.5f, level = of.level, slope = of.slope;
    for (; x != end; x += step) {
      const float covered = level + slope * square(static_cast<float>(x) - center);
      if (covered >= 1)
        break;
      if (covered > 0)
        put(line[x], covered);
    }
    return x;
  }

  /// The same for a small one, or one whose line is as thin as a pixel, and where a ray goes
  /// through (it does not end there).
  ESPP_RENDER2D_NOINLINE int any(uint16_t *line, int x, int end, int step, float middle,
                                 const Rays *rays) const {
    const float squared = square(middle - y_);
    for (; x != end; x += step) {
      const float at = static_cast<float>(x) + 0.5f, distance = square(at - x_) + squared;
      if (distance < all_ && rays == nullptr)
        break; // (known without a root)
      float covered = std::min(outer_.at_squared(distance), 1.0f);
      if (has_hole_)
        covered -= std::clamp(inner_.at_squared(distance), 0.0f, most_);
      if (rays != nullptr)
        covered *= rays->covered(at, middle);
      else if (covered >= 1)
        break;
      if (covered > 0)
        put(line[x], covered);
    }
    return x;
  }

  float x_, y_;
  Paint paint_;
  Reach outer_, inner_;
  bool has_hole_;
  bool is_large_; ///< so large that no pixel is on both edges, and neither takes a root
  float most_;    ///< how much of a pixel the hole has at most, as it may be very small
  /// Squares of how far from its middle there may be some of it, and there is all of a pixel if it
  /// has no hole, and there may be some and there is all of the hole.
  float some_, all_, hole_, hollow_;
};

/// What is in an outline, or a line along it on its inner side. It is worked out from the outside
/// to where there is all of a pixel, as for a Round.
class Straight {
public:
  /// @param hole What is not there, or none.
  /// @param line How wide the line is then.
  /// @param most How much of a pixel the hole has at most, as it may be very small.
  Straight(const Outline &all, const Outline *hole, float line, float most, uint16_t color,
           uint32_t weight)
      : all_(all)
      , hole_(hole)
      , is_thick_(line > kThick)
      , most_(most)
      , over_(spread(color))
      , part_(static_cast<float>(weight))
      , color_(color)
      , weight_(weight) {}

  /// As for a Round.
  void draw(uint16_t *line, float middle, float low, float high) const {
    float left, right;
    all_.some(middle, left, right);
    const Span some = pixels_between(left, right, low, high);
    if (some.from >= some.to)
      return;
    if (hole_ != nullptr) {
      low = static_cast<float>(some.from);
      high = static_cast<float>(some.to);
      hole_->within(middle, 0.5f, left, right);
      if (const Span hole = pixels_between(left, right, low, high); hole.from < hole.to) {
        hole_->within(middle, -0.5f, left, right);
        Span hollow = pixels_between(left, right, low, high);
        hollow = {std::max(hollow.from, hole.from), std::min(hollow.to, hole.to)};
        if (hollow.from >= hollow.to)
          hollow = {hole.from, hole.from};
        const int from = edge(line, some.from, hole.from, 1, middle),
                  to = edge(line, some.to - 1, hole.to - 1, -1, middle);
        fill(line + from, hole.from - from, color_, weight_);
        fill(line + hole.to, to + 1 - hole.to, color_, weight_);
        in_hole(line, hole.from, hollow.from, middle);
        in_hole(line, hollow.to, hole.to, middle);
        return;
      }
    }
    // From the left up to the first pixel that is all there, and from the right down to the last
    // one
    if (const int from = edge(line, some.from, some.to, 1, middle); from < some.to) {
      const int to = edge(line, some.to - 1, from, -1, middle);
      fill(line + from, to + 1 - from, color_, weight_);
    }
  }

private:
  ESPP_RENDER2D_INLINE uint32_t weight_of(float covered) const {
    return covered > 0 ? static_cast<uint32_t>(std::min(covered, 1.0f) * part_ + 0.5f) : 0;
  }
  /// How much of a pixel is in an outline, up to `most`.
  static ESPP_RENDER2D_NOINLINE float part_of(const Outline &outline, int x, float middle,
                                              float most) {
    return std::clamp(outline.covered(static_cast<float>(x) + 0.5f, middle), 0.0f, most);
  }
  /// And in the line along it.
  float part_at(int x, float middle, bool in_hole) const {
    // (all of a pixel that is in the hole is in the shape, but for a line that is thinner than one)
    const float all = in_hole && is_thick_ ? 1 : part_of(all_, x, middle, 1);
    return in_hole ? all - part_of(*hole_, x, middle, most_) : all;
  }

  /// Along the upper or lower edge of a box it is the same for many pixels. It is so between two of
  /// them if it is the same in the middle, as the shape has no hollows, nor has the hole.
  /// @param x The first one, whose weight is known.
  /// @param count How many there are at most.
  /// @param step To the next one: 1 or -1.
  /// @return How many are drawn, all of them or none.
  ESPP_RENDER2D_NOINLINE int same(uint16_t *line, int x, int count, int step, float middle,
                                  bool in_hole, uint32_t weight) const {
    count = std::min(count, 256);
    const int last = x + (count - 1) * step, between = x + count / 2 * step;
    if (weight_of(part_at(last, middle, in_hole)) != weight ||
        weight_of(part_at(between, middle, in_hole)) != weight)
      return 0;
    // What there is of a line that is thinner than a pixel may have a hump all the same: it is what
    // there is of the shape less that of the hole. But neither of these has one
    const auto is_even = [&](const Outline &outline, float most) {
      const float part = part_of(outline, x, middle, most);
      return std::abs(part_of(outline, last, middle, most) - part) < 1.0f / 128 &&
             std::abs(part_of(outline, between, middle, most) - part) < 1.0f / 128;
    };
    if (in_hole && !is_thick_ && !(is_even(all_, 1) && is_even(*hole_, most_)))
      return 0;
    fill(line + std::min(x, last), weight > 0 ? count : 0, color_, weight);
    return count;
  }

  /// One pixel after another, as long as there is not all of one.
  /// @return The first one of which there is all, or `end`, the one after the last.
  ESPP_RENDER2D_NOINLINE int edge(uint16_t *line, int x, int end, int step, float middle) const {
    uint32_t before = kFull + 1;
    for (int ask = 0; x != end; x += step, ask--) {
      const float covered = all_.covered(static_cast<float>(x) + 0.5f, middle);
      if (covered >= 1)
        break;
      const uint32_t weight = weight_of(covered);
      if (weight == before && ask <= 0) { // (not for each again if it is not)
        if (const int left = (end - x) * step; left >= 16) {
          if (const int count = same(line, x, left, step, middle, false, weight); count > 0) {
            x += (count - 1) * step;
            continue;
          }
          ask = 16;
        }
      }
      before = weight;
      if (weight > 0)
        line[x] = blend(over_, line[x], weight);
    }
    return x;
  }

  /// Pixels that may be in the hole.
  void in_hole(uint16_t *line, int x, int end, float middle) const {
    uint32_t before = kFull + 1;
    for (int ask = 0; x < end; x++, ask--) { // (as for an edge)
      const uint32_t weight = weight_of(part_at(x, middle, true));
      if (weight == before && ask <= 0 && end - x >= 16) {
        if (const int count = same(line, x, end - x, 1, middle, true, weight); count > 0) {
          x += count - 1;
          continue;
        }
        ask = 16;
      }
      before = weight;
      if (weight > 0)
        line[x] = blend(over_, line[x], weight);
    }
  }

  const Outline &all_;
  const Outline *hole_;
  bool is_thick_;
  float most_;
  uint32_t over_;
  float part_;
  uint16_t color_;
  uint32_t weight_;
};
} // namespace

void Renderer::draw_shape(const Thing &thing, const Strip &strip) const {
  const auto &shape = *std::get_if<Outlined>(&thing.what);
  const int first = std::max(thing.top, strip.first), end = std::min(thing.bottom, strip.end),
            plain = std::clamp(int{shape.plain}, first, end),
            plain_end = std::clamp(int{shape.plain_end}, plain, end);
  if (shape.count == 1) {
    draw_round(thing, shape, strip);
    return;
  }
  if (plain < plain_end)
    draw_plain(thing, shape, {.first = plain, .end = plain_end}, strip);
  if (plain > first)
    draw_edges(thing, shape, {.first = first, .end = plain}, strip);
  if (plain_end < end)
    draw_edges(thing, shape, {.first = plain_end, .end = end}, strip);
}

/// Lines of an upright box that are not next to its round corners: all of each pixel is in it, or
/// in the line along its edge, or none.
void Renderer::draw_plain(const Thing &thing, const Outlined &shape, const Lines &lines,
                          const Strip &strip) const {
  // What is on the left, or all of it, and what is on the right
  const int left = thing.left, right_end = thing.right;
  int left_end = right_end, right = right_end;
  if (shape.line > 0) {
    const Vector *const corners = corners_.get() + shape.first; // (any two that are not neighbors)
    const auto pixel = [](float place) { return whole(place + 0.5f); };
    const float reach = shape.radius - shape.line;
    const float low = std::min(corners[0].x(), corners[2].x()),
                high = std::max(corners[0].x(), corners[2].x());
    left_end = std::min(pixel(low - reach), thing.right);
    right = std::max({pixel(high + reach), thing.left, left_end});
  }
  for (int y = lines.first; y < lines.end; y++) {
    uint16_t *const line = strip.line(y);
    fill(line + left, left_end - left, shape.color, thing.weight);
    fill(line + right, right_end - right, shape.color, thing.weight);
  }
}

/// What has one corner: a ball, a ring or a part of one.
void Renderer::draw_round(const Thing &thing, const Outlined &shape, const Strip &strip) const {
  const Vector *const corners = corners_.get() + shape.first;
  const Round round(corners[0], shape.radius, shape.line,
                    {.over = spread(shape.color), .part = static_cast<float>(thing.weight)});
  std::optional<Rays> rays;
  if (shape.as != Outlined::As::Shape)
    rays.emplace(corners, shape.as == Outlined::As::WidePart);
  const float low = static_cast<float>(thing.left), high = static_cast<float>(thing.right);
  const int end = std::min(thing.bottom, strip.end);
  for (int y = std::max(thing.top, strip.first); y < end; y++)
    round.draw(strip.line(y), static_cast<float>(y) + 0.5f, low, high, rays ? &*rays : nullptr,
               shape.color, thing.weight);
}

/// And lines of any other shape.
void Renderer::draw_edges(const Thing &thing, const Outlined &shape, const Lines &lines,
                          const Strip &strip) const {
  std::array<Outline::Edge, kMostCorners> room; // (not set to anything, as that takes time)
  const Outline outline({corners_.get() + shape.first, shape.count}, shape.radius, room.data());
  // (Where the edges are is too large for an ESP32 to reach what is beside it at once)
  const auto draw = [&](const Outline *hole, float most) ESPP_RENDER2D_NOINLINE {
    const Straight straight(outline, hole, shape.line, most, shape.color, thing.weight);
    const float low = static_cast<float>(thing.left), high = static_cast<float>(thing.right);
    for (int y = lines.first; y < lines.end; y++)
      straight.draw(strip.line(y), static_cast<float>(y) + 0.5f, low, high);
  };
  if (const float deep = shape.line > 0 ? outline.depth() - shape.line : 0; deep > 0) {
    const Outline hole(outline, shape.radius - shape.line);
    draw(&hole, std::min(2 * deep, 1.0f));
    return;
  }
  draw(nullptr, 1);
}

namespace {
/// A line from one corner of a path to the next, with round ends.
struct Stroke {
  float x, y;                     ///< where it begins
  float along_x, along_y, length; ///< its direction, a unit vector
  float left, right, top, bottom; ///< what there may be some of it between
  /// How far it goes to the right from one line of pixels to the next, and half of how many it goes
  /// through in each. (One that is nearly level goes through all from its left to its right.)
  float slope, wide;

  void set(const Vector &from, const Vector &to, float reach) {
    x = from.x();
    y = from.y();
    left = std::min(x, to.x()) - reach;
    right = std::max(x, to.x()) + reach;
    top = std::min(y, to.y()) - reach;
    bottom = std::max(y, to.y()) + reach;
    const Vector way = to - from;
    // (one between two points that are the same goes to the right, and ends there)
    const float squared = way.magnitude_squared();
    const bool is_point = squared < 1e-6f;
    const float inverse = is_point ? 0 : one_over_root(squared);
    length = squared * inverse;
    along_x = is_point ? 1 : way.x() * inverse;
    along_y = way.y() * inverse;
    slope = 0;
    wide = 4 * kFarBeside;
    if (std::abs(along_y) > 1e-3f) {
      const float inverse_y = 1 / along_y;
      slope = along_x * inverse_y;
      wide = reach * std::abs(inverse_y);
    }
  }

  /// How far a pixel is from it.
  ESPP_RENDER2D_INLINE float distance(float across, float down) const {
    const float along = across * along_x + down * along_y,
                beside = across * along_y - down * along_x,
                beyond = along < 0 ? -along : along - length;
    return beyond > 0 ? root(beside * beside + beyond * beyond) : std::abs(beside);
  }
};

/// Lines from each corner to the next. Where two of them meet a pixel has as much as in the one
/// that has more of it. (What it takes room for is not in it: an ESP32 takes several instructions
/// to reach what is further than 1 KB away)
class Path {
public:
  static constexpr size_t kMost = 32; ///< of those lines at once
  static constexpr int kAtOnce = 256; ///< pixels

  /// @param room For so many of them.
  /// @param weights For so many pixels.
  Path(std::span<const Vector> corners, float radius, uint16_t color, uint32_t weight, Stroke *room,
       uint8_t *weights)
      : strokes_(room)
      , weights_(weights)
      , corners_(corners.data())
      , all_(corners.size() - 1)
      , radius_(radius)
      , part_(static_cast<float>(weight))
      , over_(spread(color))
      , color_(color) {}

  /// Find those that go through some lines of the picture, as many as there is room for.
  /// @param first, end These lines.
  /// @param left, right And which of their pixels.
  /// @return Whether that is all of them.
  bool find(int first, int end, int left, int right) {
    next_ = 0;
    find_more(first, end, left, right);
    return next_ == all_;
  }
  /// Whether there are so few that they could as well be those of more lines.
  bool has_room() const { return count_ < kMost / 3; }

  /// @param line The pixels of a line of the picture, for which find() has been called.
  /// @param row Which one.
  /// @param left, right Which of its pixels to look at.
  /// @param is_split Whether find() has not found all of them, which can be if it is just this
  /// line.
  void draw(uint16_t *line, int row, int left, int right, bool is_split) {
    for (int first = left; first < right; first += kAtOnce) {
      const int end = std::min(first + kAtOnce, right);
      Span there{end, first}; // where there is something
      if (is_split)
        find(row, row + 1, first, end);
      add(there, row, first, end);
      while (next_ != all_) {
        find_more(row, row + 1, first, end);
        add(there, row, first, end);
      }
      const uint8_t *weight = weights_ + (there.from - first);
      for (int x = there.from; x < there.to; x++, weight++) {
        if (*weight == kFull)
          line[x] = color_;
        else if (*weight > 0)
          line[x] = blend(over_, line[x], *weight);
      }
    }
  }

private:
  void find_more(int first, int end, int left, int right) {
    // (a little further than they reach: so it is add() that tells for each line of the picture,
    // and not how many of them there are at once)
    const float reach = radius_ + kSeen + 0.01f, above = static_cast<float>(first) + 0.5f - reach,
                below = static_cast<float>(end) - 0.5f + reach,
                before_all = static_cast<float>(left) - reach,
                after_all = static_cast<float>(right) + reach;
    // Whether a corner is above all of that, -1, or below it, 1
    const auto side = [above, below](const Vector &corner) {
      return corner.y() < above ? -1 : corner.y() > below ? 1 : 0;
    };
    const auto is_beside = [before_all, after_all](float a, float b) {
      return std::max(a, b) < before_all || std::min(a, b) > after_all;
    };
    count_ = 0;
    size_t next = next_;
    for (int before = side(corners_[next]); next < all_; next++) {
      const Vector &from = corners_[next], &to = corners_[next + 1];
      const int after = side(to);
      if (before * after <= 0 && !is_beside(from.x(), to.x())) { // (most are above or below)
        if (count_ == kMost)
          break;
        strokes_[count_++].set(from, to, radius_ + kSeen);
      }
      before = after;
    }
    next_ = next;
  }

  /// @param there What has a weight so far, and then what has one with those that were found.
  ESPP_RENDER2D_NOINLINE void add(Span &there, int row, int first, int end) const {
    const float middle = static_cast<float>(row) + 0.5f, low = static_cast<float>(first),
                high = static_cast<float>(end), most = radius_ + 0.5f, part = part_;
    const auto weight_of = [first, weights = weights_](int x) -> uint8_t & {
      return weights[x - first];
    };
    auto [from, to] = there;
    for (const Stroke *stroke = strokes_, *const last = stroke + count_; stroke != last; stroke++) {
      if (middle < stroke->top || middle > stroke->bottom)
        continue;
      const float down = middle - stroke->y, at = stroke->x + down * stroke->slope;
      const Span some = pixels_between(std::max(stroke->left, at - stroke->wide),
                                       std::min(stroke->right, at + stroke->wide), low, high);
      if (some.from >= some.to)
        continue;
      if (from >= to)
        from = to = some.from;
      // (there may be a gap to what there is so far)
      for (; to < some.from; to++)
        weight_of(to) = 0;
      for (; from > some.to; from--)
        weight_of(from - 1) = 0;
      for (int x = some.from; x < some.to; x++) {
        const float covered =
            most - stroke->distance(static_cast<float>(x) + 0.5f - stroke->x, down);
        int weight = covered > 0 ? static_cast<int>(std::min(covered, 1.0f) * part + 0.5f) : 0;
        if (x >= from && x < to)
          weight = std::max(int{weight_of(x)}, weight);
        weight_of(x) = static_cast<uint8_t>(weight);
      }
      from = std::min(from, some.from);
      to = std::max(to, some.to);
    }
    there = {from, to};
  }

  Stroke *strokes_;
  uint8_t *weights_; ///< of some pixels of a line
  const Vector *corners_;
  size_t all_;                ///< how many there are
  size_t next_{0}, count_{0}; ///< the first one that was not looked at, and how many were found
  float radius_, part_;
  uint32_t over_;
  uint16_t color_;
};
} // namespace

void Renderer::draw_path(const Thing &thing, const Strip &strip) const {
  const auto &shape = *std::get_if<Outlined>(&thing.what);
  std::array<Stroke, Path::kMost> room; // (neither is set to anything, as that takes time)
  std::array<uint8_t, Path::kAtOnce> weights;
  Path path({corners_.get() + shape.first, shape.count}, shape.radius, shape.color, thing.weight,
            room.data(), weights.data());
  const int last = std::min(thing.bottom, strip.end);
  int lines = strip.end - strip.first; // at once, as many as there is room for all that is in them
  for (int y = std::max(thing.top, strip.first), end = y; y < last; y = end) {
    lines = std::min(lines, last - y);
    bool is_all = path.find(y, y + lines, thing.left, thing.right);
    while (!is_all && lines > 1) {
      lines /= 2;
      is_all = path.find(y, y + lines, thing.left, thing.right);
    }
    end = y + lines;
    if (path.has_room())
      lines *= 2;
    for (int row = y; row < end; row++)
      path.draw(strip.line(row), row, thing.left, thing.right, !is_all);
  }
}

void Renderer::draw_area(const Thing &thing, const Area &area, const Strip &strip) {
  const int last = std::min(thing.bottom, strip.end), count = thing.right - thing.left;
  for (int y = std::max(thing.top, strip.first); y < last; y++) {
    const uint16_t color =
        area.top == area.bottom ? area.top : mix(area.top, area.bottom, y - area.first, area.all);
    fill(strip.line(y) + thing.left, count, color, thing.weight);
  }
}

void Renderer::draw_letters(const Thing &thing, const Strip &strip) const {
  const auto &text = *std::get_if<Letters>(&thing.what);
  const Font &font = text.font;
  const std::string_view letters(letters_.get() + text.first, text.count);
  const int size = text.size, first = std::max(thing.top, strip.first),
            end = std::min(thing.bottom, strip.end);
  const Rect view{thing.left, first, thing.right - thing.left, end - first};
  if (font.glyphs.empty() && size == 1 && thing.weight == kFull) { // most are: a pixel for a bit
    draw_cells(strip.line(first), strip.width, view, font, letters, text.x, text.y, text.color);
    return;
  }
  std::array<uint32_t, 16> weights{}; // of a pixel that is covered so much
  const auto most = (1U << font.bits) - 1;
  for (uint32_t part = 1; part <= most; part++)
    weights[part] = (2 * thing.weight * part + most) / (2 * most);
  font.each_letter(letters, text.x, text.y, size, view, [&](char32_t code, int x, int y) {
    const Font::Letter letter = font.letter(code);
    const int left = x + letter.left * size, right = left + letter.width * size,
              top = y + letter.top * size;
    const int from = std::max({top, y, first}),
              bottom = std::min({top + letter.height * size, y + font.height * size, end});
    if (left >= thing.right || right <= thing.left || from >= bottom)
      return letter.advance * size;
    if (size == 1 && left >= thing.left && right <= thing.right) {
      draw_letter(strip.line(from) + left, strip.width, letter, from - top, bottom - top,
                  text.color, weights);
      return letter.advance;
    }
    draw_large_letter(strip.line(from), strip.width,
                      {thing.left, from, thing.right - thing.left, bottom - from}, letter, left,
                      top, size, text.color, weights);
    return letter.advance * size;
  });
}
