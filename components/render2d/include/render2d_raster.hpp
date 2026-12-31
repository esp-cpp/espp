#pragma once

#include <algorithm>
#include <cmath>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <span>
#include <string_view>
#include <utility>

#include "render2d_font.hpp"

namespace espp {
namespace render2d {

/// @brief Corner radii for Raster::rounded(), in clockwise order.
struct Radii {
  int top_left = 0;     ///< Top left, in pixels.
  int top_right = 0;    ///< Top right, in pixels.
  int bottom_right = 0; ///< Bottom right, in pixels.
  int bottom_left = 0;  ///< Bottom left, in pixels.
};

/// @brief Operations needed to draw text, widgets and instruments in absolute pixels.
/// @tparam T A drawing surface. Its clipped view supports the same drawing operations.
template <typename T>
concept Canvas = requires(const T &canvas, const Rect &rect, uint16_t color, const Font &font,
                          std::string_view value) {
  { canvas.visible(rect) } -> std::convertible_to<bool>;
  canvas.clipped(rect);
  canvas.dot(0, 0, color);
  canvas.fill(rect, color);
  canvas.line(0, 0, 1, 1, color);
  canvas.polyline(std::span<const PixelPoint>{}, color);
  canvas.arc(0, 0, 1, 0.f, 1.f, color, 1);
  canvas.rounded(rect, Radii{}, color, 0);
  { canvas.text(0, 0, value, color, 1, font, 0) } -> std::convertible_to<bool>;
};

/// @brief Draw directly into a strip, a frame buffer or an indexed image.
/// @tparam Plot Copyable callback taking an absolute column, row, run length and 16-bit color or
/// index.
///
/// Use screen-sized coordinates (signed 16-bit positions and extents), except line() which
/// also accepts distant endpoints.
/// Each operation clips its writes to the current bounds.
/// Angles are in radians, clockwise from the positive x axis. Raster owns no pixel storage.
///
/// \section render2d_raster_example Example
/// \snippet widgets_example.cpp raster example
template <typename Plot> class Raster {
public:
  /// @brief Make a drawing surface.
  /// @param clip Writable area in absolute pixels.
  /// @param put Called for horizontal runs of one or more pixels, always within the clip.
  Raster(Rect clip, Plot put)
      : bounds_(clip)
      , plot_(std::move(put)) {}

  /// @brief Limit subsequent drawing to part of this surface.
  /// @param r Destination rectangle in absolute pixels.
  /// @return A copy with the intersection of the two clip rectangles.
  Raster clipped(const Rect &r) const { return {intersection(bounds_, r), plot_}; }

  /// @brief Test whether a drawing can touch this strip.
  /// @param r Bounding rectangle of the drawing.
  /// @return True when the intersection contains at least one pixel.
  bool visible(const Rect &r) const {
    const auto area = intersection(bounds_, r);
    return area.width > 0 && area.height > 0;
  }

  /// @brief Draw a single pixel.
  /// @param x Horizontal position, in pixels.
  /// @param y Vertical position, in pixels.
  /// @param color RGB565 color or palette index.
  void dot(int x, int y, uint16_t color) const {
    if (x >= bounds_.x && x < bounds_.x + bounds_.width && y >= bounds_.y &&
        y < bounds_.y + bounds_.height)
      plot_(x, y, 1, color);
  }

  /// @brief Fill a rectangle.
  /// @param r Destination rectangle in absolute pixels.
  /// @param color RGB565 color or palette index.
  void fill(const Rect &r, uint16_t color) const {
    const auto b = intersection(bounds_, r);
    if (b.width > 0)
      for (int y = b.y; y < b.y + b.height; ++y)
        plot_(b.x, y, b.width, color);
  }

  /// @brief Draw bitmap text in call order, leaving unset pixels transparent.
  /// @param x First column of each line.
  /// @param y First row of the first line.
  /// @param value Text to draw, in UTF-8 if the font has glyphs. Newlines advance by one scaled
  ///        glyph height.
  /// @param color RGB565 color or palette index.
  /// @param scale Integer magnification, from 1 through 512.
  /// @param font Bitmap font. Unknown letters use the first glyph. Of one with smooth edges the
  /// pixels
  ///        are drawn that are covered by a half or more.
  /// @param before How many columns of the text are before `x`, for one that is centered or ends
  ///        there.
  /// @return False for invalid font metrics, missing glyph data or an invalid scale.
  bool text(int x, int y, std::string_view value, uint16_t color, int scale = 1,
            const Font &font = kSmallFont, int before = 0) const {
    if (scale < 1 || scale > 512 || !font.is_valid())
      return false;
    const int end_x = bounds_.x + bounds_.width, end_y = bounds_.y + bounds_.height;
    if (font.glyphs.empty() && scale == 1) { // most are: a pixel for a bit
      font.each_letter(value, x - before, y, 1, bounds_, [&](char32_t code, int column, int top) {
        const uint32_t seen = font.bits_in_view(column, bounds_.x, end_x);
        const uint8_t *const lines = font.letter(code).lines;
        const int last = std::min(top + font.height, end_y);
        for (int row = std::max(top, bounds_.y); seen != 0 && row < last; ++row) {
          int px = column;
          for (uint32_t bits = lines[row - top] & seen; bits != 0; bits = bits << 1 & 0xff, ++px) {
            if ((bits & 0x80) == 0)
              continue;
            const int start = px;
            for (; (bits & 0x80) != 0; bits <<= 1)
              ++px;
            plot_(start, row, px - start, color);
          }
        }
        return font.width;
      });
      return true;
    }
    font.each_letter(value, x - before, y, scale, bounds_, [&](char32_t code, int column, int row) {
      const Font::Letter letter = font.letter(code);
      const int left = column + letter.left * scale, top = row + letter.top * scale;
      const int right = std::min(left + letter.width * scale, end_x),
                bottom = std::min({top + letter.height * scale, row + font.height * scale, end_y});
      const int seen = std::max(bounds_.x - left, 0) / scale,
                unseen = right > left ? (right - left - 1) / scale + 1 : 0;
      const int least = 1 << (letter.bits - 1); // a pixel is drawn if a half of it is covered
      if (seen < unseen)
        for (int from = std::max({top, row, bounds_.y}); from < bottom;) {
          const int line = (from - top) / scale, next = std::min(top + (line + 1) * scale, bottom);
          letter.each_run(
              line, seen, unseen, [&](int part) { return part >= least ? 1 : 0; },
              [&](int first, int count, int) {
                const int low = std::max(left + first * scale, bounds_.x),
                          high = std::min(left + (first + count) * scale, right);
                for (int to = from; to < next; ++to)
                  plot_(low, to, high - low, color);
              });
          from = next;
        }
      return letter.advance * scale;
    });
    return true;
  }

  /// @brief Draw a line including both endpoints.
  /// @param x Horizontal position, in pixels.
  /// @param y Vertical position, in pixels.
  /// @param end_x Last column.
  /// @param end_y Last row.
  /// @param color RGB565 color or palette index.
  void line(int x, int y, int end_x, int end_y, uint16_t color) const {
    if (std::max(x, end_x) < bounds_.x || std::min(x, end_x) >= bounds_.x + bounds_.width ||
        std::max(y, end_y) < bounds_.y || std::min(y, end_y) >= bounds_.y + bounds_.height)
      return;
    if (x > end_x || (x == end_x && y > end_y)) {
      std::swap(x, end_x);
      std::swap(y, end_y);
    }
    // Jump to the first visible step without resetting the rounding error. Clipping
    // the endpoints geometrically instead would change pixels at strip boundaries.
    const int64_t dx = int64_t{end_x} - x;
    const int64_t dy = std::abs(int64_t{end_y} - y);
    const int sign = y <= end_y ? 1 : -1;
    const bool steep = dy > dx;
    const int64_t major = std::max(dx, dy), minor = std::min(dx, dy);
    if (!major) {
      dot(x, y, color);
      return;
    }
    const int64_t first_x = int64_t{bounds_.x} - x;
    const int64_t first_y =
        sign > 0 ? int64_t{bounds_.y} - y : int64_t{y} - bounds_.y - bounds_.height + 1;
    const int64_t start = steep ? first_y : first_x;
    int64_t first = std::max<int64_t>(0, start);
    int64_t last = std::min(major, start + (steep ? bounds_.height : bounds_.width) - 1);
    // The minor coordinate advances by floor((step * minor + major / 2) / major).
    // Invert that expression only where the clip cuts the line on this axis.
    const int64_t low = steep ? first_x : first_y;
    const int64_t high = low + (steep ? bounds_.width : bounds_.height);
    if (high <= 0 || low > minor)
      return;
    const auto first_step = [major, minor](int64_t distance) {
      // Called with 1 <= distance <= minor. Even opposite int endpoints fit in uint64_t.
      return static_cast<int64_t>(
          (static_cast<uint64_t>(distance) * major - major / 2 + minor - 1) / minor);
    };
    if (low > 0)
      first = std::max(first, first_step(low));
    if (high <= minor)
      last = std::min(last, first_step(high) - 1);
    if (first > last)
      return;
    if (!steep && !minor) {
      plot_(static_cast<int>(first + x), y, static_cast<int>(last - first + 1), color);
      return;
    }
    int64_t offset = 0, error = major / 2;
    if (first > 0) {
      const uint64_t phase = static_cast<uint64_t>(first) * minor + major / 2;
      offset = static_cast<int64_t>(phase / major);
      error = static_cast<int64_t>(phase % major);
    }
    int run_start = steep ? 0 : static_cast<int>(first + x);
    for (int64_t step = first; step <= last; ++step) {
      const int row = static_cast<int>(y + sign * (steep ? step : offset));
      error += minor;
      if (steep) {
        dot(static_cast<int>(x + offset), row, color);
      } else if (error >= major || step == last) {
        const int end = static_cast<int>(x + step);
        if (row >= bounds_.y && row < bounds_.y + bounds_.height)
          plot_(run_start, row, end - run_start + 1, color);
        run_start = end + 1;
      }
      if (error >= major) {
        error -= major;
        ++offset;
      }
    }
  }

  /// @brief Join successive points without closing the path.
  /// @param points Vertices in drawing order. Fewer than two draw nothing.
  /// @param color RGB565 color or palette index.
  void polyline(std::span<const PixelPoint> points, uint16_t color) const {
    for (size_t i = 1; i < points.size(); ++i)
      line(points[i - 1].x, points[i - 1].y, points[i].x, points[i].y, color);
  }

  /// @brief Draw an arc, a ring or a filled sector.
  ///
  /// The sum of the radius and thickness must be at most 32767. Non-finite angles, a zero
  /// sweep, a negative radius or a nonpositive thickness draw nothing.
  /// @param x Horizontal position, in pixels.
  /// @param y Vertical position, in pixels.
  /// @param radius Inner radius in pixels. Use zero for a filled sector.
  /// @param start Angle of the first ray, in radians.
  /// @param sweep Signed angle in radians. A full turn or more draws a ring.
  /// @param color RGB565 color or palette index.
  /// @param thickness Number of radii drawn, extending outwards.
  void arc(int x, int y, int radius, float start, float sweep, uint16_t color,
           int thickness = 1) const {
    if (radius < 0 || thickness <= 0 || !std::isfinite(start) || !std::isfinite(sweep) ||
        sweep == 0)
      return;
    // Pixel centers within half a pixel of each nominal radius. Scan two
    // runs per row so no samples are lost between adjacent circumferences.
    constexpr float pi = std::numbers::pi_v<float>;
    if (radius > 32767 || thickness > 32767 - radius)
      return;
    const int outer = radius + thickness - 1;
    const auto area = intersection(bounds_, {x - outer, y - outer, 2 * outer + 1, 2 * outer + 1});
    if (area.width <= 0 || area.height <= 0)
      return;
    const bool full = std::abs(sweep) >= 2 * pi;
    if (sweep < 0) {
      if (!full)
        start += sweep;
      sweep = -sweep;
    }
    const float a = full ? 0 : std::cos(start), b = full ? 0 : std::sin(start);
    const float u = full ? 0 : std::cos(start + sweep), v = full ? 0 : std::sin(start + sweep);
    // A row crosses each ray at most once. Find the crossings instead of testing every pixel.
    const auto after = [&](int dx, int dy) { return a * dy - b * dx >= -0.0001f; };
    const auto before = [&](int dx, int dy) { return dx * v - dy * u >= -0.0001f; };
    // Compilers may round the same test differently in two places, so a pixel on a ray may pass it
    // here and fail it there. Decide once which side the columns before and after the crossing are
    // on, and keep the search within its limits.
    struct Crossing {
      int at;    // First column behind the ray, or the end of the row.
      bool side; // Result of the test for the columns before it.
      bool operator()(int dx) const { return (dx < at) == side; }
    };
    const auto cross = [](int first, int last, float guess, const auto &is) -> Crossing {
      const bool side = is(first);
      if (last - first < 2 || is(last - 1) == side)
        return {last, side};
      int at = static_cast<int>(
          std::clamp(guess, static_cast<float>(first + 1), static_cast<float>(last - 1)));
      while (at < last && is(at) == side)
        ++at;
      while (at > first + 1 && is(at - 1) != side)
        --at;
      return {at, side};
    };
    for (int row = area.y; row < area.y + area.height; ++row) {
      const int dy = row - y;
      // For integer d², d < r+0.5 is equivalent to d² <= r*(r+1).
      const int hi = static_cast<int>(std::sqrt(static_cast<float>(outer * (outer + 1) - dy * dy)));
      const int hole = radius * (radius - 1) - dy * dy;
      const int lo =
          radius && hole >= 0 ? static_cast<int>(std::sqrt(static_cast<float>(hole))) + 1 : 0;
      const auto run = [&](int left, int right) {
        const int first = std::max(left, area.x - x);
        const int last = std::min(right + 1, area.x + area.width - x);
        if (first >= last)
          return;
        if (full) {
          plot_(x + first, row, last - first, color);
          return;
        }
        const Crossing begin =
            cross(first, last, b != 0 ? a * dy / b : 0.f, [&](int dx) { return after(dx, dy); });
        const Crossing end =
            cross(first, last, v != 0 ? u * dy / v : 0.f, [&](int dx) { return before(dx, dy); });
        int from = first;
        for (const int to : {std::min(begin.at, end.at), std::max(begin.at, end.at), last}) {
          if (from >= to)
            continue;
          // Near zero both half-plane tolerances can admit the opposite ray.
          const bool in = sweep <= pi ? begin(from) && end(from) : begin(from) || end(from);
          if (in && sweep >= .001f) {
            plot_(x + from, row, to - from, color);
          } else if (in) {
            runs(x + from, x + to, row, color,
                 [&](int column) { return a * (column - x) + b * dy >= 0; });
          }
          from = to;
        }
      };
      if (lo)
        run(-hi, -lo);
      run(lo ? lo : -hi, hi);
    }
  }

  /// @brief Draw a rectangle with independent corner radii.
  /// @param r Destination rectangle in absolute pixels.
  /// @param corners Radii clamped to half the shorter side.
  /// @param color RGB565 color or palette index.
  /// @param stroke Width of the inside border in pixels. Zero fills the rectangle.
  void rounded(const Rect &r, const Radii &corners, uint16_t color, int stroke = 0) const {
    if (r.width <= 0 || r.height <= 0 || stroke < 0)
      return;
    const int most = std::min(r.width, r.height) / 2;
    const auto b = intersection(bounds_, r);
    for (int y = b.y; y < b.y + b.height; ++y) {
      const int above = y - r.y, below = r.height - 1 - above;
      const int dy = std::min(above, below);
      // Columns to skip at one side of a rectangle that is smaller by the inset. Only rows next to
      // a corner need a search, and only its visible columns: a corner may be very large.
      const auto margin = [&](int corner, int inset, int hidden) {
        const int rad = std::clamp(corner, 0, most);
        int dx = std::max(inset, hidden);
        if (dy < rad) {
          const float up = rad - dy - .5f,
                      reach = static_cast<float>((rad - inset) * (rad - inset));
          while (dx < rad && (rad - dx - .5f) * (rad - dx - .5f) + up * up > reach)
            ++dx;
        }
        return dx;
      };
      const bool top = above < r.height / 2;
      const int left = top ? corners.top_left : corners.bottom_left;
      const int right = top ? corners.top_right : corners.bottom_right;
      const auto run = [&](int from, int to) {
        from = std::max(from, b.x);
        to = std::min(to, b.x + b.width);
        if (from < to)
          plot_(from, y, to - from, color);
      };
      const int before = b.x - r.x, behind = r.x + r.width - b.x - b.width;
      const int from = r.x + margin(left, 0, before);
      const int to = r.x + r.width - margin(right, 0, behind);
      const int hole = r.x + margin(left, stroke, before);
      const int end = r.x + r.width - margin(right, stroke, behind);
      if (!stroke || dy < stroke || hole >= end) {
        run(from, to);
      } else {
        run(from, hole);
        run(end, to);
      }
    }
  }

  /// @brief Fill a rectangle with a vertical RGB565 gradient.
  ///
  /// For an indexed surface draw bands with fill() instead.
  /// @param r Destination rectangle in absolute pixels.
  /// @param top Color of the first row, also used for a single row.
  /// @param bottom Color of the last row.
  void gradient(const Rect &r, uint16_t top, uint16_t bottom) const {
    const auto area = intersection(bounds_, r);
    if (area.width <= 0 || area.height <= 0)
      return;
    const int n = std::max(1, r.height - 1);
    for (int row = area.y; row < area.y + area.height; ++row) {
      plot_(area.x, row, area.width, mix(top, bottom, row - r.y, n));
    }
  }

private:
  // Emit each contiguous part of the row in one call.
  void runs(int first, int last, int y, uint16_t color, const auto &inside) const {
    int start = first;
    for (int x = first; x < last; ++x) {
      if (inside(x))
        continue;
      if (x > start)
        plot_(start, y, x - start, color);
      start = x + 1;
    }
    if (last > start)
      plot_(start, y, last - start, color);
  }

  Rect bounds_;
  Plot plot_;
};
} // namespace render2d
} // namespace espp
