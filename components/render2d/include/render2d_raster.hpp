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
  canvas.arc(0, 0, 1, 0.f, 1.f, color, 1);
  canvas.rounded(rect, Radii{}, color, 0);
  { canvas.text(0, 0, value, color, 1, font) } -> std::convertible_to<bool>;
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
  Raster clipped(const Rect &r) const { return {intersection(r), plot_}; }

  /// @brief Test whether a drawing can touch this strip.
  /// @param r Bounding rectangle of the drawing.
  /// @return True when the intersection contains at least one pixel.
  bool visible(const Rect &r) const {
    const auto area = intersection(r);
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
    const auto b = intersection(r);
    if (b.width > 0)
      for (int y = b.y; y < b.y + b.height; ++y)
        plot_(b.x, y, b.width, color);
  }

  /// @brief Draw bitmap text in call order, leaving unset pixels transparent.
  /// @param x First column of each line.
  /// @param y First row of the first line.
  /// @param value Text to draw. Newlines advance by one scaled glyph height.
  /// @param color RGB565 color or palette index.
  /// @param scale Integer magnification, from 1 through 512.
  /// @param font Bitmap font. Unknown bytes use the first glyph.
  /// @return False for invalid font metrics, missing glyph data or an invalid scale.
  bool text(int x, int y, std::string_view value, uint16_t color, int scale = 1,
            const Font &font = kSmallFont) const {
    if (scale < 1 || scale > 512 || font.width < 1 || font.width > 64 || font.height < 1 ||
        font.height > 64 || font.lines.size() < static_cast<size_t>(font.height))
      return false;
    const int advance = font.width * scale, height = font.height * scale;
    const auto count = font.lines.size() / font.height;
    int column = x;
    for (const char ch : value) {
      if (y >= bounds_.y + bounds_.height)
        break;
      if (ch == '\n') {
        y += height;
        column = x;
        continue;
      }
      if (column >= bounds_.x + bounds_.width)
        continue;
      const Rect area = intersection({column, y, advance, height});
      if (area.width > 0 && area.height > 0) {
        const int index = static_cast<uint8_t>(ch) - static_cast<uint8_t>(font.first);
        const size_t glyph = index >= 0 && static_cast<size_t>(index) < count ? index : 0;
        for (int row = area.y; row < area.y + area.height; ++row) {
          const auto bits = font.lines[glyph * font.height + (row - y) / scale];
          if (bits)
            runs(area.x, area.x + area.width, row, color, [&](int px) {
              const int bit = (px - column) / scale;
              return bit < 8 && (bits & (0x80 >> bit));
            });
        }
      }
      column += advance;
    }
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
    const auto area = intersection({x - outer, y - outer, 2 * outer + 1, 2 * outer + 1});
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
    const auto b = intersection(r);
    for (int y = b.y; y < b.y + b.height; ++y) {
      const int above = y - r.y, below = r.height - 1 - above;
      const int dy = std::min(above, below);
      // Columns to skip at one side of a rectangle that is smaller by the inset. Only rows next to
      // a corner need a search.
      const auto margin = [&](int corner, int inset) {
        const int rad = std::clamp(corner, 0, most);
        int dx = inset;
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
      const int from = r.x + margin(left, 0), to = r.x + r.width - margin(right, 0);
      const int hole = r.x + margin(left, stroke), end = r.x + r.width - margin(right, stroke);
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
    const auto area = intersection(r);
    if (area.width <= 0 || area.height <= 0)
      return;
    const int n = std::max(1, r.height - 1);
    for (int row = area.y; row < area.y + area.height; ++row) {
      const int i = row - r.y;
      auto blend = [&](int shift, int mask) {
        return ((((top >> shift) & mask) * (n - i) + ((bottom >> shift) & mask) * i + n / 2) / n)
               << shift;
      };
      plot_(area.x, row, area.width,
            static_cast<uint16_t>(blend(11, 31) | blend(5, 63) | blend(0, 31)));
    }
  }

private:
  Rect intersection(const Rect &r) const {
    const int x = std::max(bounds_.x, r.x), y = std::max(bounds_.y, r.y);
    return {x, y, std::max(0, std::min(bounds_.x + bounds_.width, r.x + r.width) - x),
            std::max(0, std::min(bounds_.y + bounds_.height, r.y + r.height) - y)};
  }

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
