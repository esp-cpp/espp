#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <span>
#include <utility>

namespace espp {
namespace render2d {

/// @brief A point in screen coordinates.
struct PixelPoint {
  int x; ///< Column, increasing to the right.
  int y; ///< Row, increasing downwards.
};

/// @brief A rectangle that includes its top and left edges and excludes its bottom and right edges.
struct Rect {
  int x; ///< First column.
  int y; ///< First row.
  int w; ///< Width in pixels.
  int h; ///< Height in pixels.
};

/// @brief Corner radii for Raster::rounded(), in clockwise order.
struct Radii {
  int tl = 0; ///< Top left, in pixels.
  int tr = 0; ///< Top right, in pixels.
  int br = 0; ///< Bottom right, in pixels.
  int bl = 0; ///< Bottom left, in pixels.
};

/// @brief Draw directly into a strip, a frame buffer or an indexed image.
/// @tparam Plot Copyable callback taking an absolute column, row and 16-bit color or index.
///
/// Use screen-sized coordinates. Each operation clips its writes to the current bounds.
/// Angles are in radians, clockwise from the positive x axis. Raster owns no pixel storage.
template <typename Plot> class Raster {
public:
  /// @brief Make a drawing surface.
  /// @param clip Writable area in absolute pixels.
  /// @param put Called for every pixel written, including repeated writes.
  Raster(Rect clip, Plot put)
      : bounds_(clip)
      , plot_(std::move(put)) {}

  /// @brief Limit subsequent drawing to part of this surface.
  /// @param r Destination rectangle in absolute pixels.
  /// @return A copy with the intersection of the two clip rectangles.
  Raster clipped(const Rect &r) const {
    int x = std::max(bounds_.x, r.x), y = std::max(bounds_.y, r.y);
    return {{x, y, std::max(0, std::min(bounds_.x + bounds_.w, r.x + r.w) - x),
             std::max(0, std::min(bounds_.y + bounds_.h, r.y + r.h) - y)},
            plot_};
  }

  /// @brief Draw a single pixel.
  /// @param x Horizontal position, in pixels.
  /// @param y Vertical position, in pixels.
  /// @param color RGB565 color or palette index.
  void dot(int x, int y, uint16_t color) const {
    if (x >= bounds_.x && x < bounds_.x + bounds_.w && y >= bounds_.y && y < bounds_.y + bounds_.h)
      plot_(x, y, color);
  }

  /// @brief Fill a rectangle.
  /// @param r Destination rectangle in absolute pixels.
  /// @param color RGB565 color or palette index.
  void fill(const Rect &r, uint16_t color) const {
    auto b = clipped(r).bounds_;
    for (int y = b.y; y < b.y + b.h; ++y)
      for (int x = b.x; x < b.x + b.w; ++x)
        plot_(x, y, color);
  }

  /// @brief Draw a line including both endpoints.
  /// @param x Horizontal position, in pixels.
  /// @param y Vertical position, in pixels.
  /// @param end_x Last column.
  /// @param end_y Last row.
  /// @param color RGB565 color or palette index.
  void line(int x, int y, int end_x, int end_y, uint16_t color) const {
    if (std::max(x, end_x) < bounds_.x || std::min(x, end_x) >= bounds_.x + bounds_.w ||
        std::max(y, end_y) < bounds_.y || std::min(y, end_y) >= bounds_.y + bounds_.h)
      return;
    if (x > end_x || (x == end_x && y > end_y)) {
      std::swap(x, end_x);
      std::swap(y, end_y);
    }
    // Canonical endpoint order makes tie-breaking independent of direction.
    const int dx = end_x - x, dy = -std::abs(end_y - y), step = y < end_y ? 1 : -1;
    int error = dx + dy;
    for (;;) {
      dot(x, y, color);
      if (x == end_x && y == end_y)
        break;
      const int twice = 2 * error;
      if (twice >= dy) {
        error += dy;
        ++x;
      }
      if (twice <= dx) {
        error += dx;
        y += step;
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
    const auto area = clipped({x - outer, y - outer, 2 * outer + 1, 2 * outer + 1}).bounds_;
    if (area.w <= 0 || area.h <= 0)
      return;
    const bool full = std::abs(sweep) >= 2 * pi;
    if (sweep < 0) {
      if (!full)
        start += sweep;
      sweep = -sweep;
    }
    const float a = full ? 0 : std::cos(start), b = full ? 0 : std::sin(start);
    const float u = full ? 0 : std::cos(start + sweep), v = full ? 0 : std::sin(start + sweep);
    for (int row = area.y; row < area.y + area.h; ++row) {
      int dy = row - y;
      // For integer d², d < r+0.5 is equivalent to d² <= r*(r+1).
      int hi = static_cast<int>(std::sqrt(static_cast<float>(outer * (outer + 1) - dy * dy)));
      int hole = radius * (radius - 1) - dy * dy;
      int lo = radius && hole >= 0 ? static_cast<int>(std::sqrt(static_cast<float>(hole))) + 1 : 0;
      auto run = [&](int left, int right) {
        int end = std::min(right, area.x + area.w - 1 - x);
        for (int dx = std::max(left, area.x - x); dx <= end; ++dx) {
          bool after = a * dy - b * dx >= -0.0001f, before = dx * v - dy * u >= -0.0001f;
          if (full || (sweep <= pi ? after && before : after || before))
            plot_(x + dx, row, color);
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
    if (r.w <= 0 || r.h <= 0 || stroke < 0)
      return;
    auto inside = [&](int x, int y, int inset) {
      int dx = std::min(x, r.w - 1 - x), dy = std::min(y, r.h - 1 - y);
      if (std::min(dx, dy) < inset)
        return false;
      int rad = y < r.h / 2 ? (x < r.w / 2 ? corners.tl : corners.tr)
                            : (x < r.w / 2 ? corners.bl : corners.br);
      rad = std::clamp(rad, 0, std::min(r.w, r.h) / 2);
      if (dx >= rad || dy >= rad)
        return true;
      float a = rad - dx - .5f, b = rad - dy - .5f;
      return a * a + b * b <= (rad - inset) * (rad - inset);
    };
    auto b = clipped(r).bounds_;
    for (int y = b.y; y < b.y + b.h; ++y)
      for (int x = b.x; x < b.x + b.w; ++x)
        if (inside(x - r.x, y - r.y, 0) && (!stroke || !inside(x - r.x, y - r.y, stroke)))
          plot_(x, y, color);
  }

  /// @brief Fill a rectangle with a vertical RGB565 gradient.
  ///
  /// For an indexed surface draw bands with fill() instead.
  /// @param r Destination rectangle in absolute pixels.
  /// @param top Color of the first row, also used for a single row.
  /// @param bottom Color of the last row.
  void gradient(const Rect &r, uint16_t top, uint16_t bottom) const {
    if (r.w <= 0 || r.h <= 0)
      return;
    const int n = std::max(1, r.h - 1);
    for (int i = 0; i < r.h; ++i) {
      auto blend = [&](int shift, int mask) {
        return ((((top >> shift) & mask) * (n - i) + ((bottom >> shift) & mask) * i + n / 2) / n)
               << shift;
      };
      fill({r.x, r.y + i, r.w, 1},
           static_cast<uint16_t>(blend(11, 31) | blend(5, 63) | blend(0, 31)));
    }
  }

private:
  Rect bounds_;
  Plot plot_;
};
} // namespace render2d
} // namespace espp
