#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <span>

namespace espp::render2d {
struct PixelPoint {
  int x, y;
};
struct Rect {
  int x, y, w, h;
};
struct Radii {
  int tl = 0, tr = 0, br = 0, bl = 0;
};

/// Immediate pixel-space drawing into an RGB565 strip or a palette-indexed surface.
/// Bounds are half-open. The callback receives absolute coordinates and a color or index.
/// Use screen-sized integer coordinates. Positive angles run clockwise from the right.
template <class Plot> class Raster {
  Rect bounds;
  Plot plot;

public:
  Raster(Rect clip, Plot put)
      : bounds(clip)
      , plot(put) {}
  Raster clipped(Rect r) const {
    int x = std::max(bounds.x, r.x), y = std::max(bounds.y, r.y);
    return {{x, y, std::max(0, std::min(bounds.x + bounds.w, r.x + r.w) - x),
             std::max(0, std::min(bounds.y + bounds.h, r.y + r.h) - y)},
            plot};
  }
  void dot(int x, int y, uint16_t color) const {
    if (x >= bounds.x && x < bounds.x + bounds.w && y >= bounds.y && y < bounds.y + bounds.h)
      plot(x, y, color);
  }
  void fill(Rect r, uint16_t color) const {
    auto b = clipped(r).bounds;
    for (int y = b.y; y < b.y + b.h; ++y)
      for (int x = b.x; x < b.x + b.w; ++x)
        plot(x, y, color);
  }
  void line(int x, int y, int a, int b, uint16_t color) const {
    if (std::max(x, a) < bounds.x || std::min(x, a) >= bounds.x + bounds.w ||
        std::max(y, b) < bounds.y || std::min(y, b) >= bounds.y + bounds.h)
      return;
    if (x > a || (x == a && y > b)) {
      std::swap(x, a);
      std::swap(y, b);
    }
    // Canonical endpoint order makes tie-breaking independent of direction.
    const int dx = a - x, dy = -std::abs(b - y), step = y < b ? 1 : -1;
    int error = dx + dy;
    for (;;) {
      dot(x, y, color);
      if (x == a && y == b)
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
  void polyline(std::span<const PixelPoint> points, uint16_t color) const {
    for (size_t i = 1; i < points.size(); ++i)
      line(points[i - 1].x, points[i - 1].y, points[i].x, points[i].y, color);
  }
  /// Thickness extends out from the inner radius. Zero inner radius fills a sector.
  void arc(int x, int y, int radius, float start, float sweep, uint16_t color,
           int thickness = 1) const {
    if (radius < 0 || thickness <= 0 || !std::isfinite(start) || !std::isfinite(sweep) ||
        sweep == 0)
      return;
    // Pixel centers within half a pixel of each nominal radius. Scan two
    // runs per row so no samples are lost between adjacent circumferences.
    constexpr float pi = 3.141592653589793f;
    if (radius > 32767 || thickness > 32767 - radius)
      return;
    const int outer = radius + thickness - 1;
    const auto area = clipped({x - outer, y - outer, 2 * outer + 1, 2 * outer + 1}).bounds;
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
      int hi = int(std::sqrt(float(outer * (outer + 1) - dy * dy)));
      int hole = radius * (radius - 1) - dy * dy;
      int lo = radius && hole >= 0 ? int(std::sqrt(float(hole))) + 1 : 0;
      auto run = [&](int left, int right) {
        int end = std::min(right, area.x + area.w - 1 - x);
        for (int dx = std::max(left, area.x - x); dx <= end; ++dx) {
          bool after = a * dy - b * dx >= -0.0001f, before = dx * v - dy * u >= -0.0001f;
          if (full || (sweep <= pi ? after && before : after || before))
            plot(x + dx, row, color);
        }
      };
      if (lo)
        run(-hi, -lo);
      run(lo ? lo : -hi, hi);
    }
  }
  /// A zero stroke fills the shape. A positive stroke draws the inside border.
  void rounded(Rect r, Radii corners, uint16_t color, int stroke = 0) const {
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
    auto b = clipped(r).bounds;
    for (int y = b.y; y < b.y + b.h; ++y)
      for (int x = b.x; x < b.x + b.w; ++x)
        if (inside(x - r.x, y - r.y, 0) && (!stroke || !inside(x - r.x, y - r.y, stroke)))
          plot(x, y, color);
  }
  /// Vertical gradient in native RGB565. For indexed sinks use fill() with palette bands.
  void gradient(Rect r, uint16_t top, uint16_t bottom) const {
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
};
} // namespace espp::render2d
