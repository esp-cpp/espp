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
    int n = std::max(std::abs(a - x), std::abs(b - y));
    if (!n)
      return dot(x, y, color);
    for (int i = 0; i <= n; ++i)
      dot(x + (a - x) * i / n, y + (b - y) * i / n, color);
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
    sweep = std::clamp(sweep, -6.28318531f, 6.28318531f);
    int n = std::max(1, int(std::ceil(std::abs(sweep) * (radius + thickness) * 1.5f)));
    float cs = std::cos(sweep / n), sn = std::sin(sweep / n), a = std::cos(start),
          b = std::sin(start);
    for (int i = 0; i <= n; ++i) {
      for (int r = radius; r < radius + thickness; ++r)
        dot(x + int(std::round(r * a)), y + int(std::round(r * b)), color);
      float next = a * cs - b * sn;
      b = b * cs + a * sn;
      a = next;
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
    const int n = std::max(1, r.h - 1);
    for (int i = 0; i < r.h; ++i) {
      auto blend = [&](int shift, int mask) {
        return ((((top >> shift) & mask) * (n - i) + ((bottom >> shift) & mask) * i + n / 2) / n)
               << shift;
      };
      fill({r.x, r.y + i, r.w, 1}, blend(11, 31) | blend(5, 63) | blend(0, 31));
    }
  }
};
} // namespace espp::render2d
