#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <span>

#include "widgets.hpp"

namespace espp {
/// Instruments drawn in absolute screen coordinates, with angles in radians.
namespace instruments {
using render2d::PixelPoint;
using render2d::Rect;
using widgets::Theme;

inline constexpr float tau = 2 * std::numbers::pi_v<float>; ///< One turn in radians.

/// @brief Draw a ray from a point.
/// @param canvas Raster clipped to the current strip.
/// @param x Horizontal position, in pixels.
/// @param y Vertical position, in pixels.
/// @param angle Clockwise angle from the right, in radians.
/// @param length Length of the ray in pixels.
/// @param color RGB565 color or palette index.
inline void vector(const auto &canvas, int x, int y, float angle, int length, uint16_t color) {
  if (std::isfinite(angle))
    canvas.line(x, y, x + static_cast<int>(length * std::cos(angle)),
                y + static_cast<int>(length * std::sin(angle)), color);
}

/// @brief A radar display with range rings, a rotating sweep and contacts.
struct Radar {
  int x;         ///< Column of the center.
  int y;         ///< Row of the center.
  int radius;    ///< Sweep radius in pixels, from 1 to 32766.
  int rings = 4; ///< Number of range rings. Set to zero to omit them.

  /// @brief Draw the grid, sweep and visible contacts.
  /// @param canvas Raster clipped to the current strip.
  /// @param angle Clockwise angle from the right, in radians.
  /// @param theme Colors for the display.
  /// @param contacts Absolute positions of contacts. Centers beyond the range are ignored.
  void draw(const auto &canvas, float angle, Theme theme,
            std::span<const PixelPoint> contacts = {}) const {
    if (radius <= 0 || radius > 32766)
      return;
    const int count = std::min(rings, radius);
    for (int i = 1; i <= count; ++i)
      canvas.arc(x, y, static_cast<int>(static_cast<int64_t>(radius) * i / count), 0, tau,
                 theme.background);
    widgets::crosshair(canvas, x, y, radius, theme.background);
    for (int j = 15; j >= 0; --j)
      vector(canvas, x, y, angle - j * .034f, radius,
             j > 8   ? theme.muted
             : j > 1 ? theme.accent
                     : theme.highlight);
    for (auto p : contacts)
      if (std::hypot(static_cast<float>(p.x) - x, static_cast<float>(p.y) - y) <= radius)
        canvas.fill({p.x - 1, p.y - 1, 3, 3}, theme.highlight);
  }
};

/// @brief Draw four corner brackets around a point.
/// @param canvas Raster clipped to the current strip.
/// @param x Horizontal position, in pixels.
/// @param y Vertical position, in pixels.
/// @param radius Distance from the center to each side in pixels.
/// @param color RGB565 color or palette index.
inline void target(const auto &canvas, int x, int y, int radius, uint16_t color) {
  for (int i : {-1, 1})
    for (int j : {-1, 1}) {
      canvas.fill({x + i * radius - (i > 0 ? 10 : 0), y + j * radius, 12, 2}, color);
      canvas.fill({x + i * radius, y + j * radius - (j > 0 ? 10 : 0), 2, 12}, color);
    }
}

/// @brief Draw a compass with the north ray highlighted.
/// @param canvas Raster clipped to the current strip.
/// @param x Horizontal position, in pixels.
/// @param y Vertical position, in pixels.
/// @param radius Radius in pixels.
/// @param heading Clockwise heading from north, in radians.
/// @param theme Colors for the display.
inline void compass(const auto &canvas, int x, int y, int radius, float heading, Theme theme) {
  canvas.arc(x, y, radius, 0, tau, theme.muted);
  for (int i = 0; i < 4; i++)
    vector(canvas, x, y, i * tau / 4 - heading - tau / 4, radius,
           i ? theme.muted : theme.highlight);
}

/// @brief Draw an artificial horizon with a fixed center mark.
/// @param canvas Raster clipped to the current strip.
/// @param r Destination rectangle in absolute pixels.
/// @param pitch Vertical offset in half-heights, clamped to [-1, 1]. Positive moves down.
/// @param roll Clockwise angle from horizontal, in radians.
/// @param theme Colors for the display.
inline void horizon(const auto &canvas, Rect r, float pitch, float roll, Theme theme) {
  if (!std::isfinite(pitch) || !std::isfinite(roll))
    return;
  auto view = canvas.clipped(r);
  int x = r.x + r.w / 2, y = r.y + r.h / 2;
  int offset = static_cast<int>(std::clamp(pitch, -1.f, 1.f) * r.h / 2);
  for (float a : {roll, roll + tau / 2})
    vector(view, x, y + offset, a, r.w + r.h, theme.accent);
  widgets::crosshair(view, x, y, 4, theme.highlight);
}

/// @brief Draw a sampled signal as a trace.
/// @param canvas Raster clipped to the current strip.
/// @param r Destination rectangle in absolute pixels.
/// @param trace Normalized samples in time order. Non-finite samples break the line.
/// @param color RGB565 color or palette index.
inline void scope(const auto &canvas, Rect r, std::span<const float> trace, uint16_t color) {
  widgets::sparkline(canvas, r, trace, color);
}

/// @brief Draw a bar spectrum, retaining the peak when bins share a column.
/// @param canvas Raster clipped to the current strip.
/// @param r Destination rectangle in absolute pixels.
/// @param bins Magnitudes from zero to one, in display order. Non-finite values are ignored.
/// @param theme Colors for the display.
inline void spectrum(const auto &canvas, Rect r, std::span<const float> bins, Theme theme) {
  if (r.w <= 0 || r.h <= 0 || bins.empty())
    return;
  // Pool narrow bins by peak, so a later low value cannot erase a spike.
  const int n = static_cast<int>(std::min(static_cast<size_t>(r.w), bins.size()));
  for (int i = 0; i < n; ++i) {
    float value = 0;
    for (size_t j = bins.size() * i / n; j < bins.size() * (i + 1) / n; ++j)
      if (std::isfinite(bins[j]))
        value = std::max(value, bins[j]);
    int h = static_cast<int>(std::round(std::min(value, 1.f) * r.h));
    int x = static_cast<int>(static_cast<int64_t>(i) * r.w / n);
    int width = static_cast<int>(static_cast<int64_t>(i + 1) * r.w / n) - x;
    canvas.fill({r.x + x, r.y + r.h - h, std::max(1, width - 1), h},
                h > r.h * .45f ? theme.highlight : theme.accent);
  }
}

/// @brief Fill a grid with caller-supplied colors.
/// @param canvas Raster clipped to the current strip.
/// @param r Destination rectangle in absolute pixels.
/// @param columns Number of cells across the grid.
/// @param rows Number of cells down the grid.
/// @param colors RGB565 colors or palette indices in row-major order.
/// @return False without drawing if any dimension is nonpositive or there are too few colors.
inline bool heatmap(const auto &canvas, Rect r, int columns, int rows,
                    std::span<const uint16_t> colors) {
  if (r.w <= 0 || r.h <= 0 || columns <= 0 || rows <= 0 ||
      static_cast<size_t>(rows) > colors.size() / columns)
    return false;
  for (int j = 0; j < rows; j++)
    for (int i = 0; i < columns; i++) {
      int x = static_cast<int>(static_cast<int64_t>(r.w) * i / columns),
          y = static_cast<int>(static_cast<int64_t>(r.h) * j / rows);
      canvas.fill({r.x + x, r.y + y,
                   static_cast<int>(static_cast<int64_t>(r.w) * (i + 1) / columns) - x,
                   static_cast<int>(static_cast<int64_t>(r.h) * (j + 1) / rows) - y},
                  colors[static_cast<size_t>(j) * columns + i]);
    }
  return true;
}
} // namespace instruments
} // namespace espp
