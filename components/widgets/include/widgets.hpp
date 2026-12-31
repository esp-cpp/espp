#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <numbers>
#include <span>
#include <string_view>

#include "render2d.hpp"
#include "render2d_raster.hpp"

namespace espp {
/// Small display elements for render2d. Queue text once per picture and draw shapes per strip.
namespace widgets {
using render2d::Rect;

/// @brief Colors shared by widgets and instruments, in RGB565 or as palette indices.
struct Theme {
  uint16_t background; ///< Background and grid lines.
  uint16_t muted;      ///< Inactive indicators and tracks.
  uint16_t accent;     ///< Active values and traces.
  uint16_t highlight;  ///< Contacts and prominent indicators.
};

/// @brief Queue a label using the built-in font.
/// @param renderer Renderer between begin() and render().
/// @param x Left edge in scene coordinates.
/// @param y Top edge in scene coordinates.
/// @param text Characters to draw.
/// @param color Text color in RGB565.
/// @param scale Integer magnification of the glyphs.
/// @return Whether the renderer accepted the label.
inline bool label(render2d::Renderer &renderer, int x, int y, std::string_view text, uint16_t color,
                  int scale = 1) {
  return renderer.draw_text(text, render2d::Vector(static_cast<float>(x), static_cast<float>(y)),
                            {.color = color}, scale);
}

/// @brief Queue a signed number and optional units as one text item.
/// @param renderer Renderer between begin() and render().
/// @param x Left edge in scene coordinates.
/// @param y Top edge in scene coordinates.
/// @param value Integer to display.
/// @param units Suffix separated by a space, or empty for just the number.
/// @param color Text color in RGB565.
/// @return False if the text exceeds 64 bytes or the renderer cannot queue it.
inline bool readout(render2d::Renderer &renderer, int x, int y, int value, std::string_view units,
                    uint16_t color) {
  // One text item keeps the units beside the number at every camera zoom.
  char buf[64];
  int n = std::snprintf(buf, sizeof buf, "%d", value);
  if (n < 0 || static_cast<size_t>(n) >= sizeof buf ||
      units.size() > sizeof buf - static_cast<size_t>(n) - 1)
    return false;
  if (!units.empty()) {
    buf[n++] = ' ';
    std::copy(units.begin(), units.end(), buf + n);
  }
  return label(renderer, x, y, std::string_view(buf, static_cast<size_t>(n) + units.size()), color);
}

/// @brief Draw a panel with rounded corners.
/// @param canvas Raster clipped to the current strip.
/// @param r Destination rectangle in absolute pixels.
/// @param radius Corner radius in pixels.
/// @param color RGB565 color or palette index.
/// @param border Inside border width in pixels. Zero fills the panel.
inline void panel(const auto &canvas, Rect r, int radius, uint16_t color, int border = 0) {
  canvas.rounded(r, {radius, radius, radius, radius}, color, border);
}

/// @brief Draw a filled capsule.
/// @param canvas Raster clipped to the current strip.
/// @param r Destination rectangle in absolute pixels.
/// @param color RGB565 color or palette index.
inline void pill(const auto &canvas, Rect r, uint16_t color) {
  panel(canvas, r, std::min(r.w, r.h) / 2, color);
}

/// @brief Draw a two-state indicator.
/// @param canvas Raster clipped to the current strip.
/// @param r Destination rectangle in absolute pixels.
/// @param on Use the highlight color when true and the muted color otherwise.
/// @param theme Colors for the display.
inline void indicator(const auto &canvas, Rect r, bool on, Theme theme) {
  pill(canvas, r, on ? theme.highlight : theme.muted);
}

/// @brief Draw a horizontal meter, lighting any partially filled segment.
/// @param canvas Raster clipped to the current strip.
/// @param r Destination rectangle in absolute pixels.
/// @param count Number of segments.
/// @param gap Pixels left blank at the end of each segment.
/// @param level Fraction filled, from zero to one.
/// @param active Color of lit segments.
/// @param inactive Color of unlit segments.
inline void segments(const auto &canvas, Rect r, int count, int gap, float level, uint16_t active,
                     uint16_t inactive) {
  if (count <= 0 || r.w < count || gap < 0)
    return;
  for (int i = 0; i < count; i++) {
    const int x = static_cast<int>(static_cast<int64_t>(r.w) * i / count);
    const int end = static_cast<int>(static_cast<int64_t>(r.w) * (i + 1) / count);
    canvas.fill({r.x + x, r.y, end - x - gap, r.h}, i < count * level ? active : inactive);
  }
}

/// @brief Draw a progress ring clockwise from the top.
/// @param canvas Raster clipped to the current strip.
/// @param x Horizontal position, in pixels.
/// @param y Vertical position, in pixels.
/// @param radius Inner radius in pixels.
/// @param width Thickness in pixels, extending outwards.
/// @param value Fraction filled, clamped to the range zero to one.
/// @param theme Colors for the display.
inline void ring(const auto &canvas, int x, int y, int radius, int width, float value,
                 Theme theme) {
  canvas.arc(x, y, radius, 0, (2 * std::numbers::pi_v<float>), theme.muted, width);
  canvas.arc(x, y, radius, -std::numbers::pi_v<float> / 2,
             (2 * std::numbers::pi_v<float>)*std::clamp(value, 0.f, 1.f), theme.accent, width);
}

/// @brief Draw horizontal and vertical lines through a point.
/// @param canvas Raster clipped to the current strip.
/// @param x Horizontal position, in pixels.
/// @param y Vertical position, in pixels.
/// @param radius Length of each arm in pixels.
/// @param color RGB565 color or palette index.
inline void crosshair(const auto &canvas, int x, int y, int radius, uint16_t color) {
  canvas.line(x - radius, y, x + radius, y, color);
  canvas.line(x, y - radius, x, y + radius, color);
}

/// @brief Join evenly spaced samples from left to right.
/// @param canvas Raster clipped to the current strip.
/// @param r Destination rectangle in absolute pixels.
/// @param samples Values from zero at the bottom to one at the top. Non-finite values leave gaps.
/// @param color RGB565 color or palette index.
inline void sparkline(const auto &canvas, Rect r, std::span<const float> samples, uint16_t color) {
  if (r.w < 1 || r.h < 1)
    return;
  auto view = canvas.clipped(r);
  int x0 = 0, y0 = 0;
  bool valid = false;
  for (size_t i = 0; i < samples.size(); ++i) {
    if (!std::isfinite(samples[i])) {
      valid = false;
      continue;
    }
    int x = r.x + static_cast<int>(i * (r.w - 1) / std::max<size_t>(1, samples.size() - 1));
    int y = r.y + static_cast<int>(std::round((1 - std::clamp(samples[i], 0.f, 1.f)) * (r.h - 1)));
    if (valid)
      view.line(x0, y0, x, y, color);
    else
      view.dot(x, y, color);
    x0 = x;
    y0 = y;
    valid = true;
  }
}
} // namespace widgets
} // namespace espp
