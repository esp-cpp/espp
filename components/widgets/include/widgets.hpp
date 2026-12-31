#pragma once
#include "render2d.hpp"
#include "render2d_raster.hpp"
#include <cstdio>
namespace espp::widgets {
using render2d::Rect;
struct Theme {
  uint16_t background, muted, accent, highlight;
};
inline bool label(render2d::Renderer &r, int x, int y, std::string_view s, uint16_t color,
                  int scale = 1) {
  return r.draw_text(s, render2d::Vector(float(x), float(y)), {.color = color}, scale);
}
inline bool readout(render2d::Renderer &r, int x, int y, int value, std::string_view units,
                    uint16_t color) {
  // One text item keeps the units beside the number at every camera zoom.
  char buf[64];
  int n = std::snprintf(buf, sizeof buf, "%d", value);
  if (n < 0 || size_t(n) >= sizeof buf || units.size() > sizeof buf - size_t(n) - 1)
    return false;
  if (!units.empty()) {
    buf[n++] = ' ';
    std::copy(units.begin(), units.end(), buf + n);
  }
  return label(r, x, y, std::string_view(buf, size_t(n) + units.size()), color);
}
inline void panel(const auto &c, Rect r, int radius, uint16_t color, int border = 0) {
  c.rounded(r, {radius, radius, radius, radius}, color, border);
}
inline void pill(const auto &c, Rect r, uint16_t color) {
  panel(c, r, std::min(r.w, r.h) / 2, color);
}
inline void indicator(const auto &c, Rect r, bool on, Theme theme) {
  pill(c, r, on ? theme.highlight : theme.muted);
}
inline void segments(const auto &c, Rect r, int count, int gap, float level, uint16_t active,
                     uint16_t inactive) {
  if (count <= 0 || r.w < count || gap < 0)
    return;
  for (int i = 0; i < count; i++) {
    int x = r.w * i / count;
    c.fill({r.x + x, r.y, r.w * (i + 1) / count - x - gap, r.h},
           i < count * level ? active : inactive);
  }
}
inline void ring(const auto &c, int x, int y, int radius, int width, float value, Theme theme) {
  c.arc(x, y, radius, 0, 6.28318531f, theme.muted, width);
  c.arc(x, y, radius, -1.57079633f, 6.28318531f * std::clamp(value, 0.f, 1.f), theme.accent, width);
}
inline void crosshair(const auto &c, int x, int y, int r, uint16_t color) {
  c.line(x - r, y, x + r, y, color);
  c.line(x, y - r, x, y + r, color);
}
inline void sparkline(const auto &c, Rect r, std::span<const float> samples, uint16_t color) {
  if (r.w < 1 || r.h < 1)
    return;
  auto view = c.clipped(r);
  int x0 = 0, y0 = 0;
  bool valid = false;
  for (size_t i = 0; i < samples.size(); ++i) {
    if (!std::isfinite(samples[i])) {
      valid = false;
      continue;
    }
    int x = r.x + int(i * (r.w - 1) / std::max<size_t>(1, samples.size() - 1));
    int y = r.y + int(std::round((1 - std::clamp(samples[i], 0.f, 1.f)) * (r.h - 1)));
    if (valid)
      view.line(x0, y0, x, y, color);
    else
      view.dot(x, y, color);
    x0 = x;
    y0 = y;
    valid = true;
  }
}
} // namespace espp::widgets
