#pragma once
#include "widgets.hpp"
namespace espp::instruments {
using render2d::PixelPoint;
using render2d::Rect;
using widgets::Theme;
inline constexpr float tau = 6.28318531f;
inline void vector(const auto &c, int x, int y, float angle, int length, uint16_t color) {
  if (std::isfinite(angle))
    c.line(x, y, x + int(length * std::cos(angle)), y + int(length * std::sin(angle)), color);
}
struct Radar {
  int x, y, radius, rings = 4;
  void draw(const auto &c, float angle, Theme t, std::span<const PixelPoint> contacts = {}) const {
    if (radius <= 0 || radius > 32766)
      return;
    for (int i = 1; i <= std::min(rings, radius); ++i)
      c.arc(x, y, int(int64_t(radius) * i / std::min(rings, radius)), 0, tau, t.background);
    widgets::crosshair(c, x, y, radius, t.background);
    for (int j = 15; j >= 0; --j)
      vector(c, x, y, angle - j * .034f, radius, j > 8 ? t.muted : j > 1 ? t.accent : t.highlight);
    for (auto p : contacts)
      if (std::hypot(float(p.x - x), float(p.y - y)) <= radius)
        c.fill({p.x - 1, p.y - 1, 3, 3}, t.highlight);
  }
};
inline void target(const auto &c, int x, int y, int r, uint16_t color) {
  for (int i : {-1, 1})
    for (int j : {-1, 1}) {
      c.fill({x + i * r - (i > 0 ? 10 : 0), y + j * r, 12, 2}, color);
      c.fill({x + i * r, y + j * r - (j > 0 ? 10 : 0), 2, 12}, color);
    }
}
inline void compass(const auto &c, int x, int y, int radius, float heading, Theme t) {
  c.arc(x, y, radius, 0, tau, t.muted);
  for (int i = 0; i < 4; i++)
    vector(c, x, y, i * tau / 4 - heading - tau / 4, radius, i ? t.muted : t.highlight);
}
inline void horizon(const auto &c, Rect r, float pitch, float roll, Theme t) {
  if (!std::isfinite(pitch) || !std::isfinite(roll))
    return;
  auto view = c.clipped(r);
  int x = r.x + r.w / 2, y = r.y + r.h / 2;
  int offset = int(std::clamp(pitch, -1.f, 1.f) * r.h / 2);
  for (float a : {roll, roll + tau / 2})
    vector(view, x, y + offset, a, r.w + r.h, t.accent);
  widgets::crosshair(view, x, y, 4, t.highlight);
}
inline void scope(const auto &c, Rect r, std::span<const float> trace, uint16_t color) {
  widgets::sparkline(c, r, trace, color);
}
inline void spectrum(const auto &c, Rect r, std::span<const float> bins, Theme t) {
  if (r.w <= 0 || r.h <= 0 || bins.empty())
    return;
  // Pool narrow bins by peak, so a later low value cannot erase a spike.
  const int n = int(std::min(size_t(r.w), bins.size()));
  for (int i = 0; i < n; ++i) {
    float value = 0;
    for (size_t j = bins.size() * i / n; j < bins.size() * (i + 1) / n; ++j)
      if (std::isfinite(bins[j]))
        value = std::max(value, bins[j]);
    int h = int(std::round(std::min(value, 1.f) * r.h));
    int x = int(int64_t(i) * r.w / n);
    int width = int(int64_t(i + 1) * r.w / n) - x;
    c.fill({r.x + x, r.y + r.h - h, std::max(1, width - 1), h},
           h > r.h * .45f ? t.highlight : t.accent);
  }
}
inline bool heatmap(const auto &c, Rect r, int columns, int rows,
                    std::span<const uint16_t> colors) {
  if (r.w <= 0 || r.h <= 0 || columns <= 0 || rows <= 0 || size_t(rows) > colors.size() / columns)
    return false;
  for (int j = 0; j < rows; j++)
    for (int i = 0; i < columns; i++) {
      int x = int(int64_t(r.w) * i / columns), y = int(int64_t(r.h) * j / rows);
      c.fill({r.x + x, r.y + y, int(int64_t(r.w) * (i + 1) / columns) - x,
              int(int64_t(r.h) * (j + 1) / rows) - y},
             colors[size_t(j) * columns + i]);
    }
  return true;
}
} // namespace espp::instruments
