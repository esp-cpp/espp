#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <span>

#include "render2d_widgets.hpp"

namespace espp {
namespace render2d {
/// Instruments drawn in absolute pixels, with angles in radians.
namespace instruments {
using widgets::Theme;

/// @brief A ray with a fixed pivot and length.
struct Needle {
  PixelPoint pivot{}; ///< Fixed end of the ray.
  int length = 10;    ///< Distance to the tip in pixels.

  /// @brief Draw a ray with its tip rounded to the nearest pixel.
  /// @param canvas Drawing surface for this strip.
  /// @param angle Clockwise angle from the right, in radians.
  /// @param color Line color.
  void draw(const Canvas auto &canvas, float angle, uint16_t color) const {
    if (length < 0 || !std::isfinite(angle) ||
        !canvas.visible({pivot.x - length, pivot.y - length, 2 * length + 1, 2 * length + 1}))
      return;
    canvas.line(pivot.x, pivot.y, pivot.x + static_cast<int>(std::lround(length * std::cos(angle))),
                pivot.y + static_cast<int>(std::lround(length * std::sin(angle))), color);
  }
};

/// @brief A radar display with range rings, a rotating sweep and contacts.
///
/// \section render2d_instruments_example Example
/// \snippet instruments_example.cpp instruments example
struct Radar {
  PixelPoint center{}; ///< Center of the display.
  int radius = 32;     ///< Sweep radius in pixels, from 1 to 32766.
  int rings = 4;       ///< Number of range rings. Set to zero to omit them.

  /// @brief Draw the grid, sweep and visible contacts.
  /// @param canvas Drawing surface for this strip.
  /// @param angle Clockwise angle from the right, in radians.
  /// @param theme Display colors.
  /// @param contacts Absolute positions. Centers beyond the range are ignored.
  void draw(const Canvas auto &canvas, float angle, const Theme &theme,
            std::span<const PixelPoint> contacts = {}) const {
    const auto [x, y] = center;
    // A contact at the edge extends one pixel beyond the sweep.
    if (radius <= 0 || radius > 32766 ||
        !canvas.visible({x - radius - 1, y - radius - 1, 2 * radius + 3, 2 * radius + 3}))
      return;
    const int count = std::min(rings, radius);
    for (int i = 1; i <= count; ++i)
      canvas.arc(x, y, radius * i / count, 0, kTau, theme.grid, 1);
    widgets::crosshair(canvas, center, radius, theme.grid);
    // Filled bands stay contiguous even on large displays.
    canvas.arc(x, y, 0, angle - .510f, .238f, theme.muted, radius + 1);
    canvas.arc(x, y, 0, angle - .272f, .238f, theme.accent, radius + 1);
    canvas.arc(x, y, 0, angle - .034f, .034f, theme.highlight, radius + 1);
    Needle{.pivot = center, .length = radius}.draw(canvas, angle, theme.highlight);
    for (auto p : contacts)
      if (std::hypot(static_cast<float>(p.x) - x, static_cast<float>(p.y) - y) <= radius)
        canvas.fill({p.x - 1, p.y - 1, 3, 3}, theme.highlight);
  }
};

/// @brief Four corner brackets around a point.
struct Target {
  PixelPoint center{}; ///< Center of the tracking square.
  int radius = 16;     ///< Distance to the outer edge of each side, in pixels.
  int arm = 12;        ///< Length of each bracket arm.
  int width = 2;       ///< Thickness of the brackets.

  /// @brief Draw the brackets.
  /// @param canvas Drawing surface for this strip.
  /// @param color Bracket color.
  void draw(const Canvas auto &canvas, uint16_t color) const {
    const int length = std::max(arm, width), across = std::min(arm, width);
    for (int i : {-1, 1})
      for (int j : {-1, 1}) {
        // The outer edge of each arm is `radius` pixels from the center.
        const int x = center.x + i * radius, y = center.y + j * radius;
        canvas.fill({i > 0 ? x - length + 1 : x, j > 0 ? y - across + 1 : y, length, across},
                    color);
        // and the other one begins after it, as with an opacity nothing should be drawn twice
        canvas.fill({i > 0 ? x - across + 1 : x, j > 0 ? y - length + 1 : y + across, across,
                     length - across},
                    color);
      }
  }
};

/// @brief A compass rose with the north ray highlighted.
struct Compass {
  PixelPoint center{}; ///< Center of the compass.
  int radius = 16;     ///< Distance to each cardinal point.

  /// @brief Draw the four bearings relative to the current heading.
  /// @param canvas Drawing surface for this strip.
  /// @param heading Clockwise heading from north, in radians.
  /// @param theme Display colors.
  void draw(const Canvas auto &canvas, float heading, const Theme &theme) const {
    if (radius <= 0 ||
        !canvas.visible({center.x - radius, center.y - radius, 2 * radius + 1, 2 * radius + 1}))
      return;
    canvas.arc(center.x, center.y, radius, 0, kTau, theme.muted, 1);
    const Needle needle{.pivot = center, .length = radius};
    for (int i = 0; i < 4; ++i)
      needle.draw(canvas, i * kTau / 4 - heading - kTau / 4, i ? theme.muted : theme.highlight);
  }
};

/// @brief An artificial horizon with a stationary center mark.
struct Horizon {
  Rect bounds{};  ///< Visible area in absolute pixels.
  int marker = 4; ///< Length of each arm of the center mark.

  /// @brief Draw the line at a perpendicular distance set by pitch.
  /// @param canvas Drawing surface for this strip.
  /// @param pitch Offset in half-heights, clamped to [-1,1]. At zero roll positive moves down: the
  /// line is on the first row at -1 and on the last row at 1.
  /// @param roll Clockwise angle from horizontal in radians.
  /// @param theme Display colors.
  void draw(const Canvas auto &canvas, float pitch, float roll, const Theme &theme) const {
    if (!std::isfinite(pitch) || !std::isfinite(roll) || !canvas.visible(bounds))
      return;
    const auto view = canvas.clipped(bounds);
    const PixelPoint center{bounds.x + bounds.width / 2, bounds.y + bounds.height / 2};
    // The middle of an even number of rows is between two of them. From there it is equally far to
    // the first and the last row.
    const float middle_x = (bounds.width - 1) * .5f, middle_y = (bounds.height - 1) * .5f;
    const float offset = std::clamp(pitch, -1.f, 1.f) * middle_y;
    const float sine = std::sin(roll), cosine = std::cos(roll);
    const int x = bounds.x + static_cast<int>(std::lround(middle_x - offset * sine));
    const int y = bounds.y + static_cast<int>(std::lround(middle_y + offset * cosine));
    const int reach = bounds.width + bounds.height;
    const int dx = static_cast<int>(std::lround(reach * cosine));
    const int dy = static_cast<int>(std::lround(reach * sine));
    view.line(x - dx, y - dy, x + dx, y + dy, theme.accent);
    widgets::crosshair(view, center, marker, theme.highlight);
  }
};

/// @brief Draw a sampled signal as a trace.
/// @param canvas Drawing surface for this strip.
/// @param bounds Plot area in absolute pixels.
/// @param trace Normalized samples in time order. Non-finite samples break the line.
/// @param color Line color.
inline void scope(const Canvas auto &canvas, const Rect &bounds, std::span<const float> trace,
                  uint16_t color) {
  widgets::sparkline(canvas, bounds, trace, color);
}

/// @brief Draw a bar spectrum, retaining the peak when bins share a column.
/// @param canvas Drawing surface for this strip.
/// @param bounds Plot area in absolute pixels.
/// @param bins Magnitudes from zero to one. Non-finite values are ignored.
/// @param theme Display colors.
/// @return False for empty data or invalid dimensions. A clipped plot is still valid.
inline bool spectrum(const Canvas auto &canvas, const Rect &bounds, std::span<const float> bins,
                     const Theme &theme) {
  if (bounds.width <= 0 || bounds.height <= 0 || bins.empty())
    return false;
  if (!canvas.visible(bounds))
    return true;
  const int count = static_cast<int>(std::min(static_cast<size_t>(bounds.width), bins.size()));
  for (int i = 0; i < count; ++i) {
    float value = 0;
    for (size_t j = bins.size() * i / count; j < bins.size() * (i + 1) / count; ++j)
      if (std::isfinite(bins[j]))
        value = std::max(value, bins[j]);
    const int height = static_cast<int>(std::lround(std::min(value, 1.f) * bounds.height));
    const int x = i * bounds.width / count;
    const int width = (i + 1) * bounds.width / count - x;
    canvas.fill({bounds.x + x, bounds.y + bounds.height - height, std::max(1, width - 1), height},
                height > bounds.height * .45f ? theme.highlight : theme.accent);
  }
  return true;
}

/// @brief A fixed grid of caller-supplied colors.
struct Heatmap {
  Rect bounds{};   ///< Destination rectangle in absolute pixels.
  int columns = 8; ///< Number of cells across the grid.
  int rows = 8;    ///< Number of cells down the grid.

  /// @brief Draw all cells in row-major order.
  /// @param canvas Drawing surface for this strip.
  /// @param colors One RGB565 color or palette index per cell.
  /// @return False if data is missing or any cell would be smaller than a pixel.
  bool draw(const Canvas auto &canvas, std::span<const uint16_t> colors) const {
    if (columns <= 0 || rows <= 0 || columns > bounds.width || rows > bounds.height ||
        static_cast<size_t>(rows) > colors.size() / columns)
      return false;
    if (!canvas.visible(bounds))
      return true;
    for (int row = 0; row < rows; ++row) {
      const int y = bounds.height * row / rows;
      const int height = bounds.height * (row + 1) / rows - y;
      for (int col = 0; col < columns; ++col) {
        const int x = bounds.width * col / columns;
        canvas.fill({bounds.x + x, bounds.y + y, bounds.width * (col + 1) / columns - x, height},
                    colors[static_cast<size_t>(row) * columns + col]);
      }
    }
    return true;
  }
};
} // namespace instruments
} // namespace render2d
} // namespace espp
