#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <span>
#include <string_view>

#include "render2d_raster.hpp"

namespace espp {
namespace render2d {
/// Labels, panels and meters. Draw them together in the order they should appear.
namespace widgets {

/// @brief Shared colors in RGB565 or as palette indices.
///
/// \section render2d_widgets_example Example
/// \snippet widgets_example.cpp widgets example
struct Theme {
  uint16_t grid = 0x19c9;      ///< Grid lines and axes.
  uint16_t muted = 0x22ec;     ///< Inactive indicators and tracks.
  uint16_t accent = 0x57d7;    ///< Active values and traces.
  uint16_t highlight = 0xfda6; ///< Contacts and prominent indicators.
  uint16_t text = 0xe75e;      ///< Labels and readouts.
};

/// @brief Position of the anchor along the top of a label.
enum class Align { Left, Center, Right };

/// @brief A label or a changing numeric readout with a fixed anchor.
struct Label {
  PixelPoint at{};           ///< Top of the text, at its left edge, center or right edge. (With a
                             ///< camera this is the place in the world. The text is not zoomed.)
  Align align = Align::Left; ///< Horizontal alignment of the text block.
  int scale = 1;             ///< Integer magnification.
  Font font = kSmallFont;    ///< Bitmap font, whose data must outlive the label, and with a
                             ///< RendererCanvas also Renderer::render().

  /// @brief Draw the text over whatever is already on the canvas.
  /// @param canvas Drawing surface for this strip.
  /// @param value Characters to draw.
  /// @param color Text color or palette index.
  /// @return False for invalid metrics or an aligned block wider than 32767 pixels.
  bool draw(const Canvas auto &canvas, std::string_view value,
            uint16_t color = Theme{}.text) const {
    if (scale < 1 || scale > 512 || !font.is_valid())
      return false;
    int before = 0;
    if (align != Align::Left) {
      const float width = font.size_of(value, scale).x();
      if (width > std::numeric_limits<int16_t>::max())
        return false;
      before = static_cast<int>(width) / (align == Align::Center ? 2 : 1);
    }
    return canvas.text(at.x, at.y, value, color, scale, font, before);
  }

  /// @brief Draw a signed integer with optional units, aligned as one label.
  /// @param canvas Drawing surface for this strip.
  /// @param value Integer to display.
  /// @param units Suffix separated by a space, or empty for just the number.
  /// @param color Text color or palette index.
  /// @return False if the text exceeds 64 bytes or the canvas rejects it.
  bool readout(const Canvas auto &canvas, int value, std::string_view units = {},
               uint16_t color = Theme{}.text) const {
    char buffer[64];
    const int digits = std::snprintf(buffer, sizeof(buffer), "%d", value);
    if (digits < 0 || static_cast<size_t>(digits) >= sizeof(buffer) ||
        units.size() > sizeof(buffer) - digits - 1)
      return false;
    size_t length = static_cast<size_t>(digits);
    if (!units.empty()) {
      buffer[length++] = ' ';
      std::copy(units.begin(), units.end(), buffer + length);
    }
    return draw(canvas, {buffer, length + units.size()}, color);
  }
};

/// @brief A rectangle with rounded corners and an optional inside border.
struct Panel {
  Rect bounds{};  ///< Panel area in absolute pixels.
  int radius = 0; ///< Corner radius in pixels.
  int border = 0; ///< Border width in pixels. Zero fills the panel.

  /// @brief Draw the panel.
  /// @param canvas Drawing surface for this strip.
  /// @param color Fill or border color.
  void draw(const Canvas auto &canvas, uint16_t color) const {
    canvas.rounded(bounds, {radius, radius, radius, radius}, color, border);
  }
};

/// @brief Draw a filled capsule.
/// @param canvas Drawing surface for this strip.
/// @param bounds Capsule area in absolute pixels.
/// @param color Fill color.
inline void pill(const Canvas auto &canvas, const Rect &bounds, uint16_t color) {
  Panel{.bounds = bounds, .radius = std::min(bounds.width, bounds.height) / 2}.draw(canvas, color);
}

/// @brief Draw a two-state indicator.
/// @param canvas Drawing surface for this strip.
/// @param bounds Indicator area in absolute pixels.
/// @param on True for the highlight color and false for the muted color.
/// @param theme Display colors.
inline void indicator(const Canvas auto &canvas, const Rect &bounds, bool on, const Theme &theme) {
  pill(canvas, bounds, on ? theme.highlight : theme.muted);
}

/// @brief A horizontal meter with a fixed number of segments.
struct Segments {
  Rect bounds{};  ///< Meter area in absolute pixels.
  int count = 10; ///< Number of segments.
  int gap = 1;    ///< Blank pixels at the end of each segment.

  /// @brief Light the segments up to and including a partially filled one.
  /// @param canvas Drawing surface for this strip.
  /// @param level Fraction filled, from zero to one.
  /// @param theme Accent for active segments and muted for the rest.
  /// @return False for an invalid level or geometry that cannot show every segment.
  bool draw(const Canvas auto &canvas, float level, const Theme &theme) const {
    if (count <= 0 || gap < 0 || bounds.height <= 0 || bounds.width / count <= gap ||
        !std::isfinite(level))
      return false;
    if (!canvas.visible(bounds))
      return true;
    const float lit = std::clamp(level, 0.f, 1.f) * count;
    for (int i = 0; i < count; ++i) {
      const int x = bounds.width * i / count;
      const int end = bounds.width * (i + 1) / count;
      canvas.fill({bounds.x + x, bounds.y, end - x - gap, bounds.height},
                  i < lit ? theme.accent : theme.muted);
    }
    return true;
  }
};

/// @brief A progress ring filled clockwise from the top.
struct Ring {
  PixelPoint center{}; ///< Center of the ring.
  int radius = 10;     ///< Inner radius in pixels.
  int width = 1;       ///< Thickness extending outwards in pixels.

  /// @brief Draw the track and the filled part.
  /// @param canvas Drawing surface for this strip.
  /// @param value Fraction filled. Values below a quarter pixel of arc leave the track empty.
  /// @param theme Display colors.
  void draw(const Canvas auto &canvas, float value, const Theme &theme) const {
    if (radius < 0 || width < 1 || radius > 32767 - width)
      return;
    canvas.arc(center.x, center.y, radius, 0, kTau, theme.muted, width);
    const float sweep = kTau * std::clamp(value, 0.f, 1.f);
    if (sweep * (radius + width) >= .25f)
      canvas.arc(center.x, center.y, radius, -kTau / 4, sweep, theme.accent, width);
  }
};

/// @brief Draw horizontal and vertical lines through a point.
/// @param canvas Drawing surface for this strip.
/// @param center Intersection of the lines.
/// @param radius Length of each arm in pixels.
/// @param color Line color.
inline void crosshair(const Canvas auto &canvas, PixelPoint center, int radius, uint16_t color) {
  canvas.line(center.x - radius, center.y, center.x + radius, center.y, color);
  canvas.line(center.x, center.y - radius, center.x, center.y + radius, color);
}

/// @brief Join evenly spaced samples from left to right.
/// @param canvas Drawing surface for this strip.
/// @param bounds Plot area in absolute pixels.
/// @param samples Values from zero at the bottom to one at the top. Non-finite values leave gaps.
/// @param color Line color.
inline void sparkline(const Canvas auto &canvas, const Rect &bounds, std::span<const float> samples,
                      uint16_t color) {
  if (!canvas.visible(bounds))
    return;
  // Some at a time, each beginning where the last one ended.
  std::array<PixelPoint, 32> points;
  size_t count = 0;
  const auto draw = [&] {
    if (count == 1)
      canvas.dot(points[0].x, points[0].y, color);
    else
      canvas.polyline(std::span<const PixelPoint>(points).first(count), color);
  };
  for (size_t i = 0; i < samples.size(); ++i) {
    if (!std::isfinite(samples[i])) {
      draw();
      count = 0;
      continue;
    }
    if (count == points.size()) {
      draw();
      points[0] = points[count - 1];
      count = 1;
    }
    const int x = bounds.x + static_cast<int>(i * (bounds.width - 1) /
                                              std::max<size_t>(1, samples.size() - 1));
    const int y =
        bounds.y +
        static_cast<int>(std::lround((1 - std::clamp(samples[i], 0.f, 1.f)) * (bounds.height - 1)));
    points[count++] = {x, y};
  }
  draw();
}
} // namespace widgets
} // namespace render2d
} // namespace espp
