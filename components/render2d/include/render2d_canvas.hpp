#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string_view>

#include "render2d.hpp"
#include "render2d_raster.hpp"

namespace espp {
namespace render2d {
/**
 * @brief A Canvas that draws with a Renderer: widgets and instruments get smooth edges, lie over
 * and below what else there is in the picture, and Renderer::has_changed() knows of them.
 *
 * Draw with it once for a picture, between Renderer::begin() and Renderer::render(), and not once
 * for each strip as with a Raster. What it draws is in the same place as with that, and it covers
 * the same pixels, but for the edges of what is round or slanted. Colors are RGB565, and not the
 * indices of a palette.
 *
 * Each call but polyline() and rounded() is one thing of Renderer::Config::max_things. What there
 * is no room for is left out: see Renderer::counts().
 *
 * Use screen-sized coordinates (signed 16-bit positions and extents). A line may reach further, but
 * one that reaches a million pixels beyond the picture is not drawn.
 *
 * With another camera than that of Renderer::begin() the coordinates are those of the world, such
 * as for a gauge that goes with what it belongs to. Text is always upright and as large as it is,
 * and so is the rectangle of clipped() and gradient(): the one round what it is in the picture.
 *
 * \section render2d_canvas_ex1 Example
 * \snippet widgets_example.cpp renderer canvas example
 */
class RendererCanvas {
public:
  /// @brief Make a drawing surface, where Renderer::clip() is at that time.
  /// @param renderer What draws. It has to be there as long as this.
  /// @param opacity Of all that is drawn, from 0, not to be seen, to 1.
  explicit RendererCanvas(Renderer &renderer, float opacity = 1.0f)
      : renderer_(&renderer)
      , opacity_(opacity)
      , bounds_(renderer.clip()) {}

  /// @brief Limit subsequent drawing to part of this surface.
  /// @param r Destination rectangle.
  /// @return A copy that draws where both are.
  RendererCanvas clipped(const Rect &r) const {
    RendererCanvas part = *this;
    part.bounds_ = intersection(bounds_, in_picture(r));
    return part;
  }
  /// @brief Test whether a drawing can be seen.
  /// @param r Bounding rectangle of the drawing.
  /// @return True when at least one pixel of it is on this surface.
  bool visible(const Rect &r) const {
    const Rect area = intersection(bounds_, in_picture(r));
    return area.width > 0 && area.height > 0;
  }

  /// @brief Draw a single pixel.
  /// @param x Horizontal position, in pixels.
  /// @param y Vertical position, in pixels.
  /// @param color RGB565 color.
  void dot(int x, int y, uint16_t color) const { fill({x, y, 1, 1}, color); }
  /// @brief Fill a rectangle.
  /// @param r Destination rectangle.
  /// @param color RGB565 color.
  void fill(const Rect &r, uint16_t color) const { box(r, 0, color, 0); }
  /// @brief Draw text, whose pixels are those of the font.
  /// @param x First column of each line.
  /// @param y First row of the first line.
  /// @param value Text to draw, in UTF-8 if the font has glyphs. Newlines advance by one scaled
  ///        glyph height.
  /// @param color RGB565 color.
  /// @param scale Integer magnification, from 1 through 512.
  /// @param font Bitmap font. Unknown letters use the first glyph. The text is copied, but what the
  ///        font looks at has to stay where it is until the picture is rendered. If the first or
  ///        the last letter reaches beyond its place, that part is not drawn: see Glyph.
  /// @param before How many pixels of the text are before `x`, for one that is centered or ends
  ///        there. They are pixels of the picture, whatever the camera, as those of the text are.
  /// @return False for invalid font metrics, missing glyph data or an invalid scale.
  bool text(int x, int y, std::string_view value, uint16_t color, int scale = 1,
            const Font &font = kSmallFont, int before = 0) const {
    if (scale < 1 || scale > 512 || !font.is_valid())
      return false;
    Vector place = at(x, y);
    if (before != 0) { // from the pixel where it would begin
      const Vector there = renderer_->to_picture(place);
      place = renderer_->to_world(Vector(std::floor(there.x() + 0.5f) - static_cast<float>(before),
                                         std::floor(there.y() + 0.5f)));
    }
    inside(bounds_, [&] { renderer_->draw_text(value, place, paint(color), scale, font); });
    return true;
  }
  /// @brief Draw a line that is a pixel wide, including both endpoints.
  /// @param x First column.
  /// @param y First row.
  /// @param end_x Last column.
  /// @param end_y Last row.
  /// @param color RGB565 color.
  void line(int x, int y, int end_x, int end_y, uint16_t color) const {
    // One along the pixels has all of each, and is quicker as a rectangle
    const int left = std::min(x, end_x), top = std::min(y, end_y);
    const int64_t width = int64_t{std::max(x, end_x)} - left + 1,
                  height = int64_t{std::max(y, end_y)} - top + 1;
    if ((width == 1 || height == 1) && width + height < 1 << 20) {
      fill({left, top, static_cast<int>(width), static_cast<int>(height)}, color);
      return;
    }
    inside(bounds_,
           [&] { renderer_->draw_line(middle(x, y), middle(end_x, end_y), 1, paint(color)); });
  }
  /// @brief Join successive points without closing the path.
  ///
  /// All of them are one thing, or up to 31 lines of them if there are more. (So with an opacity a
  /// pixel or two in which such things meet are less transparent.)
  /// @param points Vertices in drawing order. Fewer than two draw nothing.
  /// @param color RGB565 color.
  void polyline(std::span<const PixelPoint> points, uint16_t color) const {
    std::array<Vector, 32> some;
    while (points.size() > 1) {
      const size_t count = std::min(points.size(), some.size());
      std::transform(points.begin(), points.begin() + static_cast<ptrdiff_t>(count), some.begin(),
                     [](const PixelPoint &point) { return middle(point.x, point.y); });
      inside(bounds_,
             [&] { renderer_->draw_polyline(std::span(some).first(count), 1, paint(color)); });
      points = points.subspan(count - 1);
    }
  }
  /// @brief Draw an arc, a ring or a filled sector.
  /// @param x Column of its middle.
  /// @param y Row of its middle.
  /// @param radius Inner radius in pixels. Use zero for a filled sector.
  /// @param start Angle of the first ray, clockwise from the right, in radians.
  /// @param sweep Signed angle in radians. A full turn or more draws a ring.
  /// @param color RGB565 color.
  /// @param thickness Number of radii drawn, extending outwards.
  void arc(int x, int y, int radius, float start, float sweep, uint16_t color,
           int thickness = 1) const {
    if (radius < 0 || radius > 32767 || thickness < 1 || thickness > 32767 - radius)
      return;
    // The middle of the first and of the last pixel that a Raster draws are this far from the
    // center, and each reaches half a pixel further
    const float inner = static_cast<float>(radius) - 0.5f;
    const Arc arc{.center = middle(x, y),
                  .inner = std::max(inner, 0.0f),
                  .outer = inner + static_cast<float>(thickness),
                  .start = start,
                  .sweep = sweep};
    inside(bounds_, [&] { renderer_->draw(arc, Frame{}, paint(color)); });
  }
  /// @brief Draw a rectangle with independent corner radii.
  ///
  /// With corners that are not the same it is up to four things. With a camera that is turned,
  /// other than by a quarter, all of them are as the smallest one then.
  /// @param r Destination rectangle.
  /// @param corners Radii clamped to half the shorter side.
  /// @param color RGB565 color.
  /// @param stroke Width of the inside border in pixels. Zero fills the rectangle.
  void rounded(const Rect &r, const Radii &corners, uint16_t color, int stroke = 0) const {
    if (r.width <= 0 || r.height <= 0 || stroke < 0)
      return;
    const int most = std::min(r.width, r.height) / 2;
    const auto radius = [most](int corner) { return std::clamp(corner, 0, most); };
    const int left_top = radius(corners.top_left), right_top = radius(corners.top_right),
              left_bottom = radius(corners.bottom_left),
              right_bottom = radius(corners.bottom_right);
    const auto [least, largest] = std::minmax({left_top, right_top, left_bottom, right_bottom});
    if (least == largest || !is_upright()) {
      box(r, least, color, stroke);
      return;
    }
    // One whose corners are all the same, and of it only the part round one of them, or next to
    // two. Where such parts meet they are cut at the same pixels, and nothing is cut off at the
    // outside
    const Vector cut = renderer_->to_picture(at(r.x + r.width / 2, r.y + r.height / 2));
    const auto part = [&](int across, int down, int corner) {
      const Vector way =
          renderer_->to_picture(at(1024 * across, 1024 * down)) - renderer_->to_picture(at(0, 0));
      const float some = 0.5f * std::max(std::abs(way.x()), std::abs(way.y()));
      const auto side = [some](float to, float place, int &first, int &size) {
        const int before = pixel(place) - first;
        if (to < -some) {
          size = std::min(size, before);
        } else if (to > some && before > 0) {
          first += before;
          size -= before;
        }
      };
      RendererCanvas canvas = *this;
      side(way.x(), cut.x(), canvas.bounds_.x, canvas.bounds_.width);
      side(way.y(), cut.y(), canvas.bounds_.y, canvas.bounds_.height);
      canvas.box(r, corner, color, stroke);
    };
    const auto row = [&](int down, int left, int right) {
      if (left == right) {
        part(0, down, left);
        return;
      }
      part(-1, down, left);
      part(1, down, right);
    };
    if (left_top == left_bottom && right_top == right_bottom) {
      row(0, left_top, right_top);
      return;
    }
    row(-1, left_top, right_top);
    row(1, left_bottom, right_bottom);
  }
  /// @brief Fill a rectangle with a vertical RGB565 gradient.
  /// @param r Destination rectangle.
  /// @param top Color of the first row, also used for a single row.
  /// @param bottom Color of the last row.
  void gradient(const Rect &r, uint16_t top, uint16_t bottom) const {
    inside(bounds_, [&] { renderer_->draw_gradient(in_picture(r), top, bottom, opacity_); });
  }

private:
  static Vector at(int x, int y) { return Vector(static_cast<float>(x), static_cast<float>(y)); }
  static Vector middle(int x, int y) { return at(x, y) + Vector(0.5f, 0.5f); }
  Paint paint(uint16_t color) const { return {.color = color, .opacity = opacity_}; }

  /// The first pixel after a place between two of them, or the nearest such one.
  static int pixel(float place) {
    constexpr float kMost = 1e6f;
    return static_cast<int>(std::lround(std::clamp(place, -kMost, kMost)));
  }

  /// Draw only there, and leave the renderer as it was.
  void inside(const Rect &area, const auto &draw) const {
    const Rect before = renderer_->clip();
    if (area.x == before.x && area.y == before.y && area.width == before.width &&
        area.height == before.height) { // (as for most)
      draw();
      return;
    }
    renderer_->clip(area);
    draw();
    renderer_->clip(before);
  }

  void box(const Rect &r, int radius, uint16_t color, int stroke) const {
    if (r.width <= 0 || r.height <= 0)
      return;
    const Vector half = at(r.width, r.height) * 0.5f;
    const auto round = static_cast<float>(radius);
    const collision::Box2<float> shape{.half = half - Vector(round, round), .radius = round};
    Paint how = paint(color);
    how.outline = static_cast<float>(stroke);
    inside(bounds_, [&] { renderer_->draw(shape, Frame{.origin = at(r.x, r.y) + half}, how); });
  }

  /// Whether an upright rectangle in the world is one in the picture.
  bool is_upright() const {
    const Vector along = renderer_->to_picture(at(1024, 0)) - renderer_->to_picture(at(0, 0));
    const float x = std::abs(along.x()), y = std::abs(along.y());
    return std::min(x, y) < 1e-4f * std::max(x, y);
  }

  /// The upright rectangle round what one in the world is in the picture.
  Rect in_picture(const Rect &r) const {
    if (r.width <= 0 || r.height <= 0)
      return {};
    const Vector first = at(r.x, r.y), end = first + at(r.width, r.height);
    const std::array<Vector, 4> corners{
        renderer_->to_picture(first), renderer_->to_picture(Vector(end.x(), first.y())),
        renderer_->to_picture(Vector(first.x(), end.y())), renderer_->to_picture(end)};
    Vector low = corners[0], high = corners[0];
    for (const Vector &corner : corners) {
      low = Vector(std::min(low.x(), corner.x()), std::min(low.y(), corner.y()));
      high = Vector(std::max(high.x(), corner.x()), std::max(high.y(), corner.y()));
    }
    const int x = pixel(low.x()), y = pixel(low.y());
    return {.x = x, .y = y, .width = pixel(high.x()) - x, .height = pixel(high.y()) - y};
  }

  Renderer *renderer_;
  float opacity_;
  Rect bounds_; ///< in pixels of the picture
};
} // namespace render2d
} // namespace espp
