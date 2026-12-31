// What the tests of render2d have in common: random numbers, pictures, and what a picture should
// be, worked out in the simplest way and in double.
#pragma once

#include <doctest/doctest.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <limits>
#include <optional>
#include <random>
#include <span>
#include <utility>
#include <vector>

#include "render2d.hpp"

namespace render2d = espp::render2d;
namespace collision = espp::collision;
using render2d::Camera;
using render2d::Frame;
using render2d::Image;
using render2d::Renderer;
using render2d::TileMap;
using render2d::Vector;

namespace render2d_test {
#if defined(ESP_PLATFORM)
inline constexpr int kTimes = 1; // how much of everything
inline constexpr int kEach = 7;  // of how many pixels one is compared, as double is slow there
inline constexpr int kWide = 90;
inline constexpr int kApart = 4; // how far apart places are at which something is looked for
#else
inline constexpr int kTimes = 10;
inline constexpr int kEach = 1;
inline constexpr int kWide = 300;
inline constexpr int kApart = 1;
#endif

struct Random {
  std::mt19937 source;
  explicit Random(uint32_t seed)
      : source(seed) {}
  float from(float low, float high) {
    return low + (high - low) * static_cast<float>(source() % 65536) / 65535.0f;
  }
  int up_to(int most) { return static_cast<int>(source() % (static_cast<uint32_t>(most) + 1)); }
  bool one_in(int count) { return up_to(count - 1) == 0; }
};

struct Picture {
  int width, height;
  std::vector<uint16_t> pixels;
  Picture(int w, int h, uint16_t color = 0)
      : width(w)
      , height(h)
      , pixels(static_cast<size_t>(w) * static_cast<size_t>(h), color) {}
  uint16_t at(int x, int y) const {
    return pixels[static_cast<size_t>(y) * static_cast<size_t>(width) + static_cast<size_t>(x)];
  }
  std::span<uint16_t> strip(const Renderer &renderer, size_t strip) {
    return std::span(pixels).subspan(
        static_cast<size_t>(renderer.first_line(strip)) * static_cast<size_t>(width),
        static_cast<size_t>(renderer.lines(strip)) * static_cast<size_t>(width));
  }
  bool operator==(const Picture &) const = default;
};

inline Picture picture_of(Renderer &renderer) {
  Picture picture(renderer.config().width, renderer.config().height, 0xdead);
  for (size_t strip = 0; strip < renderer.strips(); strip++)
    REQUIRE(renderer.render(strip, picture.strip(renderer, strip)));
  return picture;
}

inline Frame frame_at(float x, float y, float angle = 0) {
  return render2d::frame_at(Vector(x, y), angle);
}

struct Point {
  double x{0}, y{0};
};
/// A place in the world, in the picture.
inline Point to_picture(const Camera &camera, const Point &world) {
  const double c = std::cos(double{camera.angle}), s = std::sin(double{camera.angle}),
               x = world.x - camera.at.x(), y = world.y - camera.at.y();
  return {camera.on.x() + camera.zoom * (c * x + s * y),
          camera.on.y() + camera.zoom * (-s * x + c * y)};
}
inline Point to_world(const Camera &camera, const Point &picture) {
  const double c = std::cos(double{camera.angle}), s = std::sin(double{camera.angle}),
               x = (picture.x - camera.on.x()) / camera.zoom,
               y = (picture.y - camera.on.y()) / camera.zoom;
  return {camera.at.x() + c * x - s * y, camera.at.y() + s * x + c * y};
}
inline Point from_body(const Frame &frame, const Vector &p) {
  return {frame.origin.x() + double{frame.along.x()} * p.x() - double{frame.along.y()} * p.y(),
          frame.origin.y() + double{frame.along.y()} * p.x() + double{frame.along.x()} * p.y()};
}

inline double cross(const Point &a, const Point &b, const Point &c) {
  return (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
}
inline double distance_to_line(const Point &a, const Point &b, const Point &p) {
  const double dx = b.x - a.x, dy = b.y - a.y, all = dx * dx + dy * dy;
  const double along =
      all > 0 ? std::clamp(((p.x - a.x) * dx + (p.y - a.y) * dy) / all, 0.0, 1.0) : 0;
  return std::hypot(p.x - a.x - along * dx, p.y - a.y - along * dy);
}
/// The hull of some points: the lines between two of them that have all others on one side.
struct Outer {
  std::vector<std::pair<Point, Point>> sides; ///< with all of them on the left, or on it
  explicit Outer(const std::vector<Point> &points) {
    for (const Point &from : points)
      for (const Point &to : points) {
        const double length = std::hypot(to.x - from.x, to.y - from.y);
        if (length > 0 && std::all_of(points.begin(), points.end(), [&](const Point &other) {
              return cross(from, to, other) > -1e-9;
            }))
          sides.emplace_back(from, to);
      }
    if (sides.empty()) // all are the same
      sides.emplace_back(points[0], points[0]);
  }
  /// How far a point is from it; less than 0 in it.
  double distance(const Point &p) const {
    double nearest = std::numeric_limits<double>::infinity();
    bool inside = true;
    for (const auto &[from, to] : sides) {
      nearest = std::min(nearest, distance_to_line(from, to, p));
      inside = inside && cross(from, to, p) > 0;
    }
    return inside ? -nearest : nearest;
  }
};

/// White on black: how much of it there is, of 32.
inline int white(uint16_t color) { return ((color >> 5 & 63) * 32 + 31) / 63; }

/// Something of everything, much of which is as it was the last time.
struct Scene {
  Random random;
  std::vector<uint16_t> pixels = std::vector<uint16_t>(32 * 32);
  std::vector<uint8_t> tiles = std::vector<uint8_t>(20 * 20);
  std::vector<std::function<void(Renderer &)>> things;
  Camera camera{};

  explicit Scene(uint32_t seed)
      : random(seed) {
    std::generate(pixels.begin(), pixels.end(),
                  [&] { return static_cast<uint16_t>(random.source() & 0xffff); });
    std::generate(tiles.begin(), tiles.end(),
                  [&] { return static_cast<uint8_t>(random.up_to(3)); });
    for (int i = 0; i < 12; i++)
      things.push_back(any());
  }
  std::function<void(Renderer &)> any() {
    const Frame frame = frame_at(random.from(-20, 180), random.from(-20, 140),
                                 random.one_in(2) ? 0 : random.from(-4, 4));
    const render2d::Paint paint{.color = static_cast<uint16_t>(random.source()),
                                .opacity = random.one_in(2) ? 1 : random.from(0, 1),
                                .outline = random.one_in(2) ? 0 : random.from(0, 6)};
    const float size = random.from(0, 25), radius = random.one_in(2) ? 0 : random.from(0, 10);
    const Image image{.pixels = pixels.data(),
                      .width = 32,
                      .height = 32,
                      .transparent = random.one_in(2) ? std::optional(pixels[5]) : std::nullopt};
    switch (random.up_to(10)) {
    case 0:
      return [=, scale = random.one_in(2) ? 1 : random.from(0.3f, 3)](Renderer &renderer) {
        renderer.draw(image, frame, {.scale = scale, .opacity = paint.opacity});
      };
    case 1:
      return [=, this, repeat = random.one_in(2)](Renderer &renderer) {
        renderer.draw({.tiles = tiles,
                       .columns = 20,
                       .rows = 20,
                       .sheet = image,
                       .empty = 1,
                       .repeat = repeat},
                      frame.origin, {.scale = size > 12 ? 1 : 1.3f, .opacity = paint.opacity});
      };
    case 2:
      return [=](Renderer &renderer) {
        renderer.draw(collision::Ball2<float>{.radius = radius}, frame, paint);
      };
    case 3:
      return [=](Renderer &renderer) {
        renderer.draw(collision::Box2<float>{.half = Vector(size, 5), .radius = radius}, frame,
                      paint);
      };
    case 4:
      return [=](Renderer &renderer) {
        renderer.draw_line(frame.origin, frame.origin + Vector(size, size * 0.4f), 2, paint);
      };
    case 5:
      return [=](Renderer &renderer) {
        renderer.look({});
        renderer.draw_text("a text\nof two", frame.origin, paint, 1 + static_cast<int>(size / 12));
      };
    case 6:
      return [=, inner = random.one_in(3) ? 0 : random.from(0, 1), start = random.from(-7, 7),
              sweep = random.one_in(4) ? 7 : random.from(-6.4f, 6.4f)](Renderer &renderer) {
        const float outer = size + radius;
        renderer.draw(
            render2d::Arc{.inner = inner * outer, .outer = outer, .start = start, .sweep = sweep},
            frame, paint);
      };
    case 7: {
      std::vector<Vector> points;
      for (int i = 2 + random.up_to(12); i > 0; i--)
        points.push_back(Vector(random.from(-60, 60), random.from(-40, 40)));
      return [=](Renderer &renderer) { renderer.draw_polyline(points, 0.3f * size, paint, frame); };
    }
    case 8:
      return [=](Renderer &renderer) {
        renderer.draw_gradient({static_cast<int>(frame.origin.x()),
                                static_cast<int>(frame.origin.y()), 1 + static_cast<int>(3 * size),
                                1 + static_cast<int>(4 * radius)},
                               paint.color, static_cast<uint16_t>(~paint.color), paint.opacity);
      };
    case 9:
      return [=](Renderer &renderer) { // for all that comes after it
        renderer.clip({static_cast<int>(frame.origin.x()) / 2,
                       static_cast<int>(frame.origin.y()) / 2, 60 + static_cast<int>(3 * size),
                       70});
      };
    default:
      return [=](Renderer &renderer) {
        const std::vector<Vector> points{Vector(0, 0), Vector(size, 3), Vector(4, size)};
        renderer.draw(collision::Hull2<float>{.points = points, .radius = radius}, frame, paint);
      };
    }
  }
  void draw(Renderer &renderer) const {
    renderer.begin(camera);
    for (const auto &thing : things)
      thing(renderer);
  }
};
} // namespace render2d_test
using namespace render2d_test;
