// Tests of render2d against what each pixel should be, worked out in the simplest way and in
// double. They run on a computer, and some as target_test on a board.
#include <doctest/doctest.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <functional>
#include <iterator>
#include <limits>
#include <random>
#include <string>
#include <thread>
#include <vector>

#if defined(ESP_PLATFORM)
#include <esp_pthread.h>
#endif

#include "render2d.hpp"

namespace render2d = espp::render2d;
namespace collision = espp::collision;
using render2d::Camera;
using render2d::Frame;
using render2d::Image;
using render2d::Renderer;
using render2d::TileMap;
using render2d::Vector;

namespace {
#if defined(ESP_PLATFORM)
constexpr int kTimes = 1; // how much of everything
constexpr int kEach = 7;  // of how many pixels one is compared, as double is slow there
constexpr int kWide = 90;
#else
constexpr int kTimes = 10;
constexpr int kEach = 1;
constexpr int kWide = 300;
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

Picture picture_of(Renderer &renderer) {
  Picture picture(renderer.config().width, renderer.config().height, 0xdead);
  for (size_t strip = 0; strip < renderer.strips(); strip++)
    REQUIRE(renderer.render(strip, picture.strip(renderer, strip)));
  return picture;
}

Frame frame_at(float x, float y, float angle = 0) {
  return render2d::frame_at(Vector(x, y), angle);
}

struct Point {
  double x{0}, y{0};
};
/// A place in the world, in the picture.
Point to_picture(const Camera &camera, const Point &world) {
  const double c = std::cos(double{camera.angle}), s = std::sin(double{camera.angle}),
               x = world.x - camera.at.x(), y = world.y - camera.at.y();
  return {camera.on.x() + camera.zoom * (c * x + s * y),
          camera.on.y() + camera.zoom * (-s * x + c * y)};
}
Point to_world(const Camera &camera, const Point &picture) {
  const double c = std::cos(double{camera.angle}), s = std::sin(double{camera.angle}),
               x = (picture.x - camera.on.x()) / camera.zoom,
               y = (picture.y - camera.on.y()) / camera.zoom;
  return {camera.at.x() + c * x - s * y, camera.at.y() + s * x + c * y};
}
Point from_body(const Frame &frame, const Vector &p) {
  return {frame.origin.x() + double{frame.along.x()} * p.x() - double{frame.along.y()} * p.y(),
          frame.origin.y() + double{frame.along.y()} * p.x() + double{frame.along.x()} * p.y()};
}

double cross(const Point &a, const Point &b, const Point &c) {
  return (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
}
double distance_to_line(const Point &a, const Point &b, const Point &p) {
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
int white(uint16_t color) { return ((color >> 5 & 63) * 32 + 31) / 63; }
} // namespace

TEST_CASE("shapes cover as much of each pixel as they should") {
  Random random(1);
  int most_off = 0;
  size_t seen = 0;
  for (int run = 0; run < 40 * kTimes; run++) {
    Renderer renderer({.width = 90, .height = 70, .strip_height = 1 + random.up_to(80)});
    const Camera camera{.at = Vector(random.from(-20, 20), random.from(-20, 20)),
                        .on = Vector(45, 35),
                        .zoom = random.one_in(3) ? 1 : random.from(0.3f, 4),
                        .angle = random.one_in(2) ? 0 : random.from(-4, 4)};
    const Frame frame = frame_at(camera.at.x() + random.from(-30, 30) / camera.zoom,
                                 camera.at.y() + random.from(-25, 25) / camera.zoom,
                                 random.one_in(2) ? 0 : random.from(-4, 4));
    renderer.begin(camera);
    const float size = random.from(0.5f, 30) / camera.zoom;
    float radius = random.one_in(3) ? 0 : random.from(0, 12) / camera.zoom;
    std::vector<Vector> points;
    const render2d::Paint paint{.color = 0xffff};
    bool drawn = false;
    switch (run % 4) {
    case 0:
      points = {Vector(random.from(-3, 3), 2)};
      drawn = renderer.draw(collision::Ball2<float>{.center = points[0], .radius = radius}, frame,
                            paint);
      break;
    case 1:
      points = {Vector(-size, random.from(-size, size)), Vector(size, 0)};
      radius += 0.3f / camera.zoom;
      drawn = renderer.draw(
          collision::Capsule2<float>{.from = points[0], .to = points[1], .radius = radius}, frame,
          paint);
      break;
    case 2: {
      const Vector half(size, random.from(0.3f, 20) / camera.zoom), center(1, -2);
      points = {center + Vector(-half.x(), -half.y()), center + Vector(half.x(), -half.y()),
                center + half, center + Vector(-half.x(), half.y())};
      drawn = renderer.draw(
          collision::Box2<float>{.half = half, .center = center, .radius = radius}, frame, paint);
      break;
    }
    default:
      for (int i = 3 + random.up_to(5); i > 0; i--)
        points.push_back(Vector(random.from(-size, size), random.from(-size, size)));
      drawn =
          renderer.draw(collision::Hull2<float>{.points = points, .radius = radius}, frame, paint);
    }
    const Picture picture = picture_of(renderer);
    std::vector<Point> corners;
    std::transform(
        points.begin(), points.end(), std::back_inserter(corners),
        [&](const Vector &point) { return to_picture(camera, from_body(frame, point)); });
    const Outer outer(corners);
    int off = 0, covered = 0;
    for (int y = 0; y < picture.height; y++)
      for (int x = std::min(y & 7, kEach - 1); x < picture.width; x += kEach) {
        const double away = outer.distance({x + 0.5, y + 0.5}) - radius * camera.zoom;
        const int expected = static_cast<int>(std::lround(std::clamp(0.5 - away, 0.0, 1.0) * 32));
        off = std::max(off, std::abs(white(picture.at(x, y)) - expected));
        covered += expected > 1 ? 1 : 0;
      }
    CAPTURE(run);
    CAPTURE(radius);
    CAPTURE(camera.zoom);
    CHECK(off <= 2);
    CHECK((drawn || covered == 0));
    most_off = std::max(most_off, off);
    seen += covered > 0 ? 1 : 0;
  }
  MESSAGE(seen << " shapes, at most " << most_off << " of 32 off");
  CHECK(seen > static_cast<size_t>(30 * kTimes));
}

namespace {
/// How far a shape is from what it should be at most, of 32, and how many pixels are off by more
/// than 2.
struct Off {
  int most{0}, count{0};
};
Off compare(Renderer &renderer, const std::vector<Vector> &points, float radius) {
  const Picture picture = picture_of(renderer);
  std::vector<Point> corners;
  std::transform(points.begin(), points.end(), std::back_inserter(corners),
                 [](const Vector &point) {
                   return Point{point.x(), point.y()};
                 });
  const Outer outer(corners);
  Off off;
  for (int y = 0; y < picture.height; y++)
    for (int x = std::min(y & 7, kEach - 1); x < picture.width; x += kEach) {
      const double away = outer.distance({x + 0.5, y + 0.5}) - double{radius};
      const int expected = static_cast<int>(std::lround(std::clamp(0.5 - away, 0.0, 1.0) * 32));
      const int by = std::abs(white(picture.at(x, y)) - expected);
      off.most = std::max(off.most, by);
      off.count += by > 2 ? 1 : 0;
    }
  return off;
}
} // namespace

TEST_CASE("points on a line and on the sides of a polygon do no harm") {
  Random random(8);
  const render2d::Paint paint{.color = 0xffff};
  Renderer renderer({.width = 64, .height = 64, .strip_height = 64});
  std::vector<uint16_t> buffer(renderer.strip_pixels());
  SUBCASE("all on a line") { // (these were too many for the room that there is)
    std::vector<Vector> points;
    for (int i = 0; i < 16; i++)
      points.push_back(Vector(-16.3721657f, 29.1073456f) +
                       (Vector(-7.72563934f, 66.6834488f) - Vector(-16.3721657f, 29.1073456f)) *
                           (static_cast<float>(i) / 15));
    renderer.begin();
    renderer.draw(collision::Hull2<float>{.points = points, .radius = 2}, frame_at(40, 0), paint);
    CHECK(renderer.render(0, buffer));
    for (int run = 0; run < 3000 * kTimes; run++) {
      const Vector from(random.from(0, 64), random.from(0, 64)),
          to(random.from(0, 64), random.from(0, 64));
      const int count = 9 + random.up_to(7);
      points.clear();
      for (int i = 0; i < count; i++)
        points.push_back(from +
                         (to - from) * (static_cast<float>(i) / static_cast<float>(count - 1)));
      renderer.begin();
      renderer.draw(collision::Hull2<float>{.points = points, .radius = 2}, {}, paint);
      REQUIRE(renderer.render(0, buffer));
      if (run % 100 != 0)
        continue;
      const Off off = compare(renderer, {from, to}, 2);
      CHECK(off.most <= 2);
    }
  }
  SUBCASE("a hair beside a side") {
    // (such as from a drawing program with four decimals)
    for (int run = 0; run < (kEach == 1 ? 600 : 20); run++) {
      const bool turned = run % 2 == 0;
      const float half_x = turned ? 20.0f : 12.0f, half_y = turned ? 12.0f : 20.0f,
                  noise = std::pow(10.0f, random.from(-6.5f, -2.5f));
      const std::vector<Vector> real{Vector(-half_x, -half_y), Vector(half_x, -half_y),
                                     Vector(half_x, half_y), Vector(-half_x, half_y)};
      std::vector<Vector> all, seen;
      for (size_t i = 0; i < real.size(); i++) {
        const Vector middle = (real[i] + real[(i + 1) % 4]) * 0.5f;
        all.push_back(real[i]);
        all.push_back(middle + Vector(random.from(-noise, noise), random.from(-noise, noise)));
      }
      const float angle = random.one_in(2) ? 0 : 1.5707963f * static_cast<float>(random.up_to(3));
      const render2d::Frame frame = frame_at(32, 32, angle);
      std::transform(real.begin(), real.end(), std::back_inserter(seen),
                     [&](const Vector &point) { return frame.to_world(point); });
      const float radius = random.one_in(2) ? 0.0f : 3.0f;
      renderer.begin();
      CHECK(renderer.draw(collision::Hull2<float>{.points = all, .radius = radius}, frame, paint));
      const Off off = compare(renderer, seen, radius);
      CAPTURE(run);
      CAPTURE(noise);
      CHECK(off.most <= 2);
    }
  }
  SUBCASE("pixels that are right on a side of two parts") {
    const std::vector<Vector> real{Vector(-8, -16), Vector(0, -16), Vector(8, 0), Vector(-8, 0)},
        all{Vector(-8, -16),       Vector(0, -16),    Vector(-8.000001f, -8.000001f),
            Vector(-8.000001f, 0), Vector(0, 1e-06f), Vector(7.999999f, 0)};
    for (int turn = 0; turn < 16; turn++) {
      const render2d::Frame frame = frame_at(24, 24, 0.39269908f * static_cast<float>(turn));
      std::vector<Vector> seen;
      std::transform(real.begin(), real.end(), std::back_inserter(seen),
                     [&](const Vector &point) { return frame.to_world(point); });
      renderer.begin();
      CHECK(renderer.draw(collision::Hull2<float>{.points = all}, frame, paint));
      const Off off = compare(renderer, seen, 0);
      CAPTURE(turn);
      CHECK(off.most <= 2);
    }
  }
  SUBCASE("two corners that are nearly one, on a side that is nearly straight") {
    Renderer wide({.width = kWide, .height = kWide, .strip_height = kWide});
    const float half = 0.45f * static_cast<float>(kWide);
    for (int run = 0; run < (kEach == 1 ? 300 : 5); run++) {
      const float apart = std::pow(10.0f, random.from(-3.3f, -1)),
                  at = random.from(-0.9f, 0.9f) * half,
                  bend = std::pow(10.0f, random.from(-4.2f, -1)) * (half - std::abs(at)),
                  other = std::pow(10.0f, random.from(-4.2f, -1)) * random.from(-1, 1) * apart;
      const std::vector<Vector> points{
          Vector(-half, -10), Vector(at, -10 - bend), Vector(at + apart, -10 - bend + other),
          Vector(half, -10),  Vector(half, 10),       Vector(-half, 10)};
      const render2d::Frame frame =
          frame_at(kWide / 2 + random.from(0, 1), kWide / 2, random.from(0, 6.3f));
      std::vector<Vector> seen;
      std::transform(points.begin(), points.end(), std::back_inserter(seen),
                     [&](const Vector &point) { return frame.to_world(point); });
      wide.begin();
      CHECK(wide.draw(collision::Hull2<float>{.points = points}, frame, paint));
      const Off off = compare(wide, seen, 0);
      CAPTURE(run);
      CHECK(off.most <= 2);
    }
  }
  SUBCASE("nearly on a line, in any order") {
    for (int run = 0; run < (kEach == 1 ? 400 : 8); run++) { // (what is right takes long to find)
      const float angle = random.one_in(3) ? 1.5707963f : random.from(0, 6.3f),
                  thick = std::pow(10.0f, random.from(-6, 0));
      const Vector along(std::cos(angle), std::sin(angle));
      std::vector<Vector> points;
      const float size = random.one_in(4) ? 0.001f : 28;
      for (int i = 3 + random.up_to(13); i > 0; i--)
        points.push_back(Vector(32, 32) + along * random.from(-size, size) +
                         along.perpendicular() * random.from(-thick, thick));
      const float radius = random.one_in(2) ? random.from(0.5f, 6) : random.from(0, 0.5f);
      renderer.begin();
      renderer.draw(collision::Hull2<float>{.points = points, .radius = radius}, {}, paint);
      const Off off = compare(renderer, points, radius);
      CAPTURE(run);
      CAPTURE(thick);
      CAPTURE(radius);
      CHECK(off.most <= 2);
    }
  }
  SUBCASE("on the sides") {
    for (int run = 0; run < 20 * kTimes; run++) {
      // a triangle or a turned square, with some points on each side
      const int corners = 3 + run % 3, between = 1 + random.up_to(corners == 5 ? 1 : 2);
      const float turned = random.from(0, 6), radius = run % 2 == 0 ? 0 : random.from(0.5f, 8);
      std::vector<Vector> real, all;
      for (int i = 0; i < corners; i++) {
        const float angle =
            turned + 6.2831853f * static_cast<float>(i) / static_cast<float>(corners);
        real.push_back(Vector(32 + 18 * std::cos(angle), 32 + 18 * std::sin(angle)));
      }
      for (size_t i = 0; i < real.size(); i++)
        for (int k = 0; k <= between; k++)
          all.push_back(real[i] + (real[(i + 1) % real.size()] - real[i]) *
                                      (static_cast<float>(k) / static_cast<float>(between + 1)));
      renderer.begin();
      CHECK(renderer.draw(collision::Hull2<float>{.points = all, .radius = radius}, {}, paint));
      const Off off = compare(renderer, real, radius);
      CAPTURE(run);
      CHECK(off.most <= 2);
    }
  }
}

TEST_CASE("small dots, and lines along the pixels, far from the corner of the picture") {
  Random random(9);
  Renderer renderer({.width = 2048, .height = 16, .strip_height = 16});
  std::vector<uint16_t> buffer(renderer.strip_pixels());
  const auto level = [&](int x, int y) {
    return x < 0 || y < 0 || x > 2047 || y > 15 ? 0
                                                : white(buffer[static_cast<size_t>(y * 2048 + x)]);
  };
  size_t wrong = 0;
  for (int run = 0; run < 200 * kTimes; run++) {
    const Vector at(random.from(300, 2000), random.from(4, 12));
    const float radius = random.from(0.1f, 0.45f);
    renderer.begin();
    renderer.draw(collision::Ball2<float>{.radius = radius}, render2d::frame_at(at), {});
    REQUIRE(renderer.render(0, buffer));
    const int x = static_cast<int>(at.x()), y = static_cast<int>(at.y());
    for (int dy = -1; dy <= 1; dy++)
      for (int dx = -1; dx <= 1; dx++) {
        const double away = std::hypot(x + dx + 0.5 - at.x(), y + dy + 0.5 - at.y()) - radius;
        const double expected = std::clamp(0.5 - away, 0.0, 1.0) * 32;
        wrong += std::abs(level(x + dx, y + dy) - expected) > 2 ? 1 : 0;
      }
  }
  CHECK(wrong == 0);
  for (int run = 0; run < 200 * kTimes; run++) {
    const float from = random.from(300, 1000), to = random.from(1010, 2000);
    renderer.begin();
    renderer.draw_line(Vector(to, 8.5f), Vector(from, 8.5f), 2, {});
    REQUIRE(renderer.render(0, buffer));
    for (const auto &[end, way] : {std::pair(from, -1.0), std::pair(to, 1.0)}) {
      const int x = static_cast<int>(end);
      for (int dx = -3; dx <= 3; dx++) {
        const double away = (x + dx + 0.5 - double{end}) * way - 1;
        const double expected = std::clamp(0.5 - away, 0.0, 1.0) * 32;
        wrong += std::abs(level(x + dx, 8) - expected) > 2 ? 1 : 0;
      }
    }
  }
  CHECK(wrong == 0);
}

TEST_CASE("very large shapes have all of their rows") {
  const render2d::Paint paint{.color = 0xffff};
  Renderer renderer({.width = 120, .height = 40, .strip_height = 40});
  for (const float half : {1e3f, 1e4f, 5e4f, 1e5f, 4e5f}) { // a ground whose upper edge is in view
    CAPTURE(half);
    for (const float x : {0.0f, 0.3f, 0.7f}) {
      renderer.begin();
      CHECK(renderer.draw(collision::Box2<float>{.half = Vector(half, half)},
                          frame_at(60 + x * (half - 200), half + 10), paint));
      const Picture picture = picture_of(renderer);
      CHECK(std::count(picture.pixels.begin(), picture.pixels.begin() + 10 * 120, 0) == 10 * 120);
      CHECK(std::count(picture.pixels.begin() + 10 * 120, picture.pixels.end(), 0xffff) ==
            30 * 120);
    }
  }
  Random random(11);
  for (int run = 0; run < 100 * kTimes; run++) { // and planks, whose end is in view
    const float length = random.from(1000, 16000), angle = random.from(-0.1f, 0.1f);
    const Frame frame = frame_at(random.from(40, 80), random.from(15, 25), angle);
    renderer.begin();
    CHECK(renderer.draw(
        collision::Box2<float>{.half = Vector(length / 2, 6), .center = Vector(length / 2, 0)},
        frame, paint));
    const Picture picture = picture_of(renderer);
    int wrong = 0;
    for (int y = 0; y < picture.height; y++)
      for (int x = std::min(y & 7, kEach - 1); x < picture.width; x += kEach) {
        const double dx = x + 0.5 - frame.origin.x(), dy = y + 0.5 - frame.origin.y();
        const double u = frame.along.x() * dx + frame.along.y() * dy,
                     v = -frame.along.y() * dx + frame.along.x() * dy;
        const double away = std::max(-u, std::abs(v) - 6); // (not right beside its corners)
        if (u > -1 && u < 1 && std::abs(v) > 5)
          continue;
        const double expected = std::clamp(0.5 - away, 0.0, 1.0) * 32;
        wrong += std::abs(white(picture.at(x, y)) - expected) > 2 ? 1 : 0;
      }
    CAPTURE(run);
    CHECK(wrong == 0);
  }
}

TEST_CASE("images have all of their rows and columns, however they are turned") {
  // Turned by quarters their rims are right on the middle of pixels
  for (const int size : {15, 16}) {
    const std::vector<uint16_t> pixels(static_cast<size_t>(size * size), 0x07e0);
    const Image image{.pixels = pixels.data(), .width = size, .height = size};
    const std::vector<uint8_t> tile{0};
    for (const float scale : {1.0f, 2.0f, 3.0f, 1.5f}) {
      for (int quarter = 0; quarter < 4; quarter++) {
        for (int flips = 0; flips < 4; flips++) {
          CAPTURE(size);
          CAPTURE(scale);
          CAPTURE(quarter);
          CAPTURE(flips);
          const float large = static_cast<float>(size) * scale;
          if (large != std::floor(large))
            continue;
          // four side by side, and one tile map
          Renderer renderer({.width = 220, .height = 70, .strip_height = 70});
          for (const float half : {0.0f, 0.5f}) {
            renderer.begin();
            for (int i = 0; i < 4; i++)
              renderer.draw(image,
                            frame_at(30 + half + large * static_cast<float>(i), 32 + half,
                                     1.5707963f * static_cast<float>(quarter)),
                            {.scale = scale, .flip_x = flips % 2 == 1, .flip_y = flips / 2 == 1});
            const Picture picture = picture_of(renderer);
            const auto whole = static_cast<long>(large);
            CHECK(std::count(picture.pixels.begin(), picture.pixels.end(), 0x07e0) ==
                  4 * whole * whole);
            const auto line = picture.pixels.begin() + 32 * 220;
            const auto first = std::find(line, line + 220, 0x07e0);
            // (it begins at the same one whichever way it is turned)
            CHECK(first - line == std::lround(std::ceil(30 + half - large / 2 - 0.5f)));
            CHECK(std::all_of(first, first + 4 * whole, [](uint16_t color) { return color != 0; }));
          }
          if (flips == 0) {
            renderer.begin({.at = Vector(10, 10),
                            .on = Vector(60, 35),
                            .zoom = scale,
                            .angle = 1.5707963f * static_cast<float>(quarter)});
            renderer.draw(
                {.tiles = tile,
                 .columns = 1,
                 .rows = 1,
                 .sheet = image,
                 .tile_width = size,
                 .tile_height = size},
                Vector(10 - static_cast<float>(size) / 2, 10 - static_cast<float>(size) / 2));
            const Picture picture = picture_of(renderer);
            const auto whole = static_cast<long>(large);
            CHECK(std::count(picture.pixels.begin(), picture.pixels.end(), 0x07e0) ==
                  whole * whole);
          }
        }
      }
    }
  }
}

TEST_CASE("a very large image does not drift") {
  std::vector<uint16_t> pixels(64);
  for (size_t i = 0; i < pixels.size(); i++)
    pixels[i] = static_cast<uint16_t>(i + 1);
  Renderer renderer({.width = 2048, .height = 1, .strip_height = 1});
  for (const float scale : {31.7f, 32.0f, 30.1f}) {
    renderer.begin();
    CHECK(renderer.draw(Image{.pixels = pixels.data(), .width = 64, .height = 1},
                        frame_at(32 * scale, 0), {.scale = scale}));
    const Picture picture = picture_of(renderer);
    int wrong = 0;
    for (int x = 0; x < 2048; x++) {
      const double u = (x + 0.5) / double{scale}, off = 0.6 / double{scale}; // of a pixel
      const auto is = [&](double at) {
        return picture.at(x, 0) == (at >= 0 && at < 64 ? static_cast<int>(at) + 1 : 0);
      };
      wrong += is(u) || is(u - off) || is(u + off) ? 0 : 1;
    }
    CHECK(wrong == 0);
  }
}

TEST_CASE("images side by side have no gaps, and lines of tiles no steps") {
  // where the camera is turned by an eighth or a quarter, and the seams are right on the middle of
  // pixels
  const std::vector<uint16_t> pixels(16 * 16, 0x07e0);
  const Image image{.pixels = pixels.data(), .width = 16, .height = 16};
  Renderer renderer({.width = 160, .height = 60, .strip_height = 60});
  for (int eighth = 0; eighth < 8; eighth++)
    for (const float zoom : {1.0f, 1.4142135f, 2.0f})
      for (const float half : {0.0f, 0.5f}) {
        CAPTURE(eighth);
        CAPTURE(zoom);
        CAPTURE(half);
        renderer.begin({.at = Vector(8, 8),
                        .on = Vector(80 + half, 30 + half),
                        .zoom = zoom,
                        .angle = 0.78539816f * static_cast<float>(eighth)});
        size_t count = 0;
        for (int y = -7; y <= 7; y++)
          for (int x = -7; x <= 7; x++)
            count += renderer.draw(image,
                                   frame_at(static_cast<float>(16 * x), static_cast<float>(16 * y)))
                         ? 1
                         : 0;
        CHECK(count > 10);
        CHECK(renderer.counts().left_out == 0);
        const Picture picture = picture_of(renderer);
        CHECK(std::count(picture.pixels.begin(), picture.pixels.end(), 0) == 0);
      }
  // stripes, one pixel wide: from one to the next it is always the same way, and never two of one
  // color or one that is left out
  std::vector<uint16_t> stripes(16 * 16);
  for (size_t i = 0; i < stripes.size(); i++)
    stripes[i] = static_cast<uint16_t>(16 + i / 16);
  const std::vector<uint8_t> tiles{0};
  Renderer wide({.width = 1000, .height = 20, .strip_height = 20});
  for (int quarter = 0; quarter < 4; quarter++)
    for (const float half : {0.0f, 0.5f}) {
      CAPTURE(quarter);
      CAPTURE(half);
      wide.begin({.at = Vector(3, 5),
                  .on = Vector(200 + half, 10 + half),
                  .angle = 1.5707963f * static_cast<float>(quarter)});
      CHECK(wide.draw({.tiles = tiles,
                       .columns = 1,
                       .rows = 1,
                       .sheet = {.pixels = stripes.data(), .width = 16, .height = 16},
                       .repeat = true}));
      const Picture picture = picture_of(wide);
      const std::array<int, 4> across{0, 1, 0, 15}, down{1, 0, 15, 0};
      int wrong = 0;
      for (int y = 1; y < 20; y++)
        for (int x = 1; x < 1000; x++) {
          const int is = picture.at(x, y);
          wrong += (is - picture.at(x - 1, y) + 16) % 16 != across[static_cast<size_t>(quarter)];
          wrong += (is - picture.at(x, y - 1) + 16) % 16 != down[static_cast<size_t>(quarter)];
        }
      CHECK(wrong == 0);
    }
}

TEST_CASE("a small tile map that repeats goes with the camera") {
  // As it is with a slight zoom or turn, and far from where it begins
  std::vector<uint16_t> pixels(16 * 16);
  for (size_t i = 0; i < pixels.size(); i++)
    pixels[i] = static_cast<uint16_t>(i + 1);
  const std::vector<uint8_t> tiles{0};
  const TileMap map{.tiles = tiles,
                    .columns = 1,
                    .rows = 1,
                    .sheet = {.pixels = pixels.data(), .width = 16, .height = 16},
                    .repeat = true};
  Random random(10);
  size_t wrong = 0, all = 0;
  for (int run = 0; run < 20 * kTimes; run++) {
    const Camera camera{.at = Vector(random.from(-3000, 3000), random.from(-3000, 3000)),
                        .on = Vector(random.from(0, 200), random.from(0, 60)),
                        .zoom = run % 3 == 0 ? 1 : 1 + random.from(-0.008f, 0.008f),
                        .angle = run % 3 == 1 ? 0 : random.from(-0.008f, 0.008f)};
    Renderer renderer({.width = 200, .height = 60, .strip_height = 60});
    renderer.begin(camera);
    REQUIRE(renderer.draw(map));
    const Picture picture = picture_of(renderer);
    for (int y = 0; y < picture.height; y++)
      for (int x = std::min(y & 7, kEach - 1); x < picture.width; x += kEach) {
        const Point world = to_world(camera, {x + 0.5, y + 0.5});
        bool right = false;
        for (const double du : {-0.6, -0.12, 0.0, 0.12, 0.6}) // (upright it goes to whole pixels)
          for (const double dv : {-0.6, -0.12, 0.0, 0.12, 0.6}) {
            const auto part = [](double v) {
              return static_cast<int>(v - std::floor(v / 16) * 16) % 16;
            };
            right = right || picture.at(x, y) == 1 + part(world.y + dv) * 16 + part(world.x + du);
          }
        wrong += right ? 0 : 1;
        all++;
      }
  }
  CAPTURE(all);
  CHECK(wrong == 0);
  // and endlessly far
  Renderer renderer({.width = 40, .height = 40, .strip_height = 40, .background = 0});
  renderer.begin({.at = Vector(5e6f, -3e6f)});
  CHECK(renderer.draw(map));
  const Picture picture = picture_of(renderer);
  CHECK(std::count(picture.pixels.begin(), picture.pixels.end(), 0) == 0);
}

TEST_CASE("images show the pixel that is there") {
  Random random(2);
  // each pixel of the image has another color, none of them 0, which is the background
  const int width = 37, height = 29, stride = 41;
  std::vector<uint16_t> pixels(static_cast<size_t>(stride * height), 0xffff);
  for (int y = 0; y < height; y++)
    for (int x = 0; x < width; x++)
      pixels[static_cast<size_t>(y * stride + x)] = static_cast<uint16_t>(1 + y * width + x);
  const Image image{.pixels = pixels.data(), .width = width, .height = height, .stride = stride};
  size_t seen = 0, wrong = 0;
  for (int run = 0; run < 40 * kTimes; run++) {
    Renderer renderer({.width = 80, .height = 60, .strip_height = 1 + random.up_to(70)});
    const bool upright = run % 3 == 0;
    const Camera camera{.at = Vector(random.from(-500, 500), random.from(-500, 500)),
                        .on = Vector(random.from(0, 80), random.from(0, 60)),
                        .zoom = upright ? 1 : random.from(0.2f, 3),
                        .angle = upright ? 0 : random.from(-4, 4)};
    // (upright, where it is clear which pixel is the nearest)
    const auto clear = [&](float place) {
      return upright ? std::floor(place) + random.from(0.05f, 0.4f) : place;
    };
    const Point middle =
        to_world(camera, {clear(random.from(-20, 100)), clear(random.from(-20, 80))});
    const Frame frame = frame_at(static_cast<float>(middle.x), static_cast<float>(middle.y),
                                 upright ? 0 : random.from(-4, 4));
    const render2d::Sprite how{.scale = upright ? 1 : random.from(0.3f, 4),
                               .flip_x = random.one_in(2),
                               .flip_y = random.one_in(2)};
    renderer.begin(camera);
    const bool drawn = renderer.draw(image, frame, how);
    const Picture picture = picture_of(renderer);
    // Upright it goes to whole pixels
    Point on = to_picture(camera, {frame.origin.x(), frame.origin.y()});
    if (upright)
      on = {std::floor(on.x - width / 2.0 + 0.5) + width / 2.0,
            std::floor(on.y - height / 2.0 + 0.5) + height / 2.0};
    const double turned = std::atan2(frame.along.y(), frame.along.x()) - camera.angle,
                 large = double{camera.zoom} * how.scale;
    int visible = 0;
    for (int y = 0; y < picture.height; y++)
      for (int x = std::min(y & 7, kEach - 1); x < picture.width; x += kEach) {
        const double dx = x + 0.5 - on.x, dy = y + 0.5 - on.y;
        const double u = width / 2.0 + (how.flip_x ? -1 : 1) *
                                           (std::cos(turned) * dx + std::sin(turned) * dy) / large,
                     v = height / 2.0 + (how.flip_y ? -1 : 1) *
                                            (-std::sin(turned) * dx + std::cos(turned) * dy) /
                                            large;
        // any pixel that is within a little of that place is right
        const uint16_t is = picture.at(x, y);
        bool right = false;
        constexpr double kOff = 0.02;
        for (const double du : {-kOff, 0.0, kOff})
          for (const double dv : {-kOff, 0.0, kOff}) {
            const int column = static_cast<int>(std::floor(u + du)),
                      line = static_cast<int>(std::floor(v + dv));
            const bool in = column >= 0 && line >= 0 && column < width && line < height;
            right = right || is == (in ? 1 + line * width + column : 0);
          }
        wrong += right ? 0 : 1;
        visible += is != 0 ? 1 : 0;
      }
    CAPTURE(run);
    CHECK((drawn || visible == 0));
    seen += visible > 0 ? 1 : 0;
  }
  CHECK(wrong == 0);
  CHECK(seen > static_cast<size_t>(20 * kTimes));
}

TEST_CASE("tile maps show the tile that is there") {
  Random random(3);
  // 3 x 2 tiles of 7 x 5 on a sheet that is a little larger; each pixel of it has another color
  const int tile_width = 7, tile_height = 5, sheet_width = 23, sheet_height = 12;
  std::vector<uint16_t> pixels(static_cast<size_t>(sheet_width * sheet_height));
  for (size_t i = 0; i < pixels.size(); i++)
    pixels[i] = static_cast<uint16_t>(i + 1);
  size_t seen = 0, wrong = 0;
  for (int run = 0; run < 40 * kTimes; run++) {
    Renderer renderer({.width = 80, .height = 60, .strip_height = 1 + random.up_to(70)});
    const bool upright = run % 3 == 0;
    TileMap map{.columns = 1 + random.up_to(12),
                .rows = 1 + random.up_to(12),
                .sheet = {.pixels = pixels.data(), .width = sheet_width, .height = sheet_height},
                .tile_width = tile_width,
                .tile_height = tile_height,
                .empty = 2,
                .repeat = random.one_in(2)};
    std::vector<uint8_t> tiles(static_cast<size_t>(map.columns * map.rows));
    std::generate(tiles.begin(), tiles.end(), [&] { // (6 and 7 are not on the sheet)
      return static_cast<uint8_t>(random.up_to(7));
    });
    map.tiles = tiles;
    REQUIRE(map.is_valid());
    const Camera camera{.at = Vector(random.from(-60, 60), random.from(-60, 60)),
                        .on = Vector(40, 30),
                        .zoom = upright ? 1 : random.from(0.1f, 4),
                        .angle = upright ? 0 : random.from(-4, 4)};
    Vector at(random.from(-60, 60), random.from(-60, 60));
    if (upright) // where it is clear which pixel is the nearest
      at = Vector(std::floor(at.x()) - camera.on.x() + camera.at.x() + 0.3f,
                  std::floor(at.y()) - camera.on.y() + camera.at.y() + 0.3f);
    renderer.begin(camera);
    const bool drawn = renderer.draw(map, at);
    const Picture picture = picture_of(renderer);
    const Point corner = to_picture(camera, {at.x(), at.y()});
    const Point moved = upright ? Point{std::floor(corner.x + 0.5) - corner.x,
                                        std::floor(corner.y + 0.5) - corner.y}
                                : Point{};
    int visible = 0;
    const auto color_at = [&](double u, double v) -> int {
      int column = static_cast<int>(std::floor(u)), line = static_cast<int>(std::floor(v));
      if (map.repeat) {
        column = (column % map.width() + map.width()) % map.width();
        line = (line % map.height() + map.height()) % map.height();
      }
      if (column < 0 || line < 0 || column >= map.width() || line >= map.height())
        return 0;
      const int tile =
          tiles[static_cast<size_t>(line / tile_height * map.columns + column / tile_width)];
      if (tile == 2 || tile > 5)
        return 0;
      return 1 + (tile / 3 * tile_height + line % tile_height) * sheet_width +
             tile % 3 * tile_width + column % tile_width;
    };
    for (int y = 0; y < picture.height; y++)
      for (int x = std::min(y & 7, kEach - 1); x < picture.width; x += kEach) {
        const Point world = to_world(camera, {x + 0.5 - moved.x, y + 0.5 - moved.y});
        bool right = false;
        const double off = map.repeat ? 0.05 : 0.02; // (that is rounded for each line)
        for (const double du : {-off, 0.0, off})
          for (const double dv : {-off, 0.0, off})
            right =
                right || picture.at(x, y) == color_at(world.x - at.x() + du, world.y - at.y() + dv);
        wrong += right ? 0 : 1;
        visible += picture.at(x, y) != 0 ? 1 : 0;
      }
    CAPTURE(run);
    CHECK((drawn || visible == 0));
    seen += visible > 0 ? 1 : 0;
  }
  CHECK(wrong == 0);
  CHECK(seen > static_cast<size_t>(20 * kTimes));
}

TEST_CASE("a sheet with more tiles than a number can say") {
  std::vector<uint16_t> pixels(256 * 256);
  for (size_t i = 0; i < pixels.size(); i++)
    pixels[i] = static_cast<uint16_t>(i + 1);
  std::vector<uint8_t> tiles(256);
  for (size_t i = 0; i < tiles.size(); i++)
    tiles[i] = static_cast<uint8_t>(i);
  Renderer renderer({.width = 256, .height = 1, .strip_height = 1});
  for (const int width : {256, 128, 100}) {
    CAPTURE(width);
    renderer.begin();
    CHECK(renderer.draw({.tiles = tiles,
                         .columns = 256,
                         .rows = 1,
                         .sheet = {.pixels = pixels.data(), .width = width, .height = 256},
                         .tile_width = 1,
                         .tile_height = 1}));
    const Picture picture = picture_of(renderer);
    for (int x = 0; x < 256; x++)
      CHECK(picture.at(x, 0) == x + 1);
  }
}

TEST_CASE("a color that is left out, and what is half transparent") {
  // an image of all colors that there are in 64 x 64, over a gray background
  std::vector<uint16_t> pixels(64 * 64);
  for (size_t i = 0; i < pixels.size(); i++)
    pixels[i] = static_cast<uint16_t>(i * 16 + i / 256);
  const uint16_t left_out = pixels[77], gray = 0x8410;
  const Image image{.pixels = pixels.data(), .width = 64, .height = 64, .transparent = left_out};
  const std::vector<uint8_t> one{0};
  const TileMap map{
      .tiles = one, .columns = 1, .rows = 1, .sheet = image, .tile_width = 64, .tile_height = 64};
  Renderer renderer({.width = 64, .height = 64, .strip_height = 13, .background = gray});
  for (const float opacity : {1.0f, 0.75f, 0.3f, 0.02f}) {
    CAPTURE(opacity);
    for (int way = 0; way < 4; way++) {
      CAPTURE(way);
      renderer.begin(way == 2 ? Camera{.zoom = 1.0137f} : Camera{});
      const Frame middle = frame_at(32, 32);
      if (way == 0)
        CHECK(renderer.draw(image, middle, {.opacity = opacity}));
      else if (way == 1)
        CHECK(renderer.draw(image, middle, {.flip_x = true, .opacity = opacity}));
      else
        CHECK(renderer.draw(map, {}, {.opacity = opacity}));
      const Picture picture = picture_of(renderer);
      int off = 0;
      for (int y = 0; y < 63; y++)
        for (int x = 0; x < 63; x++) {
          const double zoom = way == 2 ? 1.0137 : 1;
          const int column = static_cast<int>((x + 0.5) / zoom),
                    line = static_cast<int>((y + 0.5) / zoom);
          const uint16_t color =
              pixels[static_cast<size_t>(line * 64 + (way == 1 ? 63 - column : column))];
          const uint16_t is = picture.at(x, y);
          if (color == left_out) {
            CHECK(is == gray);
            continue;
          }
          const auto part = [&](int shift, int most) {
            const double expected = (color >> shift & most) * double{opacity} +
                                    (gray >> shift & most) * (1 - double{opacity});
            off = std::max(off, static_cast<int>(std::ceil(
                                    std::abs((is >> shift & most) - expected) - most / 64.0)));
          };
          part(11, 31);
          part(5, 63);
          part(0, 31);
        }
      CHECK(off <= 1); // (opacity has 32 steps, and what is less than one of a color is cut off)
    }
  }
  renderer.begin();
  CHECK_FALSE(renderer.draw(image, frame_at(32, 32), {.opacity = 0}));
  CHECK_FALSE(renderer.draw(image, frame_at(32, 32), {.opacity = -1}));
  CHECK(renderer.draw(image, frame_at(32, 32), {.opacity = 7}));
}

namespace {
/// An image with a palette, in memory of just the right size, and the colors of its pixels.
struct Indexed {
  std::vector<uint8_t> indices{};
  std::vector<uint16_t> colors{};
  std::vector<uint8_t> opacity{};
  std::vector<uint8_t> index_of{}; ///< of each pixel
  Image image{};

  Indexed(Random &random, int width, int height, int bits)
      : colors(size_t{1} << bits)
      , index_of(static_cast<size_t>(width) * static_cast<size_t>(height)) {
    std::generate(colors.begin(), colors.end(),
                  [&] { return static_cast<uint16_t>(random.source()); });
    std::generate(index_of.begin(), index_of.end(),
                  [&] { return static_cast<uint8_t>(random.up_to((1 << bits) - 1)); });
    const int stride = width + (random.one_in(2) ? random.up_to(5) : 0);
    const auto first = static_cast<size_t>(random.one_in(2) ? random.up_to(5) : 0);
    const size_t end =
        first + static_cast<size_t>(stride) * static_cast<size_t>(height - 1) + size_t(width);
    indices.resize(bits == 8 ? end : (end + 1) / 2);
    std::generate(indices.begin(), indices.end(),
                  [&] { return static_cast<uint8_t>(random.source()); });
    for (int y = 0; y < height; y++)
      for (int x = 0; x < width; x++) {
        const size_t place = first + static_cast<size_t>(y * stride + x);
        const uint8_t index = index_of[static_cast<size_t>(y * width + x)];
        uint8_t &byte = indices[bits == 8 ? place : place / 2];
        byte = static_cast<uint8_t>(bits == 8        ? index
                                    : place % 2 == 0 ? (byte & 0x0f) | index << 4
                                                     : (byte & 0xf0) | index);
      }
    image = {.width = width,
             .height = height,
             .stride = stride == width ? 0 : stride,
             .indices = indices.data(),
             .first = first,
             .bits = bits,
             .palette = {.colors = colors}};
  }
  /// The same picture without a palette.
  std::vector<uint16_t> pixels() const {
    std::vector<uint16_t> all(index_of.size());
    std::transform(index_of.begin(), index_of.end(), all.begin(),
                   [&](uint8_t index) { return colors[index]; });
    return all;
  }
};
/// Something with an image in it, anywhere and in any way: the same for the same seed.
void draw_any(Renderer &renderer, const Image &image, uint32_t seed, float opacity) {
  Random random(seed);
  static constexpr std::array<uint8_t, 9> tiles{0, 1, 2, 3, 1, 0, 9, 1, 2};
  const bool upright = random.one_in(2);
  renderer.begin(upright ? Camera{}
                         : Camera{.at = Vector(random.from(-9, 9), 3),
                                  .on = Vector(random.from(-9, 40), random.from(-9, 40)),
                                  .zoom = random.from(0.3f, 4),
                                  .angle = random.from(-4, 4)});
  if (random.one_in(2)) {
    const Vector at(random.from(-9, 50), random.from(-9, 50));
    renderer.draw(image, render2d::frame_at(at, upright ? 0 : random.from(-4, 4)),
                  {.scale = random.one_in(4) ? random.from(0.5f, 3) : 1,
                   .flip_x = random.one_in(2),
                   .flip_y = random.one_in(2),
                   .opacity = opacity});
  } else {
    renderer.draw({.tiles = tiles,
                   .columns = 3,
                   .rows = 3,
                   .sheet = image,
                   .tile_width = 1 + random.up_to(image.width - 1),
                   .tile_height = 1 + random.up_to(image.height - 1),
                   .repeat = random.one_in(2)},
                  Vector(random.from(-20, 30), random.from(-20, 30)),
                  {.scale = random.one_in(4) ? random.from(0.5f, 3) : 1, .opacity = opacity});
  }
}
} // namespace

TEST_CASE("an image with a palette is the same as one with those colors") {
  Random random(21);
  size_t seen = 0;
  for (uint32_t run = 0; run < 400 * kTimes; run++) {
    CAPTURE(run);
    const int width = 1 + random.up_to(30), height = 1 + random.up_to(20),
              bits = random.one_in(2) ? 4 : 8;
    Indexed indexed(random, width, height, bits);
    const float opacity = random.one_in(3) ? random.from(0.05f, 1) : 1;
    // some colors are holes, which is one color for the image without a palette
    constexpr uint16_t kHole = 0xf81f, kBackground = 0x8410;
    std::replace(indexed.colors.begin(), indexed.colors.end(), kHole, uint16_t{0});
    auto pixels = indexed.pixels();
    Image other{.pixels = pixels.data(), .width = width, .height = height};
    if (random.one_in(2)) {
      const int most = 1 << bits;
      indexed.opacity.resize(
          static_cast<size_t>(random.one_in(3) ? most : 1 + random.up_to(most - 1)));
      // (3 of 255 are too few to be seen, and 252 are as good as all)
      std::generate(indexed.opacity.begin(), indexed.opacity.end(), [&] {
        const int little = random.up_to(3);
        return static_cast<uint8_t>(random.one_in(2) ? little : 255 - little);
      });
      indexed.image.palette.opacity = indexed.opacity;
      for (size_t i = 0; i < pixels.size(); i++) {
        const uint8_t index = indexed.index_of[i];
        if (index < indexed.opacity.size() && indexed.opacity[index] < 128)
          pixels[i] = kHole;
      }
      other.transparent = kHole;
    }
    Image image = indexed.image;
    if (random.one_in(3)) { // a part of it
      const int x = random.up_to(width - 1), y = random.up_to(height - 1);
      const int part_width = 1 + random.up_to(width - x - 1),
                part_height = 1 + random.up_to(height - y - 1);
      image = image.part(x, y, part_width, part_height);
      other = other.part(x, y, part_width, part_height);
    }
    REQUIRE(image.is_valid());
    const Renderer::Config config{
        .width = 50, .height = 40, .strip_height = 1 + random.up_to(40), .background = kBackground};
    Renderer with(config), without(config);
    draw_any(with, image, run, opacity);
    draw_any(without, other, run, opacity);
    CHECK(with.counts().drawn == without.counts().drawn);
    const Picture picture = picture_of(with);
    REQUIRE(picture == picture_of(without));
    seen += picture == Picture(50, 40, kBackground) ? 0 : 1;
  }
  CHECK(seen > static_cast<size_t>(200 * kTimes));
}

TEST_CASE("each color of a palette can be more or less transparent") {
  // The same picture as one image for each of the colors, with an opacity of its own
  Random random(22);
  for (uint32_t run = 0; run < 20 * kTimes; run++) {
    CAPTURE(run);
    const int width = 1 + random.up_to(20), height = 1 + random.up_to(20), bits = run % 2 ? 4 : 8;
    Indexed indexed(random, width, height, bits);
    // (few of them, as each takes a picture)
    std::generate(indexed.index_of.begin(), indexed.index_of.end(),
                  [&] { return static_cast<uint8_t>(random.up_to(15)); });
    const size_t opacities = static_cast<size_t>(random.up_to(16));
    for (size_t i = 0; i < opacities; i++)
      indexed.opacity.push_back(static_cast<uint8_t>(random.up_to(255)));
    std::vector<uint8_t> bytes((indexed.index_of.size() + (bits == 4 ? 1 : 0)) /
                               (bits == 4 ? 2 : 1));
    for (size_t i = 0; i < indexed.index_of.size(); i++) {
      if (bits == 8)
        bytes[i] = indexed.index_of[i];
      else
        bytes[i / 2] |= static_cast<uint8_t>(indexed.index_of[i] << (i % 2 == 0 ? 4 : 0));
    }
    const Image image{.width = width,
                      .height = height,
                      .indices = bytes.data(),
                      .bits = bits,
                      .palette = {.colors = indexed.colors, .opacity = indexed.opacity}};
    const int of_all = random.one_in(2) ? 32 : 1 + random.up_to(31); // of 32
    const Renderer::Config config{
        .width = 40, .height = 40, .strip_height = 40, .background = std::nullopt};
    Renderer with(config), without(config);
    Picture picture(40, 40), expected(40, 40);
    for (size_t i = 0; i < picture.pixels.size(); i++)
      picture.pixels[i] = expected.pixels[i] = static_cast<uint16_t>(i * 40503);
    draw_any(with, image, run, static_cast<float>(of_all) / 32);
    CHECK(with.render(0, picture.pixels));
    for (size_t color = 0; color < 16; color++) {
      constexpr uint16_t kOther = 0xf81f, kThis = 0x1234;
      std::vector<uint16_t> pixels(indexed.index_of.size());
      std::transform(indexed.index_of.begin(), indexed.index_of.end(), pixels.begin(),
                     [&](uint8_t index) { return index == color ? kThis : kOther; });
      // (what it is in truth, if that is not the one of the others by chance)
      const uint16_t real = indexed.colors[color] == kOther ? kThis : indexed.colors[color];
      if (indexed.colors[color] == kOther)
        continue;
      std::replace(pixels.begin(), pixels.end(), kThis, real);
      const double of_this =
          color < opacities ? std::round(indexed.opacity[color] * 32 / 255.0) : 32;
      const double part = std::floor(of_this * of_all / 32 + 0.5);
      draw_any(without,
               {.pixels = pixels.data(), .width = width, .height = height, .transparent = kOther},
               run, static_cast<float>(part / 32));
      CHECK(without.render(0, expected.pixels));
    }
    CHECK(picture == expected);
  }
}

TEST_CASE("a palette with other colors counts as a change") {
  std::array<uint16_t, 256> colors{};
  std::array<uint8_t, 256> opacity{};
  opacity.fill(255);
  const std::array<uint8_t, 64> indices{};
  Image image{.width = 8, .height = 8, .indices = indices.data(), .palette = {.colors = colors}};
  Renderer renderer({.width = 40, .height = 40, .strip_height = 40});
  std::vector<uint16_t> buffer(renderer.strip_pixels());
  const std::vector<uint8_t> tiles(4);
  const auto changed = [&] {
    renderer.begin();
    REQUIRE(renderer.draw(image, frame_at(20, 20)));
    REQUIRE(renderer.draw({.tiles = tiles,
                           .columns = 2,
                           .rows = 2,
                           .sheet = image,
                           .tile_width = 8,
                           .tile_height = 8},
                          Vector(20, 0)));
    const bool has = renderer.has_changed(0);
    CHECK(renderer.render(0, buffer));
    return has;
  };
  for (const int bits : {8, 4}) {
    CAPTURE(bits);
    image.bits = bits;
    CHECK(changed());
    CHECK_FALSE(changed());
    const size_t count = size_t{1} << bits;
    for (const size_t which : {size_t{0}, size_t{1}, count / 2, count - 1}) {
      CAPTURE(which);
      colors[which]++;
      CHECK(changed());
      CHECK_FALSE(changed());
    }
    image.palette.opacity = std::span(opacity).first(3);
    CHECK(changed());
    CHECK_FALSE(changed());
    for (const size_t which : {0, 1, 2}) {
      CAPTURE(which);
      opacity[which]--;
      CHECK(changed());
      CHECK_FALSE(changed());
    }
    opacity[3]--; // of which it does not know
    CHECK_FALSE(changed());
    image.palette.opacity = std::span(opacity).first(4);
    CHECK(changed());
    image.palette = {.colors = colors};
    CHECK(changed());
  }
  colors[16]++; // which 4 bits cannot say
  CHECK_FALSE(changed());
  image.palette.opacity = opacity;
  CHECK(changed());
  opacity[16]--;
  CHECK_FALSE(changed());
  // the same colors twice in a picture, and only for one of them they are more transparent
  const auto draw_both = [&](std::span<const uint8_t> other) {
    renderer.begin();
    image.palette.opacity = {};
    REQUIRE(renderer.draw(image, frame_at(10, 10)));
    image.palette.opacity = other;
    REQUIRE(renderer.draw(image, frame_at(20, 20)));
    const bool has = renderer.has_changed(0);
    CHECK(renderer.render(0, buffer));
    return has;
  };
  CHECK(draw_both(opacity));
  CHECK_FALSE(draw_both(opacity));
  opacity[2]--;
  CHECK(draw_both(opacity));
  CHECK(draw_both({}));
  // more palettes than it remembers, of which one becomes another
  std::vector<std::array<uint16_t, 16>> many(9);
  const auto draw_many = [&] {
    renderer.begin();
    for (size_t i = 0; i < 2 * many.size(); i++) {
      image.palette.colors = many[i % many.size()];
      REQUIRE(renderer.draw(image, frame_at(static_cast<float>(2 * i), 20)));
    }
    const bool has = renderer.has_changed(0);
    CHECK(renderer.render(0, buffer));
    return has;
  };
  CHECK(draw_many());
  CHECK_FALSE(draw_many());
  for (auto &palette : many) {
    palette[5]++;
    CHECK(draw_many());
    CHECK_FALSE(draw_many());
  }
}

TEST_CASE("text") {
  Renderer renderer({.width = 100, .height = 60, .strip_height = 7});
  for (const int size : {1, 2, 3}) {
    CAPTURE(size);
    renderer.begin({.at = Vector(-5, 0), .zoom = 2, .angle = 0}); // it does not make letters larger
    const std::string text = "Ag\n~!\x01";
    CHECK(render2d::kSmallFont.size_of(text, size) ==
          Vector(static_cast<float>(18 * size), static_cast<float>(16 * size)));
    CHECK(renderer.draw_text(text, Vector(0.2f, 3.1f), {.color = 0x1234}, size));
    const Picture picture = picture_of(renderer);
    int wrong = 0, covered = 0;
    for (int y = 0; y < picture.height; y++)
      for (int x = 0; x < picture.width; x++) {
        const int column = (x - 10 + 100 * size * 6) / size - 600,
                  line = (y - 6 + 80 * size) / size - 80;
        bool on = false;
        if (column >= 0 && line >= 0 && line < 16 && column < 18) {
          const size_t start = line < 8 ? 0 : 3, end = line < 8 ? 2 : text.size(),
                       number = start + static_cast<size_t>(column / 6);
          if (number < end) {
            const int letter =
                text[number] >= ' ' ? text[number] - ' ' : 0; // (one that it has not)
            on = (render2d::detail::kSmallLetters[static_cast<size_t>(letter * 8 + line % 8)] >>
                      (7 - column % 6) &
                  1) != 0;
          }
        }
        wrong += picture.at(x, y) != (on ? 0x1234 : 0) ? 1 : 0;
        covered += on ? 1 : 0;
      }
    CHECK(wrong == 0);
    CHECK(covered > 40 * size * size);
  }
  // a font of its own: 3 pixels wide, from the last letter of ASCII to the first two beyond. What
  // is right of those 3 pixels does not count
  const std::vector<uint8_t> lines{0x00, 0x00, 0x40, 0x80, 0x5f, 0xff};
  const render2d::Font font{.lines = lines, .width = 3, .height = 2, .first = '\x7f'};
  renderer.begin();
  CHECK(renderer.draw_text("\x81\x80", Vector(1, 1), {}, 1, font));
  const Picture own = picture_of(renderer);
  const std::array<std::string, 2> expected{".#..#..", "####..."};
  for (int y = 0; y < 2; y++)
    for (int x = 0; x < 7; x++)
      CHECK((own.at(x + 1, y + 1) != 0) ==
            (expected[static_cast<size_t>(y)][static_cast<size_t>(x)] == '#'));
  // one that is longer than any picture
  Renderer endless({.width = 40, .height = 10, .strip_height = 10, .max_letters = 3000});
  endless.begin();
  CHECK(endless.draw_text(std::string(2999, '#'), Vector(-15000, 0), {}));
  const Picture ticker = picture_of(endless);
  CHECK(std::count(ticker.pixels.begin(), ticker.pixels.end(), 0) < 400);
  renderer.begin();
  CHECK_FALSE(renderer.draw_text("", {}, {}));
  CHECK_FALSE(renderer.draw_text("a", {}, {}, 0));
  CHECK_FALSE(renderer.draw_text("a", Vector(100, 0), {}));
  CHECK_FALSE(renderer.draw_text("a", Vector(0, -8), {}));
  CHECK(renderer.draw_text("a", Vector(-5, -7), {}));
}

namespace {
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
                                .opacity = random.one_in(2) ? 1 : random.from(0, 1)};
    const float size = random.from(0, 25), radius = random.one_in(2) ? 0 : random.from(0, 10);
    const Image image{.pixels = pixels.data(),
                      .width = 32,
                      .height = 32,
                      .transparent = random.one_in(2) ? std::optional(pixels[5]) : std::nullopt};
    switch (random.up_to(6)) {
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
} // namespace

TEST_CASE("the picture does not depend on the strips") {
  for (uint32_t seed = 0; seed < 4 * kTimes; seed++) {
    Scene scene(seed);
    scene.camera = {.at = Vector(80, 60),
                    .on = Vector(80, 60),
                    .zoom = seed % 2 == 0 ? 1 : scene.random.from(0.5f, 2),
                    .angle = seed % 3 == 0 ? 0 : scene.random.from(-1, 1)};
    Renderer whole({.width = 160, .height = 120, .strip_height = 120});
    scene.draw(whole);
    const Picture expected = picture_of(whole);
    for (const int height : {1, 7, 16, 119}) {
      Renderer renderer({.width = 160, .height = 120, .strip_height = height});
      scene.draw(renderer);
      CAPTURE(seed);
      CAPTURE(height);
      CHECK(picture_of(renderer) == expected);
    }
  }
}

TEST_CASE("strips that have not changed need not be rendered") {
  size_t rendered = 0, strips = 0;
  for (uint32_t seed = 0; seed < 4 * kTimes; seed++) {
    CAPTURE(seed);
    Scene scene(100 + seed);
    const Renderer::Config config{.width = 160, .height = 120, .strip_height = 10};
    Renderer renderer(config), other(config);
    Picture display(160, 120, 0xdead);
    for (int step = 0; step < 20; step++) {
      switch (scene.random.up_to(5)) {
      case 0:
        break; // nothing
      case 1:
        std::swap(scene.things[1], scene.things[2]); // the same in another order
        break;
      case 2:
        scene.things.erase(scene.things.begin() + scene.random.up_to(9));
        scene.things.push_back(scene.any());
        break;
      case 3:
        scene.camera.at = Vector(scene.random.from(-3, 3), 0);
        break;
      default:
        scene.things.back() = scene.any();
      }
      scene.draw(renderer);
      for (size_t strip = 0; strip < renderer.strips(); strip++) {
        strips++;
        if (!renderer.has_changed(strip))
          continue;
        rendered++;
        CHECK(renderer.render(strip, display.strip(renderer, strip)));
        CHECK_FALSE(renderer.has_changed(strip));
      }
      scene.draw(other);
      REQUIRE(display == picture_of(other));
    }
    scene.draw(renderer); // the same again
    for (size_t strip = 0; strip < renderer.strips(); strip++)
      CHECK_FALSE(renderer.has_changed(strip));
    renderer.forget();
    for (size_t strip = 0; strip < renderer.strips(); strip++)
      CHECK(renderer.has_changed(strip));
    CHECK_FALSE(renderer.has_changed(renderer.strips()));
  }
  MESSAGE(rendered << " of " << strips << " strips were rendered");
  CHECK(rendered < strips * 3 / 4);
}

TEST_CASE("each thing that is changed counts") {
  std::vector<uint16_t> pixels(64 * 64);
  const std::vector<uint8_t> tiles(16), others(16);
  const Image image{.pixels = pixels.data(), .width = 32, .height = 32, .stride = 64};
  const TileMap map{.tiles = tiles, .columns = 4, .rows = 4, .sheet = image};
  const std::vector<uint8_t> indices(64 * 64);
  const std::vector<uint16_t> colors(256, 0x1234), other_colors(256, 0x1235);
  const std::array<uint8_t, 3> some{255, 255, 255};
  const std::span<const uint8_t> opacity(some);
  const Image indexed{.width = 32,
                      .height = 32,
                      .stride = 64,
                      .indices = indices.data(),
                      .palette = {.colors = colors}};
  const Frame frame = frame_at(20, 20), turned = frame_at(20, 20, 0.5f);
  using collision::Ball2, collision::Box2;
  using Draw = std::function<void(Renderer &)>;
  const auto with = [](auto what, auto &&change) {
    change(what);
    return what;
  };
  const auto draw = [](auto what, const Frame &at, auto how) -> Draw {
    return [=](Renderer &renderer) { renderer.draw(what, at, how); };
  };
  const auto tile = [](const TileMap &what, const Vector &at, float opacity,
                       float scale = 1) -> Draw {
    return
        [=](Renderer &renderer) { renderer.draw(what, at, {.scale = scale, .opacity = opacity}); };
  };
  const auto text = [](const std::string &what, const Vector &at, const render2d::Paint &paint,
                       int size, const render2d::Font *font) -> Draw {
    return [=](Renderer &renderer) { renderer.draw_text(what, at, paint, size, *font); };
  };
  render2d::Font other_font = render2d::kSmallFont;
  other_font.first = '!';
  const render2d::Paint paint{.color = 0x1234, .opacity = 0.5f};
  const Box2<float> box{.half = Vector(5, 5), .radius = 2};
  const std::vector<std::vector<Draw>> alternatives{
      {draw(image, frame, render2d::Sprite{}), draw(image, frame_at(21, 20), render2d::Sprite{}),
       draw(image, frame_at(20, 21), render2d::Sprite{}), draw(image, turned, render2d::Sprite{}),
       draw(image, turned, render2d::Sprite{.flip_x = true}),
       draw(image, turned, render2d::Sprite{.scale = 1.1f}),
       draw(image, frame, render2d::Sprite{.flip_x = true}),
       draw(image, frame, render2d::Sprite{.flip_y = true}),
       draw(image, frame, render2d::Sprite{.opacity = 0.5f}),
       draw(with(image, [](auto &v) { v.pixels += 4; }), frame, render2d::Sprite{}),
       draw(with(image, [](auto &v) { v.width = 30; }), frame, render2d::Sprite{}),
       draw(with(image, [](auto &v) { v.height = 30; }), frame, render2d::Sprite{}),
       draw(with(image, [](auto &v) { v.stride = 63; }), frame, render2d::Sprite{}),
       draw(with(image, [](auto &v) { v.transparent = 0; }), frame, render2d::Sprite{}),
       draw(with(image, [](auto &v) { v.transparent = 1; }), frame, render2d::Sprite{})},
      {tile(map, {}, 1), tile(map, Vector(1, 0), 1), tile(map, Vector(0, 1), 1),
       tile(map, {}, 0.5f), tile(map, {}, 1, 1.5f),
       tile(with(map, [&](auto &v) { v.tiles = others; }), {}, 1),
       tile(with(map, [](auto &v) { v.columns = 2; }), {}, 1),
       tile(with(map, [](auto &v) { v.rows = 3; }), {}, 1),
       tile(with(map, [](auto &v) { v.tile_width = 8; }), {}, 1),
       tile(with(map, [](auto &v) { v.tile_height = 8; }), {}, 1),
       tile(with(map, [](auto &v) { v.empty = 0; }), {}, 1),
       tile(with(map, [](auto &v) { v.empty = 7; }), {}, 1),
       tile(with(map, [](auto &v) { v.repeat = true; }), {}, 1),
       tile(with(map, [](auto &v) { v.sheet.pixels += 4; }), {}, 1),
       tile(with(map, [](auto &v) { v.sheet.width = 40; }), {}, 1),
       tile(with(map, [](auto &v) { v.sheet.height = 40; }), {}, 1),
       tile(with(map, [](auto &v) { v.sheet.stride = 63; }), {}, 1),
       tile(with(map, [](auto &v) { v.sheet.transparent = 0; }), {}, 1)},
      {draw(indexed, frame, render2d::Sprite{}), draw(indexed, turned, render2d::Sprite{}),
       draw(with(indexed, [](auto &v) { v.indices++; }), frame, render2d::Sprite{}),
       draw(with(indexed, [](auto &v) { v.first++; }), frame, render2d::Sprite{}),
       draw(with(indexed, [](auto &v) { v.bits = 4; }), frame, render2d::Sprite{}),
       draw(with(indexed, [](auto &v) { v.width = 30; }), frame, render2d::Sprite{}),
       draw(with(indexed, [](auto &v) { v.stride = 63; }), frame, render2d::Sprite{}),
       draw(with(indexed, [&](auto &v) { v.palette.colors = other_colors; }), frame,
            render2d::Sprite{}),
       draw(with(indexed, [&](auto &v) { v.palette.opacity = opacity; }), frame,
            render2d::Sprite{}),
       draw(with(indexed, [&](auto &v) { v.palette.opacity = opacity.first(2); }), frame,
            render2d::Sprite{}),
       draw(image, frame, render2d::Sprite{})},
      {draw(box, frame, paint), draw(box, frame_at(20.1f, 20), paint), draw(box, turned, paint),
       draw(with(box, [](auto &v) { v.half = Vector(5, 5.1f); }), frame, paint),
       draw(with(box, [](auto &v) { v.center = Vector(0, 0.1f); }), frame, paint),
       draw(with(box, [](auto &v) { v.radius = 2.1f; }), frame, paint),
       draw(box, frame, render2d::Paint{.color = 0x1235, .opacity = 0.5f}),
       draw(box, frame, render2d::Paint{.color = 0x1234, .opacity = 0.6f}),
       draw(Ball2<float>{.radius = 2}, frame, paint)},
      {text("ab", Vector(10, 10), paint, 1, &render2d::kSmallFont),
       text("aB", Vector(10, 10), paint, 1, &render2d::kSmallFont),
       text("ab ", Vector(10, 10), paint, 1, &render2d::kSmallFont),
       text("ab", Vector(11, 10), paint, 1, &render2d::kSmallFont),
       text("ab", Vector(10, 11), paint, 1, &render2d::kSmallFont),
       text("ab", Vector(10, 10), {.color = 1, .opacity = 0.5f}, 1, &render2d::kSmallFont),
       text("ab", Vector(10, 10), {.color = 0x1234, .opacity = 0.7f}, 1, &render2d::kSmallFont),
       text("ab", Vector(10, 10), paint, 2, &render2d::kSmallFont),
       text("ab", Vector(10, 10), paint, 1, &other_font)}};
  Renderer renderer({.width = 40, .height = 40, .strip_height = 40});
  std::vector<uint16_t> buffer(renderer.strip_pixels());
  for (size_t kind = 0; kind < alternatives.size(); kind++) {
    const auto &draws = alternatives[kind];
    for (size_t a = 0; a < draws.size(); a++)
      for (size_t b = 0; b < draws.size(); b++) {
        CAPTURE(kind);
        CAPTURE(a);
        CAPTURE(b);
        renderer.begin();
        draws[a](renderer);
        CHECK(renderer.counts().drawn == 1);
        CHECK(renderer.render(0, buffer));
        renderer.begin();
        draws[b](renderer);
        CHECK(renderer.has_changed(0) == (a != b));
      }
  }
}

TEST_CASE("nothing beside an image is shown") {
  // Quarter turns, whole numbers and simple scales, where the middle of a pixel is right at the
  // edge of the image. What is beside it has a color of its own
  Random random(6);
  constexpr uint16_t kBeside = 0xf81f, kImage = 0x07e0;
  std::vector<uint16_t> pixels(40 * 40, kBeside);
  size_t seen = 0, wrong = 0;
  const std::vector<uint8_t> tiles(2, 0);
  for (int run = 0; run < 3000 * kTimes; run++) {
    const int width = 1 + random.up_to(30), height = 1 + random.up_to(30);
    std::fill(pixels.begin(), pixels.end(), kBeside);
    for (int y = 0; y < height; y++)
      std::fill_n(pixels.begin() + (y + 4) * 40 + 4, width, kImage);
    const Image image{
        .pixels = pixels.data() + 4 * 40 + 4, .width = width, .height = height, .stride = 40};
    Renderer renderer({.width = 48, .height = 48, .strip_height = 48});
    const std::array<float, 8> scales{0.5f, 2, 1, 1.0f / 3, 3, 0.25f, 1.5f, 0.1f};
    const float scale = scales[static_cast<size_t>(random.up_to(7))],
                angle = static_cast<float>(random.up_to(8)) *
                        (random.one_in(2) ? 1.5707963f : 0.78539816f),
                half = random.one_in(2) ? 0.5f : 0;
    renderer.begin();
    const Frame frame = frame_at(static_cast<float>(random.up_to(48)) + half,
                                 static_cast<float>(random.up_to(48)), angle);
    if (random.one_in(2)) {
      renderer.draw(image, frame, {.scale = scale, .flip_x = random.one_in(2)});
    } else {
      renderer.begin(
          {.at = frame.origin, .on = Vector(24, 24 + half), .zoom = scale, .angle = angle});
      renderer.draw({.tiles = tiles,
                     .columns = 2,
                     .rows = 1,
                     .sheet = image,
                     .tile_width = width,
                     .tile_height = height,
                     .repeat = random.one_in(2)},
                    frame.origin);
    }
    const Picture picture = picture_of(renderer);
    const auto beside = std::count(picture.pixels.begin(), picture.pixels.end(), kBeside);
    wrong += beside > 0 ? 1 : 0;
    seen += std::count(picture.pixels.begin(), picture.pixels.end(), kImage) > 0 ? 1 : 0;
  }
  CHECK(wrong == 0);
  CHECK(seen > static_cast<size_t>(1500 * kTimes));
}

TEST_CASE("a picture without a background is drawn over what is there") {
  Renderer renderer({.width = 40, .height = 20, .strip_height = 20, .background = std::nullopt});
  Picture picture(40, 20, 0x1111);
  renderer.begin();
  renderer.draw(collision::Box2<float>{.half = Vector(5, 5)}, frame_at(10, 10), {.color = 0x2222});
  CHECK(renderer.render(0, picture.pixels));
  CHECK(picture.at(10, 10) == 0x2222);
  CHECK(picture.at(5, 5) == 0x2222);
  CHECK(picture.at(4, 10) == 0x1111);
  CHECK(picture.at(15, 10) == 0x1111);
  CHECK(picture.at(39, 19) == 0x1111);
}

TEST_CASE("from the world to the picture and back") {
  Random random(7);
  Renderer renderer({.width = 40, .height = 20, .strip_height = 20});
  for (int run = 0; run < 100; run++) {
    const Camera camera{.at = Vector(random.from(-50, 50), random.from(-50, 50)),
                        .on = Vector(random.from(0, 40), random.from(0, 20)),
                        .zoom = random.from(0.2f, 5),
                        .angle = random.from(-4, 4)};
    renderer.begin(camera);
    const Vector place(random.from(-100, 100), random.from(-100, 100));
    const Vector seen = renderer.to_picture(place);
    const Point expected = to_picture(camera, {place.x(), place.y()});
    CHECK(std::hypot(seen.x() - expected.x, seen.y() - expected.y) < 0.01);
    CHECK((renderer.to_world(seen) - place).magnitude() < 0.01f);
  }
}

TEST_CASE("a tile map that is scaled is as large as with a camera") {
  std::vector<uint16_t> pixels(16 * 16);
  for (size_t i = 0; i < pixels.size(); i++)
    pixels[i] = static_cast<uint16_t>(i + 1);
  const std::vector<uint8_t> tiles(4);
  const TileMap map{.tiles = tiles,
                    .columns = 2,
                    .rows = 2,
                    .sheet = {.pixels = pixels.data(), .width = 16, .height = 16}};
  Renderer renderer({.width = 80, .height = 80, .strip_height = 80});
  renderer.begin({.zoom = 2});
  CHECK(renderer.draw(map, Vector(3, 2)));
  const Picture zoomed = picture_of(renderer);
  renderer.begin();
  CHECK(renderer.draw(map, Vector(6, 4), {.scale = 2}));
  CHECK(picture_of(renderer) == zoomed);
  CHECK_FALSE(renderer.draw(map, {}, {.scale = 0}));
  CHECK_FALSE(renderer.draw(map, {}, {.scale = NAN}));
}

TEST_CASE("another camera for a part of the picture") {
  Renderer renderer({.width = 40, .height = 20, .strip_height = 20});
  renderer.begin({.at = Vector(1000, 1000)});
  const collision::Box2<float> box{.half = Vector(2, 2)};
  CHECK_FALSE(renderer.draw(box, frame_at(10, 10), {}));
  CHECK(renderer.draw(box, frame_at(1010, 1010), {}));
  renderer.look({});
  CHECK(renderer.draw(box, frame_at(30, 10), {}));
  const Picture picture = picture_of(renderer);
  CHECK(picture.at(10, 10) == 0xffff);
  CHECK(picture.at(30, 10) == 0xffff);
  CHECK(picture.at(20, 10) == 0);
  CHECK(renderer.counts().things == 3);
  CHECK(renderer.counts().drawn == 2);
}

TEST_CASE("what there is no room for is left out") {
  const collision::Box2<float> box{.half = Vector(2, 2)};
  SUBCASE("things") {
    Renderer renderer({.width = 40, .height = 20, .strip_height = 20, .max_things = 2});
    renderer.begin();
    CHECK(renderer.draw(box, frame_at(5, 5), {}));
    CHECK_FALSE(renderer.draw(box, frame_at(500, 5), {})); // (not in view)
    CHECK(renderer.draw(box, frame_at(15, 5), {}));
    CHECK_FALSE(renderer.draw(box, frame_at(25, 5), {}));
    CHECK(renderer.counts().left_out == 1);
    const Picture picture = picture_of(renderer);
    CHECK(picture.at(15, 5) == 0xffff);
    CHECK(picture.at(25, 5) == 0);
  }
  SUBCASE("corners") {
    Renderer renderer({.width = 40, .height = 20, .strip_height = 20, .max_corners = 7});
    renderer.begin();
    CHECK(renderer.draw(box, frame_at(5, 5), {}));
    CHECK_FALSE(renderer.draw(box, frame_at(15, 5), {}));
    CHECK(renderer.draw(collision::Ball2<float>{.radius = 3}, frame_at(25, 5), {}));
    CHECK(renderer.counts().left_out == 1);
    const std::vector<Vector> many(17, Vector(1, 1));
    CHECK_FALSE(renderer.draw(collision::Hull2<float>{.points = many}, frame_at(5, 5), {}));
    CHECK(renderer.counts().left_out == 2);
    CHECK(picture_of(renderer).at(15, 5) == 0);
  }
  SUBCASE("letters") {
    Renderer renderer({.width = 40, .height = 20, .strip_height = 20, .max_letters = 3});
    renderer.begin();
    CHECK(renderer.draw_text("ab", {}, {}));
    CHECK_FALSE(renderer.draw_text("cd", {}, {}));
    CHECK(renderer.draw_text("e", {}, {}));
    CHECK(renderer.counts().left_out == 1);
    renderer.begin();
    CHECK(renderer.counts().left_out == 0);
    CHECK(renderer.draw_text("abc", {}, {}));
  }
}

TEST_CASE("sizes that make no sense") {
  std::vector<uint16_t> pixels(400);
  for (const auto &config : std::vector<Renderer::Config>{
           {.width = 0}, {.width = 2049}, {.height = -1}, {.height = 2049}, {.strip_height = 0}}) {
    Renderer renderer(config);
    CHECK_FALSE(renderer.is_valid());
    CHECK(renderer.strips() == 0);
    renderer.begin();
    CHECK_FALSE(renderer.draw(collision::Ball2<float>{.radius = 3}, frame_at(5, 5), {}));
    CHECK_FALSE(renderer.render(0, pixels));
    CHECK_FALSE(renderer.has_changed(0));
    renderer.forget();
  }
  Renderer renderer({.width = 20, .height = 25, .strip_height = 10});
  renderer.begin();
  CHECK(renderer.strips() == 3);
  CHECK(renderer.lines(2) == 5);
  CHECK(renderer.strip_pixels() == 200);
  CHECK_FALSE(renderer.render(3, pixels));
  CHECK_FALSE(renderer.render(0, std::span(pixels).first(199)));
  CHECK(renderer.has_changed(0));
  CHECK(renderer.render(2, std::span(pixels).first(100)));
  // parts of an image
  const Image image{.pixels = pixels.data(), .width = 20, .height = 10};
  CHECK(image.part(5, 5, 15, 5).is_valid());
  CHECK(image.part(5, 5, 15, 5).pixels == pixels.data() + 105);
  CHECK(image.part(5, 5, 10, 5).part(1, 1, 2, 2).pixels == pixels.data() + 126);
  CHECK_FALSE(image.part(5, 5, 16, 5).is_valid());
  CHECK_FALSE(image.part(5, 5, 15, 6).is_valid());
  CHECK_FALSE(image.part(-1, 0, 1, 1).is_valid());
  CHECK_FALSE(image.part(0, 0, 0, 1).is_valid());
  CHECK_FALSE(Image{.width = 64, .height = 64}.part(16, 0, 16, 16).is_valid());
  // indices, and as many colors as they can say
  const std::vector<uint8_t> indices(200);
  const Image indexed{
      .width = 20, .height = 10, .indices = indices.data(), .palette = {.colors = pixels}};
  const auto with = [&](int bits, size_t colors) {
    Image image = indexed;
    image.bits = bits;
    image.palette.colors = std::span(pixels).first(colors);
    return image;
  };
  CHECK(with(8, 256).is_valid());
  CHECK(with(8, 400).is_valid());
  CHECK_FALSE(with(8, 255).is_valid());
  CHECK_FALSE(renderer.draw(with(8, 255), frame_at(5, 5)));
  CHECK(with(4, 16).is_valid());
  CHECK_FALSE(with(4, 15).is_valid());
  for (const int bits : {-1, 0, 1, 2, 3, 5, 7, 9, 16, 32})
    CHECK_FALSE(with(bits, 400).is_valid());
  CHECK(indexed.part(5, 5, 15, 5).first == 105);
  CHECK(indexed.part(5, 5, 15, 5).indices == indices.data());
  CHECK(indexed.part(5, 5, 10, 5).part(1, 1, 2, 2).first == 126);
  CHECK_FALSE(indexed.part(5, 5, 16, 5).is_valid());
  Image both = indexed; // its own pixels count
  both.pixels = pixels.data();
  both.palette = {};
  CHECK(both.is_valid());
  std::fill(pixels.begin(), pixels.end(), uint16_t{0x1234});
  renderer.begin();
  CHECK(renderer.draw(both, frame_at(10, 5)));
  CHECK(picture_of(renderer).at(10, 5) == 0x1234);
}

TEST_CASE("odd numbers do no harm") {
  Random random(4);
  constexpr float kInfinity = std::numeric_limits<float>::infinity();
  const std::array<float, 22> odd{
      0,     1,    -1,   0.5f,  1e-3f,  1e-10f, 1e-38f, 1e-45f,  -1e-9f, 100,       32767,
      65536, 1e6f, 1e7f, -1e7f, 2.2e9f, 1e20f,  -3e38f, 3.4e38f, NAN,    kInfinity, -kInfinity};
  const auto any = [&] {
    return random.one_in(3) ? odd[static_cast<size_t>(random.up_to(21))] : random.from(-50, 80);
  };
  std::vector<uint16_t> pixels(16 * 16, 0x0f0f);
  const Image image{.pixels = pixels.data(), .width = 16, .height = 16};
  const std::vector<uint8_t> tiles{0, 0, 0, 0};
  size_t drawn = 0;
  for (int run = 0; run < 3000 * kTimes; run++) {
    Renderer renderer({.width = 1 + random.up_to(60),
                       .height = 1 + random.up_to(40),
                       .strip_height = 1 + random.up_to(20)});
    renderer.begin(random.one_in(2) ? Camera{}
                                    : Camera{.at = Vector(any(), any()),
                                             .on = Vector(any(), any()),
                                             .zoom = any(),
                                             .angle = any()});
    for (int i = 0; i < 6; i++) {
      const Frame frame =
          random.one_in(2) ? frame_at(any(), any(), random.from(-4, 4))
                           : Frame{.origin = Vector(any(), any()), .along = Vector(any(), any())};
      const render2d::Paint paint{.color = 0xffff, .opacity = random.one_in(2) ? 1 : any()};
      bool is = false;
      switch (random.up_to(6)) {
      case 0:
        is = renderer.draw(image, frame, {.scale = any(), .flip_x = random.one_in(2)});
        break;
      case 1:
        is = renderer.draw({.tiles = tiles,
                            .columns = 2,
                            .rows = 2,
                            .sheet = image,
                            .tile_width = 1 + random.up_to(15),
                            .tile_height = 1 + random.up_to(15),
                            .repeat = random.one_in(2)},
                           Vector(any(), any()));
        break;
      case 2:
        is = renderer.draw(collision::Ball2<float>{.center = Vector(any(), any()), .radius = any()},
                           frame, paint);
        break;
      case 3:
        is = renderer.draw(collision::Box2<float>{.half = Vector(any(), any()), .radius = any()},
                           frame, paint);
        break;
      case 4:
        is = renderer.draw_line(Vector(any(), any()), Vector(any(), any()), any(), paint);
        break;
      case 5:
        is = renderer.draw_text("ab\nc", Vector(any(), any()), paint, random.up_to(3000));
        break;
      default: {
        std::vector<Vector> points;
        for (int k = random.up_to(6); k > 0; k--)
          points.push_back(Vector(any(), any()));
        is =
            renderer.draw(collision::Hull2<float>{.points = points, .radius = any()}, frame, paint);
      }
      }
      drawn += is ? 1 : 0;
    }
    // (into memory of the right size, so that what is beside it shows)
    for (size_t strip = 0; strip < renderer.strips(); strip++) {
      std::vector<uint16_t> buffer(static_cast<size_t>(renderer.config().width) *
                                   static_cast<size_t>(renderer.lines(strip)));
      REQUIRE(renderer.render(strip, buffer));
    }
  }
  CHECK(drawn > static_cast<size_t>(1000 * kTimes));
}

TEST_CASE("two threads, each with other strips") {
#if defined(ESP_PLATFORM)
  auto thread_config = esp_pthread_get_default_config();
  thread_config.stack_size = 4096;
  REQUIRE(esp_pthread_set_cfg(&thread_config) == ESP_OK);
#endif
  Scene scene(5);
  Renderer one({.width = 160, .height = 120, .strip_height = 8}),
      two({.width = 160, .height = 120, .strip_height = 8});
  for (int step = 0; step < 5 * kTimes; step++) {
    scene.things.back() = scene.any();
    scene.draw(one);
    scene.draw(two);
    Picture picture(160, 120);
    std::atomic<size_t> next{0};
    const auto work = [&] {
      for (size_t strip; (strip = next++) < two.strips();)
        two.render(strip, picture.strip(two, strip));
    };
    std::thread other(work);
    work();
    other.join();
    REQUIRE(picture == picture_of(one));
  }
}
