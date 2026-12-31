// Tests of what Renderer has for widgets: rings and parts of them, outlines, polylines, gradients
// and clipping, and of the canvas that draws with it, against a Raster and what each pixel should
// be.
#include <doctest/doctest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <limits>
#include <numbers>
#include <string>
#include <vector>

#include "render2d_canvas.hpp"
#include "render2d_fixture.hpp"
#include "render2d_instruments.hpp"
#include "render2d_widgets.hpp"

using render2d::Arc;
using render2d::Paint;
using render2d::PixelPoint;
using render2d::Raster;
using render2d::Rect;
using render2d::RendererCanvas;
namespace widgets = render2d::widgets;
namespace instruments = render2d::instruments;

static_assert(render2d::Canvas<RendererCanvas>);

namespace {
constexpr float kNaN = std::numeric_limits<float>::quiet_NaN();
constexpr float kInfinity = std::numeric_limits<float>::infinity();

/// Draw one picture.
Picture draw(const Renderer::Config &config, const auto &scene) {
  Renderer renderer(config);
  renderer.begin();
  scene(renderer);
  CHECK(renderer.counts().left_out == 0);
  return picture_of(renderer);
}
/// How much of a pixel there should be if its middle is that far out of a shape.
double part(double out) { return std::clamp(0.5 - out, 0.0, 1.0); }

/// How far a picture is from what it should be at most, of 32.
int off(const Picture &picture, const auto &covered) {
  int most = 0;
  for (int y = 0; y < picture.height; y++)
    for (int x = std::min(y & 7, kEach - 1); x < picture.width; x += kEach) {
      const double expected = covered(x + 0.5, y + 0.5);
      most =
          std::max(most, std::abs(white(picture.at(x, y)) - static_cast<int>(expected * 32 + 0.5)));
    }
  return most;
}
} // namespace

TEST_CASE("an outline covers as much of each pixel as it should") {
  Random random(21);
  size_t seen = 0;
  for (int run = 0; run < 40 * kTimes; run++) {
    Renderer renderer({.width = 90, .height = 70, .strip_height = 1 + random.up_to(80)});
    const Camera camera{.at = Vector(random.from(-20, 20), random.from(-20, 20)),
                        .on = Vector(45, 35),
                        .zoom = random.one_in(3) ? 1 : random.from(0.3f, 4),
                        .angle = random.one_in(2) ? 0 : random.from(-4, 4)};
    const Frame frame = frame_at(camera.at.x() + random.from(-20, 20) / camera.zoom,
                                 camera.at.y() + random.from(-15, 15) / camera.zoom,
                                 random.one_in(2) ? 0 : random.from(-4, 4));
    renderer.begin(camera);
    const float size = random.from(3, 30) / camera.zoom;
    const float radius = random.one_in(3) ? 0 : random.from(0.6f, 12) / camera.zoom;
    std::vector<Vector> points;
    std::vector<Point> corners;
    // (the place in it that is furthest from its edge has to be in what the line leaves free)
    const auto outline = [&] {
      std::transform(points.begin(), points.end(), std::back_inserter(corners),
                     [&](const Vector &p) { return to_picture(camera, from_body(frame, p)); });
      const Outer outer(corners);
      double deep = 0;
      for (int y = -20; y < 90; y += kApart)
        for (int x = -30; x < 120; x += kApart)
          deep = std::max(deep, radius * camera.zoom - outer.distance({x + 0.5, y + 0.5}));
      const auto most = static_cast<float>(deep) - 0.5f;
      return most > 0 ? random.from(0, most) / camera.zoom : 0;
    };
    Paint paint{.color = 0xffff};
    switch (run % 4) {
    case 0:
      points = {Vector(random.from(-3, 3), 2)};
      paint.outline = outline();
      renderer.draw(collision::Ball2<float>{.center = points[0], .radius = radius}, frame, paint);
      break;
    case 1:
      points = {Vector(-size, random.from(-size, size)), Vector(size, 0)};
      paint.outline = outline();
      renderer.draw(
          collision::Capsule2<float>{.from = points[0], .to = points[1], .radius = radius}, frame,
          paint);
      break;
    case 2: {
      const Vector half(size, random.from(1, 20) / camera.zoom), center(1, -2);
      points = {center - half, center + Vector(half.x(), -half.y()), center + half,
                center + Vector(-half.x(), half.y())};
      paint.outline = outline();
      renderer.draw(collision::Box2<float>{.half = half, .center = center, .radius = radius}, frame,
                    paint);
      break;
    }
    default:
      for (int i = 3 + random.up_to(5); i > 0; i--)
        points.push_back(Vector(random.from(-size, size), random.from(-size, size)));
      paint.outline = outline();
      renderer.draw(collision::Hull2<float>{.points = points, .radius = radius}, frame, paint);
    }
    const Outer outer(corners);
    const Picture picture = picture_of(renderer);
    CAPTURE(run);
    CAPTURE(radius);
    CAPTURE(camera.zoom);
    CAPTURE(paint.outline);
    CHECK(off(picture, [&](double x, double y) {
            const double away = outer.distance({x, y}) - double{radius} * camera.zoom,
                         line = double{paint.outline} * camera.zoom;
            return part(away) - (line > 0 ? part(away + line) : 0);
          }) <= 2);
    seen += paint.outline > 0 ? 1 : 0;
  }
  CHECK(seen > static_cast<size_t>(25 * kTimes));
}

TEST_CASE("an outline that is wider than half of a shape fills it") {
  const std::vector<Vector> triangle{Vector(-9, 5), Vector(9, 5), Vector(0, -11)};
  const float in_triangle = 18 * 16 / (18 + 2 * std::hypot(9.0f, 16.0f));
  const std::vector<std::pair<float, std::function<void(Renderer &, const Paint &)>>> shapes{
      {7.3f,
       [](Renderer &renderer, const Paint &paint) {
         renderer.draw(collision::Ball2<float>{.radius = 7.3f}, frame_at(20, 20), paint);
       }},
      {3.2f,
       [](Renderer &renderer, const Paint &paint) {
         renderer.draw_line(Vector(9, 9), Vector(28, 31), 6.4f, paint);
       }},
      {5.5f,
       [](Renderer &renderer, const Paint &paint) {
         renderer.draw(collision::Box2<float>{.half = Vector(12, 3.5f), .radius = 2},
                       frame_at(20, 20, 0.4f), paint);
       }},
      {5.0f,
       [](Renderer &renderer, const Paint &paint) {
         renderer.draw(collision::Box2<float>{.half = Vector(12, 5)}, frame_at(20.5f, 20), paint);
       }},
      {in_triangle, [&](Renderer &renderer, const Paint &paint) {
         // (its middle is right on that of a pixel)
         renderer.draw(collision::Hull2<float>{.points = triangle},
                       frame_at(20.5f, 15.5f + in_triangle), paint);
       }}};
  const Renderer::Config config{.width = 40, .height = 40, .strip_height = 40};
  for (size_t i = 0; i < shapes.size(); i++) {
    const auto &[deep, shape] = shapes[i];
    CAPTURE(i);
    const Picture filled = draw(config, [&](Renderer &renderer) { shape(renderer, {}); });
    for (const float line : {deep + 0.01f, deep + 1, 1e6f, kInfinity})
      CHECK(draw(config, [&](Renderer &renderer) { shape(renderer, {.outline = line}); }) ==
            filled);
    // What there is in the middle goes on from there, and is not there at once
    int last = 0;
    for (const float line : {0.1f, 0.3f, 0.7f, 1.5f}) {
      const Picture picture =
          draw(config, [&](Renderer &renderer) { shape(renderer, {.outline = deep - line}); });
      int missing = 0;
      for (size_t k = 0; k < picture.pixels.size(); k++)
        missing = std::max(missing, white(filled.pixels[k]) - white(picture.pixels[k]));
      CHECK(missing >= last);
      CHECK(missing <= static_cast<int>(line * 64) + 2);
      last = missing;
    }
    CHECK(last > 28);
  }
}

TEST_CASE("an outline has no gap where a line of pixels goes right through a corner") {
  // The hole in it has its corners there, and one that is not found leaves all of the line filled
  struct Case {
    collision::Box2<float> box;
    Frame frame;
    float outline{0};
  };
  Random random(33);
  std::vector<Case> cases{{{.half = Vector(78, 24)}, frame_at(160, 30, 0.069820568f), 0.5f},
                          {{.half = Vector(4.96697521f, 4), .radius = 1},
                           frame_at(58, 8.81620693f, -0.785398185f),
                           1.5f},
                          {{.half = Vector(8101.00977f, 9.98268509f)},
                           frame_at(-2039.07104f, -7770.5f, -1.85287011f),
                           0.481523186f}};
  for (int i = 0; i < 100 * kTimes; i++) {
    // a corner of the hole right in the middle of a line, where nothing else of it is
    const float radius = random.one_in(2) ? 0 : random.from(0, 3), size = random.from(5, 90),
                angle = random.from(-0.2f, 0.2f);
    const Vector half(size, random.from(5, 24));
    const Vector corner = frame_at(0, 0, angle).turn_to_world(Vector(half.x(), -half.y()));
    cases.push_back(
        {{.half = half, .radius = radius},
         frame_at(160.3f, static_cast<float>(random.up_to(20)) + 0.5f - corner.y(), angle),
         radius + 0.5f - (random.one_in(2) ? 0 : random.from(0, 0.002f))});
  }
  for (size_t i = 0; i < cases.size(); i++) {
    const auto &[box, frame, outline] = cases[i];
    const Picture picture = draw(
        {.width = 320, .height = 60, .strip_height = 60},
        [&, &a = box, &b = frame, &c = outline](Renderer &r) { r.draw(a, b, {.outline = c}); });
    CAPTURE(i);
    CHECK(off(picture, [&, &a = box, &b = frame, &c = outline](double x, double y) {
            const double dx = x - b.origin.x(), dy = y - b.origin.y(),
                         u = std::abs(dx * b.along.x() + dy * b.along.y()) - a.half.x(),
                         v = std::abs(dy * b.along.x() - dx * b.along.y()) - a.half.y(),
                         out = std::hypot(std::max(u, 0.0), std::max(v, 0.0)) +
                               std::min(std::max(u, v), 0.0) - a.radius;
            return part(out) - part(out + c);
          }) <= 2);
  }
}

TEST_CASE("details of outlines that a random one hardly ever has") {
  const auto row = [](const auto &shape, const Frame &frame, float outline, int width, int y) {
    const Picture picture = draw({.width = width, .height = 300, .strip_height = 20},
                                 [&](Renderer &r) { r.draw(shape, frame, {.outline = outline}); });
    std::vector<int> found;
    for (int x = 0; x < width; x++)
      found.push_back(white(picture.at(x, y)));
    return found;
  };
  SUBCASE("a side that is nearly level, right on the middle of a line") {
    const collision::Box2<float> box{.half = Vector(3.5f, 32), .radius = 2.5f};
    const auto found = row(box, frame_at(22, 224, -3.48869435e-06f), 1.5f, 40, 256);
    const auto level = row(box, frame_at(22, 224.0001f), 1.5f, 40, 256);
    for (size_t x = 0; x < found.size(); x++)
      CHECK(std::abs(found[x] - level[x]) <= 1);
  }
  SUBCASE("two corners that are nearly the same, on both sides of the middle of a line") {
    const std::vector<Vector> points{Vector(5, -20), Vector(5, 30), Vector(40, 4.4998f),
                                     Vector(40, 4.5002f)},
        three{Vector(5, -20), Vector(5, 30), Vector(40, 4.5f)};
    CHECK(row(collision::Hull2<float>{.points = points}, {}, 0.5f, 60, 4) ==
          row(collision::Hull2<float>{.points = three}, {}, 0.5f, 60, 4));
  }
  SUBCASE("a line that is thinner than a pixel, and has an outline") {
    const collision::Capsule2<float> line{.from = Vector(5.00001431f, 13.4999971f),
                                          .to = Vector(50.9151764f, 15.4999886f),
                                          .radius = 0.3f};
    const auto found = row(line, {}, 0.12f, 60, 13);
    CHECK(found[6] > 9); // (it goes away from the middle of this line little by little)
    CHECK(found[15] < found[8]);
    CHECK(found[30] == 0);
  }
}

namespace {
/// How much of a pixel is in a ring, from many places in it.
double covered(const Arc &arc, double x, double y) {
  constexpr int kPlaces = 8;
  const double begin = double{arc.start} + std::min(arc.sweep, 0.0f),
               sweep = std::abs(double{arc.sweep}), end = begin + sweep;
  const Point from{std::cos(begin), std::sin(begin)}, to{std::cos(end), std::sin(end)};
  int count = 0;
  for (int i = 0; i < kPlaces; i++)
    for (int k = 0; k < kPlaces; k++) {
      const double dx = x - 0.5 + (i + 0.5) / kPlaces - arc.center.x(),
                   dy = y - 0.5 + (k + 0.5) / kPlaces - arc.center.y(), squared = dx * dx + dy * dy;
      if (squared > double{arc.outer} * arc.outer || squared < double{arc.inner} * arc.inner)
        continue;
      const bool after = from.x * dy - from.y * dx >= 0, before = dx * to.y - dy * to.x >= 0;
      if (sweep >= double{render2d::kTau} ||
          (sweep <= double{render2d::kTau} / 2 ? after && before : after || before))
        count++;
    }
  return static_cast<double>(count) / (kPlaces * kPlaces);
}
} // namespace

TEST_CASE("a ring, a disk and a part of them cover as much of each pixel as they should") {
  Random random(22);
  size_t seen = 0;
  int most_off = 0;
  for (int run = 0; run < 30 * kTimes; run++) {
    Arc arc{.center = Vector(random.from(-10, 74), random.from(-10, 54)),
            .outer = random.from(1.5f, 50),
            .start = random.from(-9, 9),
            .sweep = random.from(-6.4f, 6.4f)};
    switch (run % 6) {
    case 0: // all of it
      arc.sweep = random.one_in(2) ? 100 : -render2d::kTau;
      break;
    case 1: // along the axes and the diagonals
      arc.start = static_cast<float>(random.up_to(16) - 8) * render2d::kTau / 8;
      arc.sweep = static_cast<float>(random.up_to(14) - 7) * render2d::kTau / 8;
      arc.center = Vector(32.5f, 24.5f);
      break;
    case 2: // narrow, or nearly all of it
      arc.sweep = random.one_in(2) ? random.from(0, 0.1f) : render2d::kTau - random.from(0, 0.1f);
      break;
    default:
      break;
    }
    if (random.one_in(2))
      arc.inner = arc.outer - random.from(0.5f, 12);
    if (arc.inner < 1) // (a hole that is smaller than a pixel is shown a little too large)
      arc.inner = 0;
    Renderer renderer({.width = 64, .height = 48, .strip_height = 1 + random.up_to(48)});
    renderer.begin();
    const bool drawn = renderer.draw(arc, {}, {});
    const Picture picture = picture_of(renderer);
    CAPTURE(run);
    CAPTURE(arc.center.x());
    CAPTURE(arc.center.y());
    CAPTURE(arc.inner);
    CAPTURE(arc.outer);
    CAPTURE(arc.start);
    CAPTURE(arc.sweep);
    bool is_there = false;
    const int by = off(picture, [&](double x, double y) {
      const double expected = covered(arc, x, y);
      is_there = is_there || expected > 0.1;
      return expected;
    });
    // (a slanted edge covers up to a tenth more or less than its distance from the middle says)
    CHECK(by <= 5);
    CHECK((drawn || !is_there));
    most_off = std::max(most_off, by);
    seen += drawn ? 1 : 0;
  }
  MESSAGE(seen << " rings, at most " << most_off << " of 32 off");
  CHECK(seen > static_cast<size_t>(20 * kTimes));
}

TEST_CASE("the edge of what is round has all of a pixel, and none, where it should") {
  // So a panel and what is in it have one color up to their edges
  for (const float radius : {2.5f, 3.5f, 4.5f, 6.5f, 8.5f, 11.5f, 20.5f}) { // (round a pixel)
    const Picture picture = draw({.width = 50, .height = 50, .strip_height = 50}, [&](auto &r) {
      r.draw(collision::Ball2<float>{.radius = radius}, frame_at(25.5f, 25.5f), {});
    });
    int wrong = 0, most = 0;
    for (int y = 0; y < 50; y++)
      for (int x = 0; x < 50; x++) {
        const double out = std::hypot(x - 25, y - 25) - radius;
        const int there = white(picture.at(x, y));
        wrong += (out <= -0.5 && there != 32) || (out >= 0.5 && there != 0) ? 1 : 0;
        most = std::max(most, std::abs(there - static_cast<int>(part(out) * 32 + 0.5)));
      }
    CAPTURE(radius);
    CHECK(wrong == 0);
    CHECK(most <= 1);
  }
}

TEST_CASE("a ring goes with its body and with the camera") {
  Random random(23);
  for (int run = 0; run < 10 * kTimes; run++) {
    const Camera camera{.at = Vector(random.from(-20, 20), 5),
                        .on = Vector(40, 30),
                        .zoom = random.from(0.5f, 3),
                        .angle = random.from(-4, 4)};
    const float turned = random.from(-4, 4);
    const Frame frame = frame_at(camera.at.x(), camera.at.y() + 3, turned);
    const Arc arc{.center = Vector(4, -2),
                  .inner = random.one_in(3) ? 0 : 6 / camera.zoom,
                  .outer = 20 / camera.zoom,
                  .start = random.from(-4, 4),
                  .sweep = random.from(0.3f, 6)};
    Renderer renderer({.width = 80, .height = 60, .strip_height = 13});
    renderer.begin(camera);
    REQUIRE(renderer.draw(arc, frame, {}));
    const Point center = to_picture(camera, from_body(frame, arc.center));
    const Arc seen{.center = Vector(static_cast<float>(center.x), static_cast<float>(center.y)),
                   .inner = arc.inner * camera.zoom,
                   .outer = arc.outer * camera.zoom,
                   .start = arc.start + turned - camera.angle,
                   .sweep = arc.sweep};
    CAPTURE(run);
    CHECK(off(picture_of(renderer), [&](double x, double y) { return covered(seen, x, y); }) <= 5);
  }
}

TEST_CASE("parts of a ring that are next to each other are all of it") {
  const Renderer::Config config{.width = 64, .height = 64, .strip_height = 64};
  const Arc ring{.center = Vector(31.7f, 32.2f), .inner = 18, .outer = 27};
  const Picture whole = draw(config, [&](Renderer &renderer) { renderer.draw(ring, {}, {}); });
  for (const float sweep : {0.4f, 1.5f, 3.0f, 3.2f, 5.9f}) {
    const auto some = [&](float start, float how_far) {
      return draw(config, [&](Renderer &renderer) {
        Arc arc = ring;
        arc.start = start;
        arc.sweep = how_far;
        renderer.draw(arc, {}, {});
      });
    };
    const Picture one = some(0.7f, sweep), other = some(0.7f, sweep - render2d::kTau);
    CHECK(some(0.7f + sweep, render2d::kTau - sweep) == other);
    int most = 0;
    for (size_t i = 0; i < whole.pixels.size(); i++)
      most = std::max(
          most, std::abs(white(one.pixels[i]) + white(other.pixels[i]) - white(whole.pixels[i])));
    CAPTURE(sweep);
    CHECK(most <= 1);
  }
}

TEST_CASE("a polyline has as much of each pixel as the line that has most of it") {
  Random random(24);
  for (int run = 0; run < 12 * kTimes; run++) {
    const int width = random.one_in(4) ? kWide : 70;
    std::vector<Vector> points;
    std::vector<Point> corners;
    const int count = 2 + random.up_to(12);
    for (int i = 0; i < count; i++) {
      Vector next(random.from(-20, static_cast<float>(width) + 20), random.from(-10, 60));
      if (i > 0 && random.one_in(3)) { // the same again, or on the same line, or a very short one
        const Vector last = points.back();
        next = random.one_in(3)   ? last
               : random.one_in(2) ? Vector(next.x(), last.y())
                                  : last + Vector(random.from(-1, 1), random.from(-1, 1)) * 0.1f;
      }
      points.push_back(next);
      corners.push_back({next.x(), next.y()});
    }
    const float wide = random.one_in(2) ? 1 : random.from(0.2f, 14);
    Renderer renderer({.width = width, .height = 50, .strip_height = 1 + random.up_to(50)});
    renderer.begin();
    renderer.draw_polyline(points, wide, {});
    CHECK(renderer.counts().things == 1);
    CAPTURE(run);
    CAPTURE(wide);
    CHECK(off(picture_of(renderer), [&](double x, double y) {
            double nearest = std::numeric_limits<double>::max();
            for (size_t i = 0; i + 1 < corners.size(); i++)
              nearest = std::min(nearest, distance_to_line(corners[i], corners[i + 1], {x, y}));
            return part(nearest - 0.5 * double{wide});
          }) <= 1);
  }
}

TEST_CASE("a polyline is as a line, however long it is") {
  const Renderer::Config config{.width = 40, .height = 40, .strip_height = 40};
  for (const float size : {60.0f, 3000.0f, 20000.0f, 100000.0f, 900000.0f}) {
    CAPTURE(size);
    const Vector from(-size, 10.5f), to(0.7f * size, 10.5f);
    const Picture level = draw(config, [&](Renderer &renderer) {
      renderer.draw_polyline(std::array{from, to}, 1, {});
    });
    CHECK(level.at(0, 10) == 0xffff);
    CHECK(level.at(39, 10) == 0xffff);
    CHECK(level.at(20, 9) == 0);
    CHECK(level.at(20, 11) == 0);
    // and one that is slanted, as far as its place is known
    if (size > 30000)
      continue;
    const Vector way = Vector(0.8f, 0.6f) * size, middle(20, 20);
    const Picture lines = draw(config, [&](Renderer &renderer) {
      renderer.draw_polyline(std::array{middle - way, middle + way}, 3, {});
    });
    CHECK(off(lines, [](double x, double y) {
            return part(std::abs((y - 20) * 0.8 - (x - 20) * 0.6) - 1.5);
          }) <= 2);
  }
}

TEST_CASE("a polyline is one thing, and goes with its body and with the camera") {
  const std::vector<Vector> points{Vector(-10, 0), Vector(0, 8), Vector(10, 0), Vector(-10, 0)};
  const Frame frame = frame_at(20, 14, 0.5f);
  const Camera camera{.at = Vector(20, 14), .on = Vector(20, 20), .zoom = 1.5f, .angle = 0.2f};
  const Renderer::Config config{.width = 40, .height = 40, .strip_height = 16, .max_corners = 4};
  Renderer renderer(config);
  renderer.begin(camera);
  CHECK(renderer.draw_polyline(points, 2, {.color = 0xffff, .opacity = 0.5f}, frame));
  CHECK_FALSE(renderer.draw_polyline(points, 2, {}, frame)); // no room for its points
  CHECK(renderer.counts().left_out == 1);
  const Picture picture = picture_of(renderer);
  std::vector<Point> corners;
  std::transform(points.begin(), points.end(), std::back_inserter(corners),
                 [&](const Vector &p) { return to_picture(camera, from_body(frame, p)); });
  // (where two lines meet it is not less transparent)
  CHECK(off(picture, [&](double x, double y) {
          double nearest = std::numeric_limits<double>::max();
          for (size_t i = 0; i + 1 < corners.size(); i++)
            nearest = std::min(nearest, distance_to_line(corners[i], corners[i + 1], {x, y}));
          return 0.5 * part(nearest - 1.5);
        }) <= 1);
  // one point is a dot, and none is nothing
  renderer.begin();
  CHECK(renderer.draw_polyline(std::span(points).first(1), 4, {}, frame));
  CHECK_FALSE(renderer.draw_polyline({}, 4, {}, frame));
  Renderer other(config);
  other.begin();
  CHECK(other.draw(collision::Ball2<float>{.center = points[0], .radius = 2}, frame, {}));
  CHECK(picture_of(renderer) == picture_of(other));
}

TEST_CASE("a gradient has the colors of a raster, and boxes on whole pixels are quick") {
  Random random(25);
  const Renderer::Config config{.width = 50, .height = 40, .strip_height = 7, .max_corners = 0};
  for (int run = 0; run < 30 * kTimes; run++) {
    const Rect area{random.up_to(80) - 30, random.up_to(80) - 30, 1 + random.up_to(60),
                    1 + random.up_to(60)};
    const auto top = static_cast<uint16_t>(random.source()),
               bottom = random.one_in(3) ? top : static_cast<uint16_t>(random.source());
    Picture expected(50, 40);
    const Raster raster(Rect{0, 0, 50, 40}, [&](int x, int y, int count, uint16_t color) {
      std::fill_n(expected.pixels.begin() + y * 50 + x, count, color);
    });
    raster.gradient(area, top, bottom);
    CAPTURE(run);
    CHECK(draw(config, [&](Renderer &renderer) { renderer.draw_gradient(area, top, bottom); }) ==
          expected);
    // A box takes no corners when it has whole pixels only, also when it is turned by a quarter
    std::fill(expected.pixels.begin(), expected.pixels.end(), uint16_t{0});
    raster.fill(area, top);
    const Vector half =
        Vector(static_cast<float>(area.width), static_cast<float>(area.height)) * 0.5f;
    const Vector middle = Vector(static_cast<float>(area.x), static_cast<float>(area.y)) + half;
    const bool turned = random.one_in(2);
    const collision::Box2<float> box{.half = turned ? Vector(half.y(), half.x()) : half};
    CHECK(draw(config, [&](Renderer &renderer) {
            renderer.draw(box, render2d::frame_at(middle, turned ? render2d::kTau / 4 : 0),
                          {.color = top});
          }) == expected);
  }
  // What has the same outer edges as a box, but not all of its corners, is none
  const Vector a(5, 5), b(25, 5), c(25, 25), d(5, 25);
  for (const auto &[points, beside] : std::vector<std::pair<std::vector<Vector>, Point>>{
           {{a, Vector(5.005f, 5), c, d}, {20, 8}},
           {{a, b, c, Vector(10, 20)}, {6, 23}},
           {{a, b, c, Vector(5, 15)}, {7, 23}},
           {{a, b, c, Vector(15, 25)}, {7, 23}},
           {{a, Vector(15, 5), c, Vector(15, 25)}, {7, 23}},
           {{a, Vector(25, 15), c, Vector(5, 15)}, {7, 23}}}) {
    const Picture picture =
        draw({.width = 30, .height = 30, .strip_height = 30}, [&, &some = points](auto &renderer) {
          renderer.draw(collision::Hull2<float>{.points = some}, {}, {});
        });
    CHECK(picture.at(static_cast<int>(beside.x), static_cast<int>(beside.y)) == 0);
    CHECK(picture.at(15, 17) == 0xffff);
  }
  // One without any width is a line, and a pixel that it goes right through has half of it
  const Picture thin =
      draw({.width = 30, .height = 30, .strip_height = 30}, [&](Renderer &renderer) {
        renderer.draw(collision::Box2<float>{.half = Vector(0, 5)}, frame_at(15.5f, 15), {});
      });
  CHECK(thin.at(14, 15) == 0);
  CHECK(white(thin.at(15, 15)) == 16);
}

TEST_CASE("an upright box with round corners, and its outline, is what it is in the simplest way") {
  // Between its corners it is not worked out for each pixel if it has only whole ones
  Random random(32);
  int plain = 0;
  for (int run = 0; run < 60 * kTimes; run++) {
    const float shift = run % 4 == 0 ? 0.25f : 0;
    const Vector half(static_cast<float>(2 + random.up_to(40)) * 0.5f,
                      static_cast<float>(2 + random.up_to(40)) * 0.5f);
    const float radius =
        std::min({half.x(), half.y(),
                  random.one_in(2) ? static_cast<float>(random.up_to(12)) : random.from(0, 12)});
    const Vector middle = Vector(static_cast<float>(random.up_to(50)) + shift,
                                 static_cast<float>(random.up_to(40)) + shift) +
                          half;
    Paint paint{.opacity = random.one_in(2) ? 1 : 0.6f};
    if (random.one_in(2))
      paint.outline = random.one_in(2) ? static_cast<float>(random.up_to(8)) : random.from(0, 8);
    const bool turned = random.one_in(2);
    const Vector inner = half - Vector(radius, radius);
    const collision::Box2<float> box{.half = turned ? Vector(inner.y(), inner.x()) : inner,
                                     .radius = radius};
    Renderer renderer({.width = 60, .height = 50, .strip_height = 1 + random.up_to(50)});
    renderer.begin();
    const Rect clip =
        random.one_in(2) ? Rect{0, 0, 60, 50} : Rect{random.up_to(40), random.up_to(30), 20, 20};
    renderer.clip(clip);
    renderer.draw(box, render2d::frame_at(middle, turned ? render2d::kTau / 4 : 0), paint);
    const double deep = std::min(half.x(), half.y());
    CAPTURE(run);
    CAPTURE(radius);
    CAPTURE(paint.outline);
    const int by = off(picture_of(renderer), [&](double x, double y) {
      if (x < clip.x || x > clip.x + clip.width || y < clip.y || y > clip.y + clip.height)
        return 0.0;
      const double dx = std::abs(x - middle.x()) - inner.x(),
                   dy = std::abs(y - middle.y()) - inner.y();
      const double out = std::hypot(std::max(dx, 0.0), std::max(dy, 0.0)) +
                         std::min(std::max(dx, dy), 0.0) - radius;
      const double line = paint.outline;
      const double hole =
          line > 0 ? std::min(part(out + line), std::clamp(2 * (deep - line), 0.0, 1.0)) : 0;
      return paint.opacity * (part(out) - hole);
    });
    CHECK(by <= 1);
    plain += shift == 0 ? 1 : 0;
  }
  CHECK(plain > 40 * kTimes);
}

TEST_CASE("only what is in the clip rectangle is drawn, and as it is without one") {
  Random random(26);
  size_t other = 0, beside = 0, things = 0;
  for (uint32_t seed = 0; seed < 6 * kTimes; seed++) {
    CAPTURE(seed);
    Scene scene(300 + seed);
    if (seed % 2 == 0)
      scene.camera = {.at = Vector(80, 60),
                      .on = Vector(80, 60),
                      .zoom = random.from(0.5f, 2),
                      .angle = random.from(-1, 1)};
    const Rect area{random.up_to(200) - 40, random.up_to(160) - 40, random.up_to(150),
                    random.up_to(120)};
    Renderer renderer({.width = 160, .height = 120, .strip_height = 32});
    for (const auto &thing : scene.things) {
      renderer.begin(scene.camera);
      thing(renderer);
      if (renderer.counts().things == 0)
        continue; // (this one is only a clip rectangle itself)
      things++;
      const Picture whole = picture_of(renderer);
      renderer.begin(scene.camera);
      renderer.clip(area);
      thing(renderer);
      const Picture picture = picture_of(renderer);
      size_t differ = 0;
      for (int y = 0; y < 120; y++)
        for (int x = 0; x < 160; x++) {
          const bool is_in =
              x >= area.x && x < area.x + area.width && y >= area.y && y < area.y + area.height;
          beside += !is_in && picture.at(x, y) != 0 ? 1 : 0;
          differ += is_in && picture.at(x, y) != whole.at(x, y) ? 1 : 0;
        }
      // (between two pixels of an image that is turned it may be the other one)
      CHECK(differ <= 3);
      other += differ;
    }
  }
  CHECK(beside == 0);
  CHECK(other * 20 < things);
}

TEST_CASE("the clip rectangle ends with the picture") {
  constexpr int kMost = std::numeric_limits<int>::max(), kLeast = std::numeric_limits<int>::min();
  Renderer renderer({.width = 40, .height = 30, .strip_height = 30});
  const auto is = [&](const Rect &area) {
    const Rect &clip = renderer.clip();
    return clip.x == area.x && clip.y == area.y && clip.width == area.width &&
           clip.height == area.height;
  };
  const collision::Box2<float> box{.half = Vector(100, 100)};
  CHECK(is({0, 0, 40, 30}));
  renderer.clip({-5, 10, 20, 100});
  CHECK(is({0, 10, 15, 20}));
  renderer.look({}); // (whatever the camera)
  CHECK(is({0, 10, 15, 20}));
  renderer.clip({30, 0, 5, 5}); // (and not only what both have)
  CHECK(is({30, 0, 5, 5}));
  renderer.begin();
  CHECK(is({0, 0, 40, 30}));
  for (const Rect &nothing :
       {Rect{40, 0, 5, 5}, Rect{0, -5, 5, 5}, Rect{5, 5, 0, 5}, Rect{5, 5, 5, -1},
        Rect{kMost, kMost, kMost, kMost}, Rect{kLeast, kLeast, kLeast, kLeast},
        Rect{kLeast, 0, kMost, 5}, Rect{}}) {
    renderer.clip(nothing);
    CHECK((renderer.clip().width == 0 || renderer.clip().height == 0));
    CHECK_FALSE(renderer.draw(box, {}, {}));
    CHECK_FALSE(renderer.draw_gradient({0, 0, 40, 30}, 1, 2));
    CHECK_FALSE(renderer.draw_text("a", {}, {}));
  }
  renderer.clip({kLeast / 2, -1, kMost, kMost});
  CHECK(is({0, 0, 40, 30}));
}

TEST_CASE("what is new counts as a change, and only where it is") {
  Renderer renderer({.width = 40, .height = 40, .strip_height = 40});
  std::vector<uint16_t> buffer(renderer.strip_pixels());
  using Draw = std::function<void(Renderer &)>;
  const auto ring = [](const Arc &arc, uint16_t color = 1, float opacity = 1) -> Draw {
    return
        [=](Renderer &r) { r.draw(arc, frame_at(20, 20), {.color = color, .opacity = opacity}); };
  };
  const auto lines = [](std::vector<Vector> points, float width, Paint paint) -> Draw {
    return [=](Renderer &r) { r.draw_polyline(points, width, paint); };
  };
  const auto gradient = [](const Rect &area, uint16_t top, uint16_t bottom,
                           float opacity = 1) -> Draw {
    return [=](Renderer &r) { r.draw_gradient(area, top, bottom, opacity); };
  };
  const auto clipped = [](const Rect &area, float at) -> Draw {
    return [=](Renderer &r) {
      r.clip(area);
      r.draw(collision::Ball2<float>{.radius = 15}, frame_at(at, 20), {});
    };
  };
  const auto box = [](Paint paint, float radius = 0) -> Draw {
    return [=](Renderer &r) {
      r.draw(collision::Box2<float>{.half = Vector(8, 8), .radius = radius}, frame_at(20, 20),
             paint);
    };
  };
  const Vector a(5, 5), b(30, 9), c(12, 30);
  const std::vector<std::vector<Draw>> alternatives{
      {ring({.inner = 5, .outer = 9, .start = 1, .sweep = 2}),
       ring({.inner = 5.1f, .outer = 9, .start = 1, .sweep = 2}),
       ring({.inner = 5, .outer = 9.1f, .start = 1, .sweep = 2}),
       ring({.inner = 5 + 1.0f / 128, .outer = 9 + 1.0f / 128, .start = 1, .sweep = 2}),
       ring({.center = Vector(0, 0.01f), .inner = 5, .outer = 9, .start = 1, .sweep = 2}),
       ring({.inner = 5, .outer = 9, .start = 1.01f, .sweep = 2}),
       ring({.inner = 5, .outer = 9, .start = 1, .sweep = 2.01f}),
       ring({.inner = 5, .outer = 9, .start = 1, .sweep = 4}),
       ring({.inner = 0, .outer = 9, .start = 1, .sweep = 2}), ring({.inner = 5, .outer = 9}),
       ring({.center = Vector(0, 0.1f), .inner = 5, .outer = 9, .start = 1, .sweep = 2}),
       ring({.inner = 5, .outer = 9, .start = 1, .sweep = 2}, 2),
       ring({.inner = 5, .outer = 9, .start = 1, .sweep = 2}, 1, 0.5f)},
      {lines({a, b, c}, 2, {}), lines({a, c, b}, 2, {}), lines({a, b}, 2, {}),
       lines({a, b, c, c}, 2, {}), lines({a, b, c, a}, 2, {}), lines({a, b, c}, 2.01f, {}),
       lines({a, Vector(30, 9.5f), c}, 2, {}), lines({a, b, c}, 2, {.color = 1}),
       lines({a, b, c}, 2, {.opacity = 0.5f})},
      {gradient({5, 5, 20, 20}, 1, 2), gradient({6, 5, 20, 20}, 1, 2),
       gradient({5, 6, 20, 20}, 1, 2), gradient({5, 5, 21, 20}, 1, 2),
       gradient({5, 5, 20, 21}, 1, 2), gradient({5, 5, 20, 20}, 2, 1),
       gradient({5, 5, 20, 20}, 1, 3), gradient({5, 5, 20, 20}, 3, 2),
       gradient({5, 5, 20, 20}, 1, 1), gradient({5, 5, 20, 20}, 1, 2, 0.5f)},
      // (whose colors are others, though where it is in the picture is not)
      {gradient({5, -10, 20, 100}, 1, 0xffff), gradient({5, -9, 20, 100}, 1, 0xffff),
       gradient({5, -10, 20, 101}, 1, 0xffff)},
      {clipped({5, 5, 20, 20}, 20), clipped({6, 5, 20, 20}, 20), clipped({5, 6, 20, 20}, 20),
       clipped({5, 5, 21, 20}, 20), clipped({5, 5, 20, 21}, 20), clipped({5, 5, 20, 20}, 20.1f),
       clipped({0, 0, 40, 40}, 20)},
      {box({}), box({.outline = 2}), box({.outline = 2.1f}), box({}, 2), box({.outline = 2}, 2),
       box({.color = 1}), box({.opacity = 0.5f})}};
  for (size_t kind = 0; kind < alternatives.size(); kind++) {
    const auto &draws = alternatives[kind];
    for (size_t i = 0; i < draws.size(); i++)
      for (size_t k = 0; k < draws.size(); k++) {
        CAPTURE(kind);
        CAPTURE(i);
        CAPTURE(k);
        renderer.begin();
        draws[i](renderer);
        CHECK(renderer.counts().drawn == 1);
        CHECK(renderer.render(0, buffer));
        renderer.begin();
        draws[k](renderer);
        CHECK(renderer.has_changed(0) == (i != k));
      }
  }
}

TEST_CASE("the strips beside a part of a ring are as they were") {
  Random random(27);
  size_t changed = 0;
  for (int run = 0; run < 100 * kTimes; run++) {
    // What it takes of the picture is known to a pixel or two, if its middle is not too narrow
    const Arc arc{.center = Vector(random.from(42, 58), random.from(42, 58)),
                  .inner = random.one_in(2) ? 0 : random.from(5, 15),
                  .outer = random.from(16, 40),
                  .start = random.from(-7, 7),
                  .sweep = random.from(1, 5.2f) * (random.one_in(2) ? 1.0f : -1.0f)};
    Renderer renderer({.width = 100, .height = 100, .strip_height = 1});
    renderer.begin();
    picture_of(renderer);
    renderer.begin();
    if (!renderer.draw(arc, {}, {}))
      continue;
    int first = 100, last = -1, first_there = 100, last_there = -1;
    for (int y = 0; y < 100; y++) {
      if (renderer.has_changed(static_cast<size_t>(y))) {
        first = std::min(first, y);
        last = y;
        changed++;
      }
    }
    const Picture picture = picture_of(renderer);
    for (int y = 0; y < 100; y++)
      if (std::any_of(picture.pixels.begin() + y * 100, picture.pixels.begin() + (y + 1) * 100,
                      [](uint16_t pixel) { return pixel != 0; })) {
        first_there = std::min(first_there, y);
        last_there = y;
      }
    if (last_there < 0)
      continue; // (it may be too narrow to be seen)
    CAPTURE(run);
    CAPTURE(arc.center.x());
    CAPTURE(arc.center.y());
    CAPTURE(arc.inner);
    CAPTURE(arc.outer);
    CAPTURE(arc.start);
    CAPTURE(arc.sweep);
    CHECK(first <= first_there);
    CHECK(last >= last_there);
    CHECK(first >= first_there - 2);
    CHECK(last <= last_there + 2);
  }
  CHECK(changed > 1000);
}

TEST_CASE("what makes no sense is not drawn") {
  Renderer renderer({.width = 40, .height = 40, .strip_height = 40});
  renderer.begin();
  const Frame frame = frame_at(20, 20);
  for (const Arc &arc :
       {Arc{.inner = 5, .outer = 5}, Arc{.inner = 6, .outer = 5}, Arc{.outer = 0}, Arc{.outer = -1},
        Arc{.inner = kNaN, .outer = 5}, Arc{.outer = kNaN}, Arc{.outer = 5, .start = kNaN},
        Arc{.outer = 5, .start = kInfinity, .sweep = 1}, Arc{.outer = 5, .sweep = kNaN},
        Arc{.outer = 5, .sweep = kInfinity}, Arc{.outer = 5, .sweep = 0},
        Arc{.center = Vector(kNaN, 0), .outer = 5}, Arc{.outer = kInfinity}})
    CHECK_FALSE(renderer.draw(arc, frame, {}));
  for (const float outline : {-1.0f, kNaN})
    CHECK_FALSE(renderer.draw(collision::Ball2<float>{.radius = 5}, frame, {.outline = outline}));
  const std::array<Vector, 3> points{Vector(5, 5), Vector(20, 20), Vector(5, 30)};
  for (const float width : {-1.0f, kNaN, kInfinity})
    CHECK_FALSE(renderer.draw_polyline(points, width, {}));
  for (const float place : {kNaN, kInfinity, -kInfinity, 3e6f})
    CHECK_FALSE(renderer.draw_polyline(std::array{points[0], Vector(20, place), points[1]}, 1, {}));
  CHECK_FALSE(renderer.draw_gradient({5, 5, 0, 5}, 1, 2));
  CHECK_FALSE(renderer.draw_gradient({5, 5, 5, -5}, 1, 2));
  CHECK_FALSE(renderer.draw_gradient({5, 5, 5, 5}, 1, 2, 0));
  CHECK_FALSE(renderer.draw_gradient({5, 5, 5, 5}, 1, 2, kNaN));
  CHECK_FALSE(renderer.draw_gradient({40, 5, 5, 5}, 1, 2));
  CHECK_FALSE(renderer.draw_gradient({-2000000, 5, 2000010, 5}, 1, 2));
  // Radii that are the same only as large as they are in the picture
  renderer.look({.zoom = 1.1f});
  CHECK_FALSE(renderer.draw(Arc{.inner = 15.9187174f, .outer = 15.9187183f}, frame, {}));
  renderer.look({.zoom = 0});
  CHECK_FALSE(renderer.draw_gradient({5, 5, 5, 5}, 1, 2));
  CHECK_FALSE(renderer.draw(Arc{.outer = 5}, frame, {}));
  CHECK_FALSE(renderer.draw_polyline(points, 1, {}));
  CHECK(renderer.counts().drawn == 0);
  CHECK(renderer.counts().left_out == 0);
}

TEST_CASE("odd numbers do no harm to rings, polylines and gradients") {
  Random random(28);
  const std::array<float, 20> odd{0,      1,      -1,      0.5f,  1e-3f,     1e-10f,    1e-45f,
                                  -1e-9f, 100,    32767,   65536, 1e6f,      1e7f,      2.2e9f,
                                  1e20f,  -3e38f, 3.4e38f, kNaN,  kInfinity, -kInfinity};
  const auto any = [&] {
    return random.one_in(3) ? odd[static_cast<size_t>(random.up_to(19))] : random.from(-50, 80);
  };
  const auto whole = [&] {
    return random.one_in(8)   ? std::numeric_limits<int>::max()
           : random.one_in(8) ? std::numeric_limits<int>::min()
                              : random.up_to(120) - 40;
  };
  size_t drawn = 0;
  for (int run = 0; run < 1500 * kTimes; run++) {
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
      const Paint paint{.opacity = random.one_in(2) ? 1 : any(),
                        .outline = random.one_in(2) ? 0 : any()};
      bool is = false;
      std::vector<Vector> points;
      for (int k = random.up_to(6); k > 0; k--)
        points.push_back(Vector(any(), any()));
      switch (random.up_to(6)) {
      case 0:
        is = renderer.draw(Arc{.center = Vector(any(), any()),
                               .inner = any(),
                               .outer = any(),
                               .start = any(),
                               .sweep = any()},
                           frame, paint);
        break;
      case 1:
        is = renderer.draw_polyline(points, any(), paint, frame);
        break;
      case 2:
        is = renderer.draw_gradient({whole(), whole(), whole(), whole()}, 1, 0xffff, any());
        break;
      case 3:
        is = renderer.draw(collision::Ball2<float>{.center = Vector(any(), any()), .radius = any()},
                           frame, paint);
        break;
      case 4:
        is = renderer.draw(collision::Box2<float>{.half = Vector(any(), any()), .radius = any()},
                           frame, paint);
        break;
      case 5:
        is =
            renderer.draw(collision::Hull2<float>{.points = points, .radius = any()}, frame, paint);
        break;
      default:
        if (random.one_in(3))
          renderer.clip({whole(), whole(), whole(), whole()});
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
  CHECK(drawn > static_cast<size_t>(150 * kTimes));
}

namespace {
constexpr int kSize = 64; // of the pictures of both canvases, each way
const Renderer::Config kBoth{.width = kSize, .height = kSize, .strip_height = 16};

Picture on_raster(const auto &scene) {
  Picture picture(kSize, kSize);
  scene(Raster(Rect{0, 0, kSize, kSize}, [&](int x, int y, int count, uint16_t color) {
    std::fill_n(picture.pixels.begin() + y * kSize + x, count, color);
  }));
  return picture;
}
Picture on_renderer(const auto &scene) {
  return draw(kBoth, [&](Renderer &renderer) { scene(RendererCanvas(renderer)); });
}
} // namespace

TEST_CASE("what has no round or slanted edges is the same on both canvases") {
  Random random(29);
  for (int run = 0; run < 100 * kTimes; run++) {
    const int x = random.up_to(80) - 10, y = random.up_to(80) - 10, width = random.up_to(50) - 2,
              height = random.up_to(50) - 2, stroke = random.up_to(5), how = run % 7;
    const auto color = static_cast<uint16_t>(random.source() | 1),
               other = static_cast<uint16_t>(random.source());
    const Rect clip = random.one_in(2) ? Rect{-100, -100, 300, 300}
                                       : Rect{random.up_to(40), random.up_to(40), 30, 20};
    const auto scene = [&](const auto &whole) {
      const auto canvas = whole.clipped(clip);
      switch (how) {
      case 0:
        canvas.fill({x, y, width, height}, color);
        break;
      case 1:
        canvas.dot(x, y, color);
        break;
      case 2:
        CHECK(canvas.text(x, y, "a B\ncd", color, 1 + stroke));
        break;
      case 3:
        canvas.line(x + width, y, x, y, color);
        canvas.line(x, y, x, y + height, other);
        break;
      case 4: {
        const std::array<PixelPoint, 4> points{PixelPoint{x, y}, PixelPoint{x + width, y},
                                               PixelPoint{x + width, y + height}, PixelPoint{x, y}};
        canvas.polyline(std::span(points).first(3), color);
        break;
      }
      case 5:
        canvas.gradient({x, y, width, height}, color, other);
        break;
      default:
        canvas.rounded({x, y, width, height}, {}, color, stroke);
      }
      CHECK(canvas.visible({x, y, 1, 1}) == (x >= std::max(clip.x, 0) && y >= std::max(clip.y, 0) &&
                                             x < std::min(clip.x + clip.width, kSize) &&
                                             y < std::min(clip.y + clip.height, kSize)));
    };
    CAPTURE(run);
    CAPTURE(how);
    REQUIRE(on_renderer(scene) == on_raster(scene));
  }
}

TEST_CASE("what is round or slanted has the pixels of a raster, with smooth edges") {
  Random random(30);
  for (int run = 0; run < 100 * kTimes; run++) {
    const int x = random.up_to(80) - 10, y = random.up_to(80) - 10, how = run % 4;
    const int radius = random.up_to(30), thickness = 1 + random.up_to(12);
    const float start = random.from(-7, 7),
                sweep = random.from(1.6f, 4.6f) * (run % 8 < 4 ? 1.0f : -1.0f);
    const render2d::Radii corners{random.up_to(24) - 2, random.up_to(24) - 2, random.up_to(24) - 2,
                                  random.up_to(24) - 2};
    const Rect box{x, y, 1 + random.up_to(50), 1 + random.up_to(50)};
    const auto scene = [&](const auto &canvas) {
      switch (how) {
      case 0:
        canvas.arc(x, y, radius, start, 7, 0xffff, thickness);
        break;
      case 1:
        canvas.arc(x, y, radius, start, sweep, 0xffff, thickness);
        break;
      case 2:
        canvas.rounded(box, corners, 0xffff, 0);
        break;
      default:
        canvas.rounded(box, corners, 0xffff, thickness);
      }
    };
    const Picture hard = on_raster(scene), smooth = on_renderer(scene);
    int wrong = 0;
    for (size_t i = 0; i < hard.pixels.size(); i++) {
      // A pixel of a raster is there if its middle is: it is half there or more. In the corner
      // between a ray and a ring, or where a line is narrow, it is some less
      const int there = white(smooth.pixels[i]);
      wrong += hard.pixels[i] != 0 ? there < (how == 1 ? 7 : 14) : there > 18;
    }
    CAPTURE(run);
    CAPTURE(how);
    CHECK(wrong == 0);
  }
}

TEST_CASE("a slanted line goes through the pixels of that of a raster") {
  Random random(31);
  for (int run = 0; run < 50 * kTimes; run++) {
    std::vector<PixelPoint> points;
    for (int i = random.one_in(2) ? 2 : 80; i > 0; i--)
      points.push_back({random.up_to(100) - 20, random.up_to(100) - 20});
    if (points.size() > 2) // (some way to the right each time)
      for (size_t i = 0; i < points.size(); i++)
        points[i].x = static_cast<int>(i);
    const auto scene = [&](const auto &canvas) {
      if (points.size() == 2)
        canvas.line(points[0].x, points[0].y, points[1].x, points[1].y, 0xffff);
      else
        canvas.polyline(points, 0xffff);
    };
    const Picture hard = on_raster(scene), smooth = on_renderer(scene);
    int wrong = 0;
    for (size_t i = 0; i < hard.pixels.size(); i++)
      wrong += hard.pixels[i] != 0 && white(smooth.pixels[i]) < 15 ? 1 : 0;
    // and it is nowhere else
    for (int y = 1; y < kSize - 1; y++)
      for (int x = 1; x < kSize - 1; x++) {
        bool is_near = false;
        for (int k = 0; k < 9; k++)
          is_near = is_near || hard.at(x + k % 3 - 1, y + k / 3 - 1) != 0;
        wrong += smooth.at(x, y) != 0 && !is_near ? 1 : 0;
      }
    CAPTURE(run);
    CHECK(wrong == 0);
  }
  // One that is nearly along the pixels, and not all of the two lines that it is in
  const Picture flat = on_renderer([](const auto &canvas) { canvas.line(10, 10, 30, 11, 0xffff); });
  CHECK(flat.at(10, 10) == 0xffff);
  CHECK(flat.at(30, 11) == 0xffff);
  CHECK(flat.at(10, 11) == 0);
  CHECK(flat.at(30, 10) == 0);
}

namespace {
/// Some of all widgets and instruments, in a picture of 64 x 64.
void dashboard(const render2d::Canvas auto &canvas, float level) {
  constexpr widgets::Theme theme{};
  constexpr std::array<float, 40> trace{.1f, .5f, .9f, .4f, .2f, kNaN, .6f, .7f, .2f};
  constexpr std::array<uint16_t, 4> cells{1, 2, 3, 4};
  widgets::Panel{.bounds = {1, 1, 62, 62}, .radius = 5}.draw(canvas, theme.grid);
  widgets::Ring{.center = {16, 16}, .radius = 9, .width = 3}.draw(canvas, level, theme);
  widgets::Label{.at = {16, 12}, .align = widgets::Align::Center}.readout(canvas, 7);
  widgets::Segments{.bounds = {34, 4, 26, 5}, .count = 5}.draw(canvas, 0.5f, theme);
  widgets::sparkline(canvas, {4, 34, 40, 10}, trace, theme.accent);
  widgets::indicator(canvas, {50, 34, 8, 8}, true, theme);
  instruments::Radar{.center = {46, 21}, .radius = 9, .rings = 2}.draw(canvas, 1, theme);
  instruments::Horizon{.bounds = {4, 46, 20, 14}}.draw(canvas, 0.2f, 0.3f, theme);
  instruments::Compass{.center = {33, 53}, .radius = 7}.draw(canvas, 0.4f, theme);
  instruments::Heatmap{.bounds = {44, 46, 8, 14}, .columns = 2, .rows = 2}.draw(canvas, cells);
  instruments::spectrum(canvas, {53, 46, 8, 14}, trace, theme);
  instruments::Target{.center = {16, 16}, .radius = 14, .arm = 3, .width = 1}.draw(canvas,
                                                                                   theme.highlight);
}
} // namespace

TEST_CASE("widgets and instruments draw on both canvases") {
  const auto scene = [](const auto &canvas) { dashboard(canvas, 0.6f); };
  const Picture hard = on_raster(scene), smooth = on_renderer(scene);
  // Most pixels are not on an edge that is round or slanted, and have just the same color
  int same = 0;
  for (size_t i = 0; i < hard.pixels.size(); i++)
    same += hard.pixels[i] == smooth.pixels[i] ? 1 : 0;
  CHECK(same > kSize * kSize * 3 / 4);
  CHECK(smooth.at(1, 30) == widgets::Theme{}.grid);
  CHECK(smooth.at(55, 38) == widgets::Theme{}.highlight);
}

TEST_CASE("only the strips of a widget that has changed are made again") {
  Renderer renderer({.width = kSize, .height = kSize, .strip_height = 4});
  const auto draw_at = [&](float level) {
    renderer.begin();
    dashboard(RendererCanvas(renderer), level);
    CHECK(renderer.counts().left_out == 0);
  };
  draw_at(0.6f);
  picture_of(renderer);
  draw_at(0.6f);
  for (size_t strip = 0; strip < renderer.strips(); strip++)
    CHECK_FALSE(renderer.has_changed(strip));
  // The ring is from line 4 to 28, and what is at its top and right half was there before
  draw_at(0.62f);
  size_t changed = 0;
  for (size_t strip = 0; strip < renderer.strips(); strip++) {
    if (!renderer.has_changed(strip))
      continue;
    changed++;
    CHECK(renderer.first_line(strip) >= 4);
    CHECK(renderer.first_line(strip) < 28);
  }
  CHECK(changed > 0);
  // and those that have are enough
  Picture picture(kSize, kSize);
  draw_at(0.6f);
  picture = picture_of(renderer);
  draw_at(0.1f);
  for (size_t strip = 0; strip < renderer.strips(); strip++)
    if (renderer.has_changed(strip))
      CHECK(renderer.render(strip, picture.strip(renderer, strip)));
  renderer.forget();
  CHECK(picture == picture_of(renderer));
}

TEST_CASE("a canvas leaves the renderer as it was, and keeps to what it was made for") {
  Renderer renderer(kBoth);
  renderer.begin();
  renderer.clip({10, 10, 40, 40});
  const RendererCanvas canvas(renderer, 0.5f);
  canvas.clipped({0, 0, 20, 20}).fill({0, 0, 64, 64}, 0xffff);
  CHECK(renderer.clip().x == 10);
  CHECK(renderer.clip().width == 40);
  renderer.clip({0, 0, 64, 64}); // (it does not go with that)
  canvas.fill({45, 45, 64, 64}, 0xffff);
  canvas.gradient({30, 30, 1, 1}, 0xffff, 0);
  renderer.draw(collision::Box2<float>{.half = Vector(2, 2)}, frame_at(60, 60), {});
  const Picture picture = picture_of(renderer);
  CHECK(white(picture.at(10, 10)) == 16);
  CHECK(white(picture.at(19, 19)) == 16);
  CHECK(picture.at(20, 19) == 0);
  CHECK(picture.at(9, 10) == 0);
  CHECK(white(picture.at(49, 49)) == 16);
  CHECK(white(picture.at(30, 30)) == 16);
  CHECK(picture.at(50, 49) == 0);
  CHECK(picture.at(60, 60) == 0xffff);
}

TEST_CASE("a canvas draws in the world") {
  // A ring that goes with something that is seen from a camera: twice as large, and to the right
  Renderer renderer(kBoth);
  renderer.begin({.at = Vector(100, 100), .on = Vector(32, 32), .zoom = 2});
  const RendererCanvas canvas(renderer);
  CHECK(canvas.visible({90, 90, 5, 5}));
  CHECK_FALSE(canvas.visible({0, 0, 50, 50}));
  canvas.clipped({100, 84, 16, 32}).arc(99, 99, 8, 0, 7, 0xffff, 3); // around (99.5, 99.5)
  const Picture picture = picture_of(renderer);
  CHECK(off(picture, [](double x, double y) {
          const double away = std::hypot(x - 31, y - 31);
          return x > 32 ? part(away - 21) - part(away - 15) : 0;
        }) <= 1);
}

TEST_CASE("corners that are not the same, with a camera") {
  const Rect area{10, 20, 40, 24};
  const auto seen = [&](float angle, float zoom, const auto &scene) {
    Renderer renderer(kBoth);
    renderer.begin({.at = Vector(30, 32), .on = Vector(32, 32), .zoom = zoom, .angle = angle});
    scene(RendererCanvas(renderer, 0.5f));
    return picture_of(renderer);
  };
  const auto draw_it = [&](const render2d::Radii &corners) {
    return [&, corners](const RendererCanvas &canvas) { canvas.rounded(area, corners, 0xffff); };
  };
  for (const float zoom : {1.0f, 1.5f}) {
    // Upright, each has its own corners, and nothing is drawn twice
    for (const float angle : {0.0f, render2d::kTau / 4, render2d::kTau / 2}) {
      const Picture picture = seen(angle, zoom, draw_it({12, 0, 6, 0}));
      const Picture round = seen(angle, zoom, draw_it({12, 12, 12, 12})),
                    sharp = seen(angle, zoom, draw_it({}));
      CAPTURE(angle);
      int most = 0, less = 0, more = 0;
      for (size_t i = 0; i < picture.pixels.size(); i++) {
        most = std::max(most, white(picture.pixels[i]));
        less += picture.pixels[i] != sharp.pixels[i] ? 1 : 0;
        more += picture.pixels[i] != round.pixels[i] ? 1 : 0;
      }
      CHECK(most == 16);
      CHECK(less > 0);
      CHECK(more > less);
    }
    // also between two pixels, where its rim has a part of some beyond it
    for (const float angle : {0.0f, render2d::kTau / 4, render2d::kTau / 2}) {
      const Camera camera{
          .at = Vector(31, 32), .on = Vector(32.5f, 32.5f), .zoom = zoom, .angle = angle};
      const auto shifted = [&](const render2d::Radii &corners) {
        Renderer renderer(kBoth);
        renderer.begin(camera);
        RendererCanvas(renderer, 0.5f).rounded({11, 21, 41, 23}, corners, 0xffff, 2);
        return picture_of(renderer);
      };
      const Picture same = shifted({7, 7, 7, 7}), other = shifted({7, 7, 7, 6});
      const Point corner = to_picture(camera, {11, 44});
      int differ = 0, elsewhere = 0;
      for (int y = 0; y < kSize; y++)
        for (int x = 0; x < kSize; x++)
          if (std::abs(white(same.at(x, y)) - white(other.at(x, y))) > 1) {
            differ++;
            elsewhere += std::hypot(x + 0.5 - corner.x, y + 0.5 - corner.y) > 9 * zoom ? 1 : 0;
          }
      CAPTURE(angle);
      CHECK(differ > 0);
      CHECK(elsewhere == 0);
    }
    // and turned all of them are as the smallest one
    CHECK(seen(0.3f, zoom, draw_it({12, 5, 6, 8})) == seen(0.3f, zoom, draw_it({5, 5, 5, 5})));
  }
}

TEST_CASE("a label is centered on its place, or ends there, whatever the camera" *
          doctest::test_suite("render2d")) {
  constexpr int kWidth = 96, kHeight = 64;
  Renderer renderer({.width = kWidth, .height = kHeight, .strip_height = kHeight});
  std::vector<uint16_t> picture(kWidth * kHeight);
  for (const float zoom : {0.5f, 1.0f, 1.7f, 3.0f}) {
    for (const float angle : {0.0f, 0.3f, render2d::kTau / 4, -2.0f}) {
      for (const auto align :
           {widgets::Align::Left, widgets::Align::Center, widgets::Align::Right}) {
        CAPTURE(zoom);
        CAPTURE(angle);
        CAPTURE(static_cast<int>(align));
        renderer.begin(
            {.at = Vector(100, 100), .on = Vector(48.2f, 31.9f), .zoom = zoom, .angle = angle});
        const widgets::Label label{.at = {100, 100}, .align = align, .scale = 2};
        REQUIRE(label.draw(RendererCanvas(renderer), "HH", 0xffff)); // 24 wide, 22 of them seen
        REQUIRE(renderer.render(0, picture));
        int left = kWidth, right = -1, top = kHeight;
        for (int i = 0; i < kWidth * kHeight; i++) {
          if (picture[static_cast<size_t>(i)] != 0) {
            left = std::min(left, i % kWidth);
            right = std::max(right, i % kWidth);
            top = std::min(top, i / kWidth);
          }
        }
        const int begin = 48 - (align == widgets::Align::Left     ? 0
                                : align == widgets::Align::Center ? 12
                                                                  : 24);
        CHECK(left - begin <= 2); // (a letter may have empty columns, and an empty line above)
        CHECK(left >= begin);
        CHECK(right > begin + 16);
        CHECK(right < begin + 24);
        CHECK(top >= 32);
        CHECK(top <= 34);
      }
    }
  }
}

TEST_CASE("a point too many along a side changes nothing in an outline" *
          doctest::test_suite("render2d")) {
  // (so close to a corner that it is hardly known which way it is from one to the other)
  const std::array<Vector, 5> points{Vector(-100, -40), Vector(-99.9985f, -40.000015f),
                                     Vector(100, -40), Vector(100, 40), Vector(-100, 40)};
  const std::array<Vector, 4> without{points[0], points[2], points[3], points[4]};
  const auto frame = render2d::frame_at(Vector(160, 120), 2.37539315f);
  const Paint paint{.color = 0xffff, .outline = 3};
  Renderer one({.strip_height = 8}), other({.strip_height = 8});
  one.begin();
  other.begin();
  CHECK(one.draw(collision::HullView2<float>{points}, frame, paint));
  CHECK(other.draw(collision::HullView2<float>{without}, frame, paint));
  // (strip by strip, as a microcontroller has no room for two pictures)
  std::vector<uint16_t> pixels(one.strip_pixels()), others(other.strip_pixels());
  int most = 0;
  for (size_t strip = 0; strip < one.strips(); strip++) {
    REQUIRE(one.render(strip, pixels));
    REQUIRE(other.render(strip, others));
    for (size_t i = 0; i < pixels.size(); i++)
      most = std::max(most, std::abs((pixels[i] & 31) - (others[i] & 31)));
  }
  CHECK(most <= 1);
}

TEST_CASE("a polyline with very many lines through a row of pixels has all of them" *
          doctest::test_suite("render2d")) {
  // Up and down, so that each row has a part of each line, in a picture that is wider than what is
  // worked out at once
  constexpr int kWidth = 300, kHeight = 24, kLines = 8;
  std::vector<Vector> points;
  for (int i = 0; i < 115; i++)
    points.emplace_back(290.3f - 2.5f * static_cast<float>(i), i % 2 == 0 ? 3.2f : 20.7f);
  Renderer renderer(
      {.width = kWidth, .height = kHeight, .strip_height = kLines, .max_corners = points.size()});
  renderer.begin();
  CHECK(renderer.draw_polyline(points, 1.2f, {.color = 0xffff}));
  std::vector<uint16_t> pixels(renderer.strip_pixels());
  int most = 0;
  for (int y = 0; y < kHeight; y++) {
    if (y % kLines == 0)
      REQUIRE(renderer.render(static_cast<size_t>(y / kLines), pixels));
    for (int x = 0; x < kWidth; x++) {
      const Vector place(static_cast<float>(x) + 0.5f, static_cast<float>(y) + 0.5f);
      float nearest = 1e9f;
      for (size_t i = 0; i + 1 < points.size(); i++) {
        const Vector way = points[i + 1] - points[i], from = place - points[i];
        const float along = std::clamp(from.dot(way) / way.magnitude_squared(), 0.0f, 1.0f);
        nearest = std::min(nearest, (from - way * along).magnitude());
      }
      const auto part = static_cast<int>(std::clamp(0.5f + 0.6f - nearest, 0.0f, 1.0f) * 31 + 0.5f);
      most = std::max(most,
                      std::abs((pixels[static_cast<size_t>(y % kLines * kWidth + x)] & 31) - part));
    }
  }
  CHECK(most <= 1);
}

TEST_CASE("a polyline is the same however many lines a strip has" *
          doctest::test_suite("render2d")) {
  // Level ones that reach just as far as the middle of a row, or not quite
  constexpr int kWidth = 40, kHeight = 16;
  std::vector<uint16_t> whole(kWidth * kHeight), part(kWidth);
  Renderer high({.width = kWidth, .height = kHeight, .strip_height = kHeight}),
      low({.width = kWidth, .height = kHeight, .strip_height = 1});
  bool is_same = true;
  for (const float width : {0.3f, 1.0f, 1.4f, 2.7f}) {
    const float reach = 0.5f * width + 0.5f - 0.5f / 32;
    for (int row = 3; row < 11; row++) {
      for (int way = -1; way < 2; way += 2) {
        float level = static_cast<float>(row) + 0.5f + static_cast<float>(way) * reach;
        for (int step = 0; step < 4; step++)
          level = std::nextafter(level, 0.0f);
        for (int step = 0; step < 8; step++, level = std::nextafter(level, 99.0f)) {
          const std::array<Vector, 3> points{Vector(10, level), Vector(30, level),
                                             Vector(20, level + static_cast<float>(way) * 3)};
          for (Renderer *renderer : {&high, &low}) {
            renderer->begin();
            CHECK(renderer->draw_polyline(points, width, {.color = 0xffff}));
          }
          REQUIRE(high.render(0, whole));
          for (int y = 0; y < kHeight; y++) {
            REQUIRE(low.render(static_cast<size_t>(y), part));
            is_same &= std::equal(part.begin(), part.end(), whole.begin() + y * kWidth);
          }
        }
      }
    }
  }
  CHECK(is_same);
}

TEST_CASE("the outline of a speck is still a ring" * doctest::test_suite("render2d")) {
  // (none of its sides is longer than a tenth of a pixel, and some go nearly the same way)
  const std::array<Vector, 4> points{
      Vector(0.0126927029f, -0.00152720802f), Vector(-0.00933308341f, -0.0295305904f),
      Vector(0.0333452225f, -0.00562104583f), Vector(0.0177847482f, -0.0151854334f)};
  Renderer renderer({.width = 120, .height = 32, .strip_height = 32});
  renderer.begin();
  CHECK(renderer.draw(collision::HullView2<float>{points, 0.31466341f},
                      render2d::frame_at(Vector(102, 16), 0.785398185f),
                      {.color = 0xffff, .outline = 0.114222825f}));
  const auto picture = picture_of(renderer);
  for (const auto &[x, y] : {std::pair{101, 15}, {102, 15}, {101, 16}, {102, 16}})
    CHECK((picture.at(x, y) & 31) == doctest::Approx(3.5).epsilon(0.4));
}

TEST_CASE("a side that is not quite level does not reach beyond its ends" *
          doctest::test_suite("render2d")) {
  Renderer renderer({.width = 320, .height = 240, .strip_height = 8});
  const auto half_turn = std::numbers::pi_v<float>;
  renderer.begin({.at = Vector(0, 6.9f), .on = Vector(160, 120), .angle = half_turn});
  CHECK(renderer.draw(collision::Box2<float>{.half = Vector(3.5f, 10), .radius = 14},
                      render2d::frame_at(Vector(39, 15.9f), half_turn), {.color = 0xffff}));
  std::vector<uint16_t> pixels(renderer.strip_pixels());
  REQUIRE(renderer.render(134 / 8, pixels));
  // Beside that side, where a corner begins to go round: a tenth of the pixel is there
  CHECK((pixels[134 % 8 * 320 + 112] & 31) == doctest::Approx(3.2).epsilon(0.4));
}

TEST_CASE("what makes no sense is not drawn, and does no harm" * doctest::test_suite("render2d")) {
  Renderer renderer({.width = 40, .height = 40, .strip_height = 40});
  renderer.begin();
  // (a frame whose direction is not of length 1)
  CHECK_FALSE(renderer.draw(Arc{.inner = 9, .outer = 10, .start = 3.1415925f, .sweep = 5e-7f},
                            {.origin = Vector(20, 20), .along = Vector(1e10f, 0)},
                            {.color = 0xffff}));
  Renderer none({.width = -5, .height = 10});
  none.clip({0, 0, 10, 10});
  CHECK(none.clip().width == 0);
  CHECK(none.clip().height == 0);
}

TEST_CASE("an upright box is the same as its corners, whatever the camera" *
          doctest::test_suite("render2d")) {
  Renderer renderer({.width = 64, .height = 48, .strip_height = 48});
  std::vector<uint16_t> picture(64 * 48), other(64 * 48);
  const std::array<render2d::Camera, 6> cameras{
      {{},
       {.at = Vector(3, 5)},
       {.at = Vector(32, 24), .on = Vector(32, 24), .zoom = 2},
       {.at = Vector(32, 24), .on = Vector(32, 24), .angle = render2d::kTau / 4},
       {.at = Vector(32, 24), .on = Vector(32, 24), .angle = render2d::kTau / 2},
       {.at = Vector(0.25f, 0.5f)}}};
  for (const auto &camera : cameras) {
    CAPTURE(&camera - cameras.data());
    for (const auto &center : {Vector(0, 0), Vector(4, -3), Vector(0.5f, 2)}) {
      const collision::Box2<float> box{.half = Vector(7, 3), .center = center};
      const std::array<Vector, 4> corners{center + Vector(-7, -3), center + Vector(7, -3),
                                          center + Vector(7, 3), center + Vector(-7, 3)};
      const auto frame = render2d::frame_at(Vector(30, 22));
      renderer.begin(camera);
      CHECK(renderer.draw(box, frame, {.color = 0xffff}));
      REQUIRE(renderer.render(0, picture));
      renderer.begin(camera);
      CHECK(renderer.draw(collision::HullView2<float>{corners}, frame, {.color = 0xffff}));
      REQUIRE(renderer.render(0, other));
      CHECK(picture == other);
      CHECK(std::count(picture.begin(), picture.end(), 0xffff) >= 13 * 5);
    }
  }
}

TEST_CASE("text that is half transparent is so at each size" * doctest::test_suite("render2d")) {
  Renderer renderer({.width = 48, .height = 24, .strip_height = 24});
  std::vector<uint16_t> picture(48 * 24);
  for (const int size : {1, 2}) {
    CAPTURE(size);
    renderer.begin();
    CHECK(renderer.draw_text("H", Vector(3, 2), {.color = 0xffff}, size));
    REQUIRE(renderer.render(0, picture));
    const auto seen = std::count(picture.begin(), picture.end(), 0xffff);
    CHECK(seen > 0);
    renderer.begin();
    CHECK(renderer.draw_text("H", Vector(3, 2), {.color = 0xffff, .opacity = 0.5f}, size));
    REQUIRE(renderer.render(0, picture));
    CHECK(std::count_if(picture.begin(), picture.end(),
                        [](uint16_t pixel) { return (pixel & 31) == 15; }) == seen);
    CHECK(std::count(picture.begin(), picture.end(), 0) ==
          static_cast<ptrdiff_t>(picture.size()) - seen);
  }
}

TEST_CASE("a hole that is smaller than a pixel leaves most of it" *
          doctest::test_suite("render2d")) {
  Renderer renderer({.width = 24, .height = 24, .strip_height = 24});
  std::vector<uint16_t> picture(24 * 24);
  for (const float outer : {3.0f, 9.0f}) {
    CAPTURE(outer);
    renderer.begin();
    CHECK(renderer.draw(Arc{.center = Vector(12.5f, 12.5f), .inner = 0.1f, .outer = outer}, {},
                        {.color = 0xffff}));
    REQUIRE(renderer.render(0, picture));
    CHECK((picture[12 * 24 + 12] & 31) >= 24);
    CHECK((picture[12 * 24 + 12] & 31) < 31);
    CHECK((picture[12 * 24 + 13] & 31) == 31);
  }
}

TEST_CASE("the rays of a sector are as smooth as they should be" *
          doctest::test_suite("render2d")) {
  Renderer renderer({.width = 64, .height = 64, .strip_height = 64});
  std::vector<uint16_t> picture(64 * 64);
  int most = 0;
  for (int i = 0; i < 40; i++) {
    const float start = 0.7f * static_cast<float>(i),
                sweep = 1.2f + 0.1f * static_cast<float>(i % 5);
    const Vector center(31.3f, 32.8f), from(std::cos(start), std::sin(start)),
        to(std::cos(start + sweep), std::sin(start + sweep));
    renderer.begin();
    CHECK(renderer.draw(Arc{.center = center, .outer = 80, .start = start, .sweep = sweep}, {},
                        {.color = 0xffff}));
    REQUIRE(renderer.render(0, picture));
    for (int y = 0; y < 64; y++) {
      for (int x = 0; x < 64; x++) {
        const Vector place =
            Vector(static_cast<float>(x) + 0.5f, static_cast<float>(y) + 0.5f) - center;
        if (place.magnitude() < 4) // (both of them may go through a pixel there)
          continue;
        const float part = std::clamp(0.5f + from.cross(place), 0.0f, 1.0f) *
                           std::clamp(0.5f + place.cross(to), 0.0f, 1.0f);
        most = std::max(most, std::abs((picture[static_cast<size_t>(y * 64 + x)] & 31) -
                                       static_cast<int>(part * 31 + 0.5f)));
      }
    }
  }
  CHECK(most <= 1);
}

TEST_CASE("a canvas stays where it was made" * doctest::test_suite("render2d")) {
  Renderer renderer({.width = 32, .height = 32, .strip_height = 32});
  std::vector<uint16_t> picture(32 * 32);
  const std::array<Rect, 5> others{
      {{9, 4, 10, 8}, {5, 9, 10, 8}, {5, 4, 12, 8}, {5, 4, 10, 9}, {5, 4, 10, 8}}};
  for (const auto &other : others) {
    CAPTURE(&other - others.data());
    renderer.begin();
    renderer.clip({5, 4, 10, 8});
    const RendererCanvas canvas(renderer);
    renderer.clip(other);
    canvas.fill({0, 0, 32, 32}, 0xffff);
    CHECK(renderer.clip().x == other.x);
    CHECK(renderer.clip().height == other.height);
    REQUIRE(renderer.render(0, picture));
    for (int i = 0; i < 32 * 32; i++)
      CHECK((picture[static_cast<size_t>(i)] != 0) ==
            (i % 32 >= 5 && i % 32 < 15 && i / 32 >= 4 && i / 32 < 12));
  }
}

TEST_CASE("a target that is half transparent has no pixel twice" *
          doctest::test_suite("render2d")) {
  Renderer renderer({.width = 64, .height = 64, .strip_height = 64});
  std::vector<uint16_t> picture(64 * 64);
  for (const auto &[arm, width] : {std::pair{12, 3}, {3, 12}, {5, 5}, {7, 0}, {0, 4}, {20, 1}}) {
    CAPTURE(arm);
    CAPTURE(width);
    renderer.begin();
    render2d::instruments::Target{.center = {31, 32}, .radius = 24, .arm = arm, .width = width}
        .draw(RendererCanvas(renderer, 0.5f), 0xffff);
    REQUIRE(renderer.render(0, picture));
    const auto seen = static_cast<int>(
        std::count_if(picture.begin(), picture.end(), [](uint16_t pixel) { return pixel != 0; }));
    CHECK(seen == 4 * (2 * arm * width - std::min(arm, width) * std::min(arm, width)));
    CHECK(std::all_of(picture.begin(), picture.end(),
                      [](uint16_t pixel) { return pixel == 0 || (pixel & 31) == 15; }));
  }
}

TEST_CASE("a part from somewhere to the end of all numbers is just that" *
          doctest::test_suite("render2d")) {
  constexpr int kMost = std::numeric_limits<int>::max();
  Renderer renderer({.width = 32, .height = 32, .strip_height = 32});
  std::vector<uint16_t> picture(32 * 32);
  renderer.begin();
  const RendererCanvas canvas(renderer);
  canvas.clipped({10, 12, kMost, kMost}).fill({0, 0, 32, 32}, 0xffff);
  CHECK_FALSE(canvas.visible({kMost, kMost, 1, 1}));
  CHECK_FALSE(canvas.visible({-kMost, 0, kMost, 9}));
  REQUIRE(renderer.render(0, picture));
  for (int i = 0; i < 32 * 32; i++)
    CHECK((picture[static_cast<size_t>(i)] != 0) == (i % 32 >= 10 && i / 32 >= 12));
}

TEST_CASE("a canvas takes what a raster takes") {
  Renderer renderer(kBoth);
  renderer.begin();
  const RendererCanvas canvas(renderer);
  canvas.arc(32, 32, -1, 0, 7, 1);
  canvas.arc(32, 32, 5, 0, kInfinity, 1);
  canvas.arc(32, 32, 32767, 0, 7, 1);
  canvas.arc(32, 32, 5, 0, 7, 1, 0);
  canvas.arc(32, 32, 5, kNaN, 1, 1);
  canvas.arc(32, 32, 5, 0, 0, 1);
  canvas.rounded({5, 5, 10, 10}, {}, 1, -1);
  canvas.rounded({5, 5, 0, 10}, {}, 1);
  canvas.fill({5, 5, -3, 10}, 1);
  canvas.polyline({}, 1);
  canvas.polyline(std::array{PixelPoint{5, 5}}, 1);
  constexpr int kLeast = std::numeric_limits<int>::min(), kMost = std::numeric_limits<int>::max();
  canvas.line(kLeast, kLeast, kMost, kMost, 1); // (nothing is drawn that is so far away)
  canvas.line(5, kLeast, 5, kMost, 1);
  CHECK_FALSE(canvas.text(0, 0, "A", 1, 0));
  CHECK_FALSE(canvas.text(0, 0, "A", 1, 513));
  CHECK_FALSE(canvas.text(0, 0, "A", 1, 1, render2d::Font{}));
  CHECK(canvas.text(500, 0, "A", 1)); // (not in the picture, but nothing is wrong with it)
  CHECK(canvas.text(0, 0, "", 1));
  CHECK(renderer.counts().drawn == 0);
  // A ring in a ring that is as wide, and one that is only a dot
  canvas.arc(20, 20, 0, 0, 7, 0xffff, 1);
  const Picture picture = picture_of(renderer);
  CHECK(white(picture.at(20, 20)) == 32);
  CHECK(picture.at(21, 20) == 0);
}
