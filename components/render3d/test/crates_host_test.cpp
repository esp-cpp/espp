// The room of the crates example: what a finger on the display does to what is in it.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <iterator>
#include <map>
#include <random>
#include <vector>

#include <doctest/doctest.h>

#include "render3d.hpp"
#include "room.hpp"

namespace render3d = espp::render3d;

namespace {
using crates::Room;
using crates::Vector;
using crates::World;
constexpr int kWidth = 320, kHeight = 240;
constexpr float kStep = 1 / 60.0f;

/// The picture, as the example shows it.
std::vector<uint16_t> picture_of(const Room &room) {
  espp::render3d::Renderer renderer({.width = kWidth, .height = kHeight, .strip_height = kHeight});
  room.draw(renderer);
  std::vector<uint16_t> pixels(renderer.strip_pixels()), depths(renderer.strip_pixels());
  REQUIRE(renderer.render(0, pixels, depths));
  return pixels;
}

/// Where a pixel's middle is, as the room takes it.
float across(int x) { return (static_cast<float>(x) + 0.5f) / (kWidth / 2) - 1; }
float down(int y) { return (static_cast<float>(y) + 0.5f) / (kHeight / 2) - 1; }

void go_on(Room &room, float seconds) {
  for (int i = 0; i < static_cast<int>(seconds / kStep); i++)
    room.step(kStep);
}

const crates::Body &held_in(Room &room) { return room.world().bodies()[room.held().value()]; }

/// Whether everything is in the room: 3.2 m wide, 2.4 m high and 2.4 m deep.
/// @param over How far the middle of something may be in a wall. A small ball that is thrown gets
///        that far into one in a step, and is pushed out again.
bool all_inside(Room &room, float over = 0) {
  return std::all_of(
      room.world().bodies().begin(), room.world().bodies().end(), [over](const auto &body) {
        const Vector &at = body.position;
        return body.inverse_mass == 0 || (std::abs(at.x()) < 1.6f + over && at.y() > -over &&
                                          at.y() < 2.4f + over && std::abs(at.z()) < 1.2f + over);
      });
}

/// Take hold of something in the middle of what is seen of it.
/// @param which Which one, of those that much is seen of, from the last that was put in.
bool grab_one(Room &room, size_t which) {
  std::map<size_t, std::vector<std::array<float, 2>>> places;
  for (float y = -0.9f; y < 0.95f; y += 0.1f) {
    for (float x = -0.95f; x < 1; x += 0.07f) {
      if (room.grab(x, y))
        places[room.held().value()].push_back({x, y});
    }
  }
  room.release();
  std::erase_if(places, [](const auto &one) { return one.second.size() < 5; });
  if (which >= places.size())
    return false;
  const auto &[body, seen] = *std::next(places.rbegin(), static_cast<std::ptrdiff_t>(which));
  float x = 0, y = 0;
  for (const auto &at : seen) {
    x += at[0] / static_cast<float>(seen.size());
    y += at[1] / static_cast<float>(seen.size());
  }
  return room.grab(x, y) && room.held().value() == body;
}
} // namespace

TEST_CASE("a finger takes hold of what is seen where it is") {
  Room room;
  go_on(room, 3);
  const auto before = picture_of(room);
  struct Touch {
    int x{0}, y{0};
    size_t body{0};
  };
  std::vector<Touch> touches;
  std::map<size_t, std::vector<uint16_t>> held; // what the picture is like then
  for (int y = 8; y < kHeight; y += 7) {
    for (int x = 8; x < kWidth; x += 7) {
      if (!room.grab(across(x), down(y)))
        continue;
      const size_t body = room.held().value();
      touches.push_back({x, y, body});
      if (!held.contains(body))
        held[body] = picture_of(room);
    }
  }
  CHECK(held.size() >= 12); // of the 14 things, some of which may be hidden
  // what is held is brighter, and nothing else is: so that shows what is where
  const auto is_at = [&](size_t body, int x, int y) {
    const auto at =
        static_cast<size_t>(std::clamp(y, 0, kHeight - 1) * kWidth + std::clamp(x, 0, kWidth - 1));
    return held[body][at] != before[at];
  };
  int right_there = 0, other = 0, away = 0;
  for (const auto &touch : touches) {
    if (is_at(touch.body, touch.x, touch.y)) {
      right_there++;
      continue;
    }
    // nothing else is there, and it is right beside the finger
    other += std::any_of(held.begin(), held.end(),
                         [&](const auto &one) { return is_at(one.first, touch.x, touch.y); });
    bool beside = false;
    for (int aside = -8; aside <= 8; aside++) {
      for (int below = -8; below <= 8; below++)
        beside = beside || is_at(touch.body, touch.x + aside, touch.y + below);
    }
    away += !beside;
  }
  CHECK(right_there > 150);
  CHECK(other <= 5); // (at an edge the picture and the shape may differ by a pixel)
  CHECK(away == 0);
  // where there is nothing, there is nothing to hold
  CHECK_FALSE(room.grab(0, -0.95f));
  CHECK_FALSE(room.held().has_value());
  CHECK(picture_of(room) == before);
}

TEST_CASE("what is held stays under the finger, and falls when it is let go") {
  size_t tried = 0, aside = 0;
  for (size_t which = 0; which < 6; which++) {
    Room room;
    go_on(room, 3);
    if (!grab_one(room, which))
      continue;
    tried++;
    const size_t body = room.held().value();
    CAPTURE(which);
    CAPTURE(body);
    go_on(room, 0.5f); // a finger that stays where it is moves nothing
    CHECK(held_in(room).velocity.magnitude() < 0.2f);
    // slowly up to the middle, and to the sides
    for (const auto &[to_x, to_y] : {std::pair{0.0f, -0.3f}, {0.6f, -0.5f}, {-0.6f, -0.2f}}) {
      room.drag(to_x, to_y);
      go_on(room, 1.5f);
      CHECK(held_in(room).position.y() > 0.7f);
      room.release();
      REQUIRE(room.grab(to_x, to_y));
      CHECK(room.held().value() == body);
      // wherever it is touched, and however it is turned, it stays where it is
      if (room.grab(to_x + 0.05f, to_y + 0.05f) && room.held().value() == body) {
        const Vector at = held_in(room).position;
        go_on(room, 0.1f);
        CHECK((held_in(room).position - at).magnitude() < 0.03f);
        aside++;
      }
      REQUIRE(room.grab(to_x, to_y));
    }
    const float high = held_in(room).position.y();
    room.release();
    go_on(room, 2);
    CHECK(room.world().bodies()[body].position.y() < high - 0.3f);
    CHECK(all_inside(room));
  }
  CHECK(tried >= 4);
  CHECK(aside >= 6);
}

TEST_CASE("what is held comes nearer where the floor or a wall is in the way") {
  Room room;
  go_on(room, 3);
  REQUIRE(grab_one(room, 4));
  const size_t body = room.held().value();
  room.drag(-0.2f, -0.2f);
  go_on(room, 1);
  const Vector lifted = held_in(room).position;
  // to the lower edge of the picture, where the floor is in front of where it was
  room.drag(0.5f, -0.2f);
  go_on(room, 1);
  room.drag(0.5f, 0.85f);
  go_on(room, 1);
  const Vector near_it = held_in(room).position;
  CHECK(near_it.z() > lifted.z() + 0.3f);
  CHECK(near_it.y() < 0.4f);
  // and no further than to the wall in front
  room.drag(0.5f, 1);
  go_on(room, 1);
  CHECK(held_in(room).position.z() < 1.15f);
  // and back to where it was
  room.drag(0.5f, -0.2f);
  go_on(room, 1);
  CHECK(held_in(room).position.z() < near_it.z() - 0.2f);
  CHECK(room.held().value() == body);
  CHECK(all_inside(room));
}

TEST_CASE("what is held against something is calm") {
  size_t tried = 0, calm = 0;
  for (size_t which = 0; which < 4; which++) {
    for (const auto &[to_x, to_y] : {std::pair{-0.95f, 1.0f}, {-0.5f, 0.3f}, {0.95f, 0.95f}}) {
      Room room;
      go_on(room, 3);
      if (!grab_one(room, 2 * which))
        continue;
      tried++;
      room.drag(to_x, to_y);
      go_on(room, 3);
      const Vector at = held_in(room).position;
      float furthest = 0;
      for (int i = 0; i < 60; i++) {
        room.step(kStep);
        furthest = std::max(furthest, (held_in(room).position - at).magnitude());
      }
      calm += furthest < 0.015f;
    }
  }
  CHECK(tried >= 9);
  CHECK(calm + 1 >= tried); // (it may still slip off something)
}

TEST_CASE("what is swung flies on when it is let go") {
  Room room;
  go_on(room, 3);
  REQUIRE(grab_one(room, 4));
  const size_t body = room.held().value();
  room.drag(-0.5f, -0.4f);
  go_on(room, 1);
  for (int i = 0; i < 12; i++) {
    room.drag(-0.5f + 0.06f * static_cast<float>(i), -0.4f);
    room.step(kStep);
  }
  room.release();
  CHECK(room.world().bodies()[body].velocity.x() > 1.5f);
  const float x = room.world().bodies()[body].position.x();
  go_on(room, 0.2f);
  CHECK(room.world().bodies()[body].position.x() > x + 0.2f);
}

TEST_CASE("nothing leaves the room, whatever a finger does") {
  std::mt19937 random(7);
  const auto anywhere = [&] { return std::uniform_real_distribution<float>(-1, 1)(random); };
  int held = 0;
  for (int room_number = 0; room_number < 4; room_number++) {
    Room room;
    bool inside = true;
    for (int i = 0; i < 1200 && inside; i++) {
      const int what = static_cast<int>(random() % 40);
      if (what == 0 && !room.grab(anywhere(), anywhere()))
        room.throw_ball(anywhere(), anywhere());
      else if (what == 1)
        room.release();
      else if (what < 10)
        room.drag(anywhere(), anywhere());
      if (i % 300 == 0)
        room.world().gravity =
            Vector(anywhere(), anywhere(), anywhere()) * (room_number % 2 * 9.8f);
      room.step(i % 3 == 0 ? 0.025f : kStep);
      held += room.held().has_value();
      inside = all_inside(room, 0.15f);
    }
    CHECK(inside);
    room.release();
    go_on(room, 2);
    CHECK(all_inside(room));
  }
  CHECK(held > 200);
}

TEST_CASE("what comes together is told once, with how fast and where") {
  crates::World world(3);
  world.add(crates::Body::box(Vector(2, 0.5f, 2), Vector(0, -0.5f, 0), 0));
  crates::Body &ball = world.add(crates::Body::ball(0.2f, Vector(0.3f, 1.2f, -0.4f), 150));
  ball.bounce = 0;
  int hits = 0;
  for (int i = 0; i < 180; i++) {
    world.step(kStep);
    for (const auto &hit : world.hits()) {
      hits++;
      CHECK(hit.a == 0);
      CHECK(hit.b == 1);
      CHECK(hit.normal.y() > 0.999f);
      CHECK((hit.place - Vector(0.3f, 0, -0.4f)).magnitude() < 0.05f);
      CHECK(std::abs(hit.speed - std::sqrt(2 * 9.81f)) < 0.25f); // after it fell 1 m
    }
  }
  CHECK(hits == 1);
}

TEST_CASE("a ball that hits a wall makes sparks in the dark, and dust in the light") {
  for (const bool is_light : {false, true}) {
    CAPTURE(is_light);
    Room room;
    room.set_light(is_light);
    go_on(room, 4);
    // (what flies about is gone when the light is switched, and nothing else changes)
    const auto flying = [&] {
      const auto with = picture_of(room);
      Room &same = room;
      same.set_light(!is_light);
      same.set_light(is_light);
      const auto without = picture_of(same);
      size_t count = 0;
      for (size_t i = 0; i < with.size(); i++)
        count += with[i] != without[i];
      return count;
    };
    CHECK(flying() == 0);
    const auto after_a_throw = [&](float seconds) {
      room.throw_ball(0.6f, -0.6f); // to the wall behind, above all of them
      go_on(room, seconds);
      return flying();
    };
    CHECK(after_a_throw(0.1f) == 0); // it is still on its way
    CHECK(after_a_throw(0.4f) > 20);
    CHECK(after_a_throw(6) == 0);
  }
}

namespace {
/// What there is to be seen of dust or sparks before a black background: how many pixels, how
/// bright they are together in each color, and how far down they are in the mean.
struct Seen {
  int pixels{0};
  std::array<double, 3> bright{};
  double down{0};
};
Seen look_at(const crates::Bits &bits) {
  render3d::Renderer renderer({.width = 320, .height = 240, .strip_height = 240, .background = 0});
  std::vector<uint16_t> pixels(renderer.strip_pixels()), depths = pixels;
  renderer.begin(render3d::Camera::looking(Vector(0, 0, 3), Vector(0, 0, 0)), {.ambient = 1});
  bits.draw(renderer);
  REQUIRE(renderer.render(0, pixels, depths));
  Seen seen;
  for (size_t i = 0; i < pixels.size(); i++) {
    const std::array<int, 3> parts{pixels[i] >> 11, (pixels[i] >> 5 & 63) / 2, pixels[i] & 31};
    if (pixels[i] == 0)
      continue;
    seen.pixels++;
    seen.down += static_cast<double>(i / 320);
    for (size_t c = 0; c < 3; c++)
      seen.bright[c] += parts[c];
  }
  seen.down /= std::max(seen.pixels, 1);
  return seen;
}
} // namespace

TEST_CASE("dust floats and gets thinner, and sparks have a color and fall") {
  const World::Hit hit{.normal = Vector(0, 1, 0), .speed = 4};
  const Vector down(0, -9.81f, 0);
  const uint16_t green = render3d::rgb565(40, 255, 60);
  crates::Bits dust;
  dust.scatter({.normal = Vector(0, 1, 0), .speed = 1}, green); // (that is not hard enough)
  CHECK(look_at(dust).pixels == 0);
  dust.scatter(hit, green);
  const Seen first = look_at(dust);
  CHECK(first.pixels > 100);
  CHECK(first.bright[0] > first.bright[2]); // it is a little brown, whatever was hit
  dust.move(0.3f, down);
  const Seen later = look_at(dust);
  CHECK(later.pixels > first.pixels);                                           // it gets larger,
  CHECK(later.bright[0] / later.pixels < 0.7 * first.bright[0] / first.pixels); // and thinner,
  CHECK(later.down < first.down + 5);                                           // and does not fall
  dust.move(1, down);
  CHECK(look_at(dust).pixels == 0);

  crates::Bits sparks, floating;
  for (crates::Bits *bits : {&sparks, &floating}) {
    bits->set_sparks(true);
    bits->scatter(hit, green);
    bits->move(0.1f, bits == &sparks ? down : Vector());
    bits->move(0.1f, bits == &sparks ? down : Vector());
  }
  const Seen bright = look_at(sparks);
  CHECK(bright.pixels > 20);
  CHECK(bright.bright[1] > 2 * bright.bright[0]);
  CHECK(bright.bright[1] > 2 * bright.bright[2]);
  CHECK(bright.down > look_at(floating).down + 3);
  // when it gets light they are gone, and do not become dust
  sparks.set_sparks(true);
  CHECK(look_at(sparks).pixels == bright.pixels);
  sparks.set_sparks(false);
  CHECK(look_at(sparks).pixels == 0);
}

TEST_CASE("the shadows of something in a room") {
  const Vector half(1.6f, 1.2f, 1.2f), to_light = Vector(0.4f, 0.8f, 0.6f).normalized();
  const auto count = [&](const Vector &at, float reach) {
    int found = 0;
    crates::for_each_shadow(half, to_light, at, reach, [&](const render3d::Shadow &) { found++; });
    return found;
  };
  CHECK(count(Vector(1, 0.2f, 1), 0.2f) == 1);       // on the floor
  CHECK(count(Vector(1, 1.5f, -1.1f), 0.2f) == 1);   // on the wall behind
  CHECK(count(Vector(-1.5f, 1.5f, 1), 0.2f) == 1);   // on that at the left
  CHECK(count(Vector(-1.4f, 0.2f, -1), 0.25f) == 3); // and in the corner on all of them
  // a disc for a ball: as large, and square to the light
  const auto disc = crates::disc_toward(to_light, 0.3f);
  CHECK(disc.triangles.size() == 3 * 14);
  for (const auto &vertex : disc.vertices) {
    CHECK(vertex.position.magnitude() == doctest::Approx(0.3f));
    CHECK(std::abs(vertex.position.dot(to_light)) < 1e-6f);
  }
}
