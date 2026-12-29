// Host tests of the pinball example (../pinball_example): the ball stays on the table and does not
// get stuck, whoever plays, and what it hits counts.
#include <doctest/doctest.h>

#include <algorithm>
#include <cmath>
#include <random>
#include <vector>

#include "table.hpp"

using espp::render2d::Vector;
using pinball::Controls;
using pinball::Table;

namespace {
/// Lets some time go by, a sixtieth of a second at a time.
void play(Table &table, float seconds, const Controls &controls = {}) {
  for (; seconds > 0; seconds -= 1 / 60.0f)
    table.advance(1 / 60.0f, controls);
}

/// Holds a flipper up while the ball is about to fall on it.
Controls watch(const Table &table) {
  const Vector ball = table.ball();
  const bool near = ball.y() > 196 && ball.y() < 232 && table.speed().y() > 0;
  return {.left = near && ball.x() > 104 && ball.x() < 152,
          .right = near && ball.x() > 148 && ball.x() < 196};
}
} // namespace

TEST_CASE("the ball stays on the table and moves on, whoever plays") {
  std::mt19937 random(1);
  const auto from = [&](float low, float high) {
    return low + (high - low) * static_cast<float>(random() % 1024) / 1023.0f;
  };
  int games = 0;
  uint32_t best = 0;
  for (int player = 0; player < 12; player++) {
    Table table;
    CHECK(table.is_waiting());
    Vector was;
    int still = 0;
    // (uneven steps of time, as a board has them)
    for (int frame = 0; frame < 60 * 120; frame++) {
      Controls controls = watch(table);
      if (player % 3 == 1) // somebody who does nothing but press
        controls = {.left = random() % 8 == 0, .right = random() % 8 == 0};
      if (player % 3 == 2) // and one who shakes the table
        controls.tilt = Vector(from(-1, 1), from(-1, 1));
      controls.start = frame % 40 == 7 && (table.is_waiting() || table.is_over());
      games += controls.start && table.is_over() ? 1 : 0;
      table.advance(from(0.002f, 0.03f), controls);
      const Vector ball = table.ball();
      REQUIRE(ball.x() > 6);
      REQUIRE(ball.x() < 314);
      REQUIRE(ball.y() > 14);
      REQUIRE(ball.y() < Table::kHeight + 3 * Table::kBall);
      const bool rests = (ball - was).magnitude() < 0.5f && !table.is_waiting() && !table.is_over();
      still = rests ? still + 1 : 0;
      REQUIRE(still < 60 * 5);
      was = ball;
      best = std::max(best, table.score());
    }
  }
  MESSAGE(games << " more games, the best had " << best << " points");
  CHECK(games > 0);
  CHECK(best > 2000);
}

TEST_CASE("what the ball hits counts") {
  Table table;
  SUBCASE("a bumper throws it back") {
    table.place(Vector(150, 160), Vector(0, -200));
    play(table, 0.2f);
    CHECK(table.score() == 100);
    CHECK(table.speed().y() > 150);
  }
  SUBCASE("a target") {
    table.place(Vector(40, 101), Vector(-300, 0));
    play(table, 0.15f);
    CHECK(table.score() == 50);
    CHECK(table.speed().x() > 0);
  }
  SUBCASE("a lane at the top") {
    table.place(Vector(150, 24), Vector(0, 100));
    play(table, 0.3f);
    CHECK(table.score() >= 50);
  }
  SUBCASE("all targets are a bonus") {
    for (const float y : {82.0f, 101.0f, 120.0f}) {
      table.place(Vector(24, y), Vector(-300, 0));
      play(table, 0.05f);
    }
    CHECK(table.score() == 3 * 50 + 1000);
  }
}

TEST_CASE("the flippers") {
  Table table;
  SUBCASE("throw the ball up") {
    table.place(Vector(125, 212), Vector());
    play(table, 0.15f); // it lies on it, and rolls
    CHECK(table.speed().magnitude() < 120);
    play(table, 0.05f, {.left = true});
    CHECK(table.speed().y() < -300);
    CHECK(table.ball().y() < 195);
  }
  SUBCASE("hold it") {
    table.place(Vector(110, 180), Vector());
    play(table, 1.5f, {.left = true, .right = true});
    CHECK(table.balls_left() == 3);
    CHECK(table.ball().y() < 215);
  }
  SUBCASE("and between them it is lost") {
    table.place(Vector(150, 200), Vector(0, 100));
    play(table, 0.5f);
    CHECK(table.balls_left() == 2);
    CHECK(table.is_waiting());
  }
}

TEST_CASE("a game") {
  Table table;
  play(table, 1); // it waits in the lane
  CHECK(table.is_waiting());
  table.advance(0.001f, {.start = true});
  CHECK_FALSE(table.is_waiting());
  play(table, 0.8f); // out of the lane, over the top of the table
  CHECK(table.ball().x() < 290);
  for (int ball = 0; ball < 3; ball++) {
    CHECK_FALSE(table.is_over());
    table.place(Vector(150, 230), Vector(0, 100));
    play(table, 0.5f);
  }
  CHECK(table.is_over());
  const uint32_t points = table.score();
  play(table, 1, {.left = true});
  CHECK(table.is_over());
  CHECK(table.score() == points);
  CHECK(table.best() == points);
  table.advance(0.001f, {.start = true});
  CHECK_FALSE(table.is_over());
  CHECK(table.balls_left() == 3);
  CHECK(table.score() == 0);
}

TEST_CASE("all of it is drawn, and only what moves again") {
  Table table;
  espp::render2d::Renderer renderer({.width = Table::kWidth,
                                     .height = Table::kHeight,
                                     .strip_height = 24,
                                     .max_things = 160,
                                     .max_corners = 400});
  std::vector<uint16_t> pixels(renderer.strip_pixels());
  table.place(Vector(150, 170), Vector(0, -100));
  for (int picture = 0; picture < 100; picture++) {
    table.advance(1 / 60.0f, watch(table));
    table.draw(renderer);
    CHECK(renderer.counts().left_out == 0);
    size_t changed = 0;
    for (size_t strip = 0; strip < renderer.strips(); strip++)
      if (renderer.has_changed(strip)) {
        CHECK(renderer.render(strip, pixels));
        changed++;
      }
    CHECK((picture == 0 || changed < renderer.strips()));
  }
}
