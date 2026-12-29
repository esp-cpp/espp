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
using pinball::Level;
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
  for (int player = 0; player < 6; player++) {
    Table table;
    CHECK(table.is_waiting());
    Vector was;
    int still = 0;
    // (uneven steps of time, as a board has them)
    for (int frame = 0; frame < 60 * 75; frame++) {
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
  // (how many games there are depends on how the compiler rounds)
  MESSAGE(games << " more games, the best had " << best << " points");
  CHECK(best > 1000);
}

TEST_CASE("a ball that goes up and down on the same place gets on") {
  for (const bool holds : {false, true}) { // (a flipper has nothing to do with it)
    Table table;
    // on the topmost target, which throws it up a little each time, right beside the wall
    table.place(Vector(14.2f, 62), Vector(0, 50));
    float seconds = 0;
    for (; seconds < 60 && table.ball().y() < 90 && !table.is_waiting(); seconds += 1 / 60.0f)
      table.advance(1 / 60.0f, {.left = holds});
    CHECK(seconds > 1);
    CHECK(seconds < 30);
  }
}

TEST_CASE("a ball that is caught rolls on when it is let go") {
  for (const bool right : {false, true})
    for (const float seconds : {2.0f, 5.0f})
      for (int i = 0; i < 6; i++) {
        Table table;
        const float x = 100.0f + 3 * static_cast<float>(i);
        table.place(Vector(right ? 300 - x : x, 170), Vector(0, 50));
        play(table, seconds, {.left = !right, .right = right});
        if (table.ball().y() < 170 || table.is_waiting())
          continue; // it was not caught
        const Vector caught = table.ball();
        float time = 0;
        for (; time < 10 && (table.ball() - caught).magnitude() < 12; time += 1 / 60.0f)
          table.advance(1 / 60.0f, {});
        CHECK(time < 2);
      }
}

TEST_CASE("tilting") {
  // What a motion sensor feels in a box that leans back and has one side lower: what holds it up,
  // along the axes of its display, x to the right and y down. Upright that is (0, -1)
  const auto felt = [](float lean, float right_lower) {
    return Vector(-std::sin(right_lower), -std::cos(right_lower)) * std::cos(lean);
  };
  constexpr float kTime = 1 / 250.0f;
  Level level;
  const Vector at_first = level.tilt(felt(0.8f, 0), kTime);
  CHECK(at_first.magnitude() == 0);
  Vector tilt;
  SUBCASE("raised: steeper") {
    tilt = level.tilt(felt(0.3f, 0), kTime);
    CHECK(tilt.y() > 0.2f);
    CHECK(std::abs(tilt.x()) < 0.01f);
  }
  SUBCASE("laid flatter") {
    tilt = level.tilt(felt(1.3f, 0), kTime);
    CHECK(tilt.y() < -0.2f);
    CHECK(std::abs(tilt.x()) < 0.01f);
  }
  SUBCASE("the right side lower") {
    tilt = level.tilt(felt(0.8f, 0.4f), kTime);
    CHECK(tilt.x() > 0.2f);
  }
  SUBCASE("the left side lower") {
    tilt = level.tilt(felt(0.8f, -0.4f), kTime);
    CHECK(tilt.x() < -0.2f);
  }
  // and the ball goes where that is
  const auto speed_after = [](const Vector &tilted) {
    Table table;
    table.place(Vector(236, 60), Vector());
    play(table, 0.1f, {.tilt = tilted});
    return table.speed();
  };
  const Vector change = speed_after(tilt) - speed_after(Vector());
  CHECK(change.dot(tilt) > 0.9f * change.magnitude() * tilt.magnitude());
  CHECK(change.magnitude() > 2);
}

TEST_CASE("how it is held becomes what it is compared with") {
  Level level;
  level.tilt(Vector(0, -0.5f), 0.004f);
  CHECK(level.tilt(Vector(0.4f, -0.5f), 0.004f).x() < -0.5f);
  Vector tilt;
  for (int i = 0; i < 250 * 5; i++)
    tilt = level.tilt(Vector(0.4f, -0.5f), 0.004f);
  CHECK(tilt.magnitude() < 0.01f);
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
  SUBCASE("all lanes are a bonus") {
    for (const float x : {124.0f, 150.0f, 176.0f}) {
      table.place(Vector(x, 40), Vector());
      table.advance(Table::kStep, {}); // (one step, or it goes on again after the bonus)
    }
    CHECK(table.score() == 3 * 50 + 500);
  }
  SUBCASE("a sling throws it back") {
    table.place(Vector(75, 150), Vector(-300, 0));
    play(table, 0.1f);
    CHECK(table.score() == 10);
    CHECK(table.speed().x() > 0);
  }
  SUBCASE("the bar that turns takes it along") {
    table.place(Vector(224, 103), Vector()); // on its left half, which goes up
    float highest = 0;
    for (int i = 0; i < 30; i++) {
      table.advance(1 / 60.0f, {});
      highest = std::min(highest, table.speed().y());
    }
    CHECK(highest < -5);
  }
  SUBCASE("the lane is closed behind it") {
    table.place(Vector(304, 50), Vector(0, 100));
    play(table, 1);
    CHECK(table.ball().x() < 290);
    CHECK_FALSE(table.is_waiting());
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
    // for as long as somebody likes: it is not nudged, and the other flipper does not matter
    play(table, 10, {.left = true});
    CHECK(table.balls_left() == 3);
    CHECK(table.speed().magnitude() < 10);
    play(table, 0.05f);
    CHECK(table.speed().y() > 0);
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
  table.place(Vector(150, 40), Vector()); // one of the lanes is on
  play(table, 0.01f);
  for (int ball = 0; ball < 3; ball++) {
    CHECK_FALSE(table.is_over());
    table.place(Vector(150, 230), Vector(0, 100));
    play(table, 0.5f);
  }
  CHECK(table.is_over());
  const uint32_t points = table.score();
  // who is still pressing sees what there was to win before there is a new game
  table.place(Vector(150, 160), Vector(0, -200));
  table.advance(0.001f, {.start = true});
  CHECK(table.is_over());
  play(table, 1.1f, {.left = true});
  CHECK(table.is_over());
  CHECK(table.score() == points);
  CHECK(table.best() == points);
  table.advance(0.001f, {.start = true});
  CHECK_FALSE(table.is_over());
  CHECK(table.balls_left() == 3);
  CHECK(table.score() == 0);
  table.place(Vector(150, 40), Vector());
  play(table, 0.01f);
  CHECK(table.score() == 50); // so it was off again
}

TEST_CASE("it goes on for ten hours") {
  Table table;
  // (a tenth of a second at the most, however long it says)
  for (int i = 0; i < 10 * 60 * 60 * 10; i++)
    table.advance(1e9f, {});
  CHECK(table.is_waiting());
  Table other;
  other.place(Vector(236, 60), Vector());
  other.advance(10, {});
  CHECK(other.ball().y() < 63); // where it is after a tenth of a second
  espp::render2d::Renderer renderer({.max_things = 160, .max_corners = 400});
  std::vector<uint16_t> pixels(renderer.strip_pixels());
  table.draw(renderer);
  for (size_t strip = 0; strip < renderer.strips(); strip++)
    CHECK(renderer.render(strip, pixels));
  // the bar that turns still does
  table.advance(1 / 60.0f, {});
  table.draw(renderer);
  CHECK(renderer.has_changed(112 / 40));
  CHECK_FALSE(renderer.has_changed(0));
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
