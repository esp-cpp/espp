#include "table.hpp"

#include <algorithm>
#include <cmath>
#include <string>
#include <utility>

namespace pinball {
namespace render2d = espp::render2d;
namespace collision = espp::collision;
using render2d::frame_at;
using render2d::rgb565;

namespace {
constexpr float kMiddle = 150;  ///< of the table without the lane on the right
constexpr float kSlope = 260;   ///< how fast the ball gets faster on its way down, 1/s^2
constexpr float kTilt = 170;    ///< and by tilting the table all the way
constexpr float kFastest = 850; ///< 1/s
constexpr float kFlipper = 42, kFlipperRadius = 4;
constexpr float kDown = 0.44f, kUp = -0.52f, kFlip = 22; ///< rad, and rad/s
constexpr float kBumper = 13;
constexpr Vector kMill(236, 112);
constexpr float kMillHalf = 15, kMillSpeed = 1.8f;
const collision::Box2<float> kTarget{.half = Vector(2.5f, 7), .radius = 1};

Vector mirrored(const Vector &v) { return Vector(2 * kMiddle - v.x(), v.y()); }
} // namespace

Vector Level::tilt(const Vector &felt, float seconds) {
  const Vector down(-felt.x(), -felt.y());
  level_ = known_ ? level_ + (down - level_) * std::min(1.25f * seconds, 1.0f) : down;
  known_ = true;
  const auto limited = [](float v) { return std::clamp(v * 1.5f, -1.0f, 1.0f); };
  return Vector(limited(down.x() - level_.x()), limited(down.y() - level_.y()));
}

Table::Table() {
  const auto wall = [&](const Vector &from, const Vector &to, float radius = 3) {
    walls_.push_back({.from = from, .to = to, .radius = radius});
  };
  const auto arc = [&](const Vector &center, float radius, float begin, float end) {
    constexpr int kParts = 7;
    const auto at = [&](int i) {
      const float angle = begin + (end - begin) * static_cast<float>(i) / kParts;
      return center + Vector(std::cos(angle), std::sin(angle)) * radius;
    };
    for (int i = 0; i < kParts; i++)
      wall(at(i), at(i + 1));
  };
  constexpr float kQuarter = 1.5707963f;
  // the frame, round at the top
  wall(Vector(6, 62), Vector(6, 170));
  arc(Vector(54, 62), 48, 2 * kQuarter, 3 * kQuarter);
  wall(Vector(54, 14), Vector(262, 14));
  arc(Vector(262, 66), 52, 3 * kQuarter, 4 * kQuarter);
  wall(Vector(314, 66), Vector(314, 236));
  wall(Vector(294, 84), Vector(294, 236), 2);
  // down to the flippers
  flippers_ = {{{.pivot = Vector(97, 209), .side = 1, .angle = kDown},
                {.pivot = mirrored(Vector(97, 209)), .side = -1, .angle = kDown}}};
  for (const bool right : {false, true}) {
    const auto side = [&](const Vector &v) { return right ? mirrored(v) : v; };
    // (its end is so high that there is no dip before the flipper in which a ball could lie)
    wall(side(Vector(6, 170)), side(Vector(92, 206)));
    wall(side(Vector(97, 219)), side(Vector(121, 244)), 2); // so that one that is lost falls down
    slings_[right ? 1 : 0].corners = {side(Vector(38, 126)), side(Vector(38, 156)),
                                      side(Vector(68, 174))};
  }
  // the lanes at the top
  for (const float x : {111.0f, 137.0f, 163.0f, 189.0f})
    wall(Vector(x, 34), Vector(x, 46), 2);
  lanes_ = {{{.at = Vector(124, 40)}, {.at = Vector(150, 40)}, {.at = Vector(176, 40)}}};
  bumpers_ = {{{.at = Vector(112, 88)}, {.at = Vector(188, 88)}, {.at = Vector(150, 132)}}};
  targets_ = {{{.at = Vector(12, 82)}, {.at = Vector(12, 101)}, {.at = Vector(12, 120)}}};
  new_ball();
}

float Table::random() {
  random_ = random_ * 1664525 + 1013904223;
  return static_cast<float>(random_ >> 16) / 65536.0f;
}

void Table::new_ball() {
  ball_ = Vector(304, 228);
  speed_ = {};
  waiting_ = true;
  in_play_ = false;
  still_ = 0;
}

void Table::place(const Vector &at, const Vector &moving) {
  ball_ = at;
  speed_ = moving;
  waiting_ = false;
  in_play_ = true;
}

/// Keep the ball out of something, and let it bounce.
/// @param bounce How much of its speed is left.
/// @param kick How fast it is at least after that, away from it.
/// @param center What it turns about.
/// @param turning How fast it turns, rad/s.
/// @return Whether it was hit from outside.
template <typename Shape>
bool Table::hit(const Shape &shape, const Frame &frame, float bounce, float kick,
                const Vector &center, float turning) {
  asked_++;
  const auto found = collision::signed_distance(shape, frame, Round{.radius = kBall},
                                                frame_at(ball_), {.enough = 0.0f});
  if (found.known == collision::Known::Nothing || found.distance >= 0)
    return false;
  ball_ -= found.normal * found.distance;
  const Vector surface = (ball_ - found.normal * kBall - center).perpendicular() * turning;
  const float into = -(speed_ - surface).dot(found.normal);
  if (into <= 0)
    return false; // it is on its way out already
  // (what hardly touches does not bounce, so that a ball can lie on a flipper and roll)
  speed_ += found.normal * (into * (1 + (into > 25 ? bounce : 0.0f)));
  if (kick > 0) {
    const float out = speed_.dot(found.normal);
    speed_ += found.normal * std::max(kick - out, 0.0f);
  }
  return into > 5;
}

void Table::light(std::span<Light> lights, size_t which, uint32_t bonus) {
  if (!lights[which].on)
    add(50);
  lights[which].on = true;
  if (!std::all_of(lights.begin(), lights.end(), [](const Light &one) { return one.on; }))
    return;
  add(bonus);
  flash_ = 1;
  for (Light &one : lights)
    one.on = false;
}

void Table::step(const Controls &controls) {
  for (Flipper &flipper : flippers_) {
    const float to = flipper.held ? kUp : kDown,
                next = std::clamp(to, flipper.angle - kFlip * kStep, flipper.angle + kFlip * kStep);
    // (as it is seen, the right one turns the other way)
    flipper.turning = flipper.side * (next - flipper.angle) / kStep;
    flipper.angle = next;
  }
  mill_ += kMillSpeed * kStep;
  if (mill_ > 3.14159265f) // (it looks the same after half a turn)
    mill_ -= 3.14159265f;
  if (waiting_ || is_over())
    return;

  speed_ += Vector(kTilt * controls.tilt.x(), kSlope + kTilt * controls.tilt.y()) * kStep;
  if (const float fast = speed_.magnitude(); fast > kFastest)
    speed_ *= kFastest / fast;
  ball_ += speed_ * kStep;

  const Frame here{};
  for (const Bar &wall : walls_)
    hit(wall, here, 0.4f, 0, {}, 0);
  if (!in_play_) {
    in_play_ = ball_.x() < 280;
    if (ball_.y() > 228 && speed_.y() > 0) // it did not get out of the lane
      new_ball();
  } else {
    hit(Bar{.from = Vector(294, 84), .to = Vector(314, 60), .radius = 2}, here, 0.4f, 0, {}, 0);
  }
  for (Bumper &bumper : bumpers_)
    if (hit(Round{.center = bumper.at, .radius = kBumper}, here, 0.5f, 300, {}, 0)) {
      bumper.glow = 0.15f;
      add(100);
    }
  for (Sling &sling : slings_)
    if (hit(collision::HullView2<float>{.points = sling.corners, .radius = 3}, here, 0.5f, 220, {},
            0)) {
      sling.glow = 0.12f;
      add(10);
    }
  for (size_t i = 0; i < targets_.size(); i++)
    if (hit(kTarget, frame_at(targets_[i].at), 0.5f, 60, {}, 0))
      light(targets_, i, 1000);
  for (size_t i = 0; i < lanes_.size(); i++)
    if (!lanes_[i].on && (ball_ - lanes_[i].at).magnitude_squared() < 64)
      light(lanes_, i, 500);
  hit(Bar{.from = Vector(-kMillHalf, 0), .to = Vector(kMillHalf, 0), .radius = 3},
      frame_at(kMill, mill_), 0.5f, 0, kMill, kMillSpeed);
  for (const Flipper &flipper : flippers_)
    hit(Bar{.from = Vector(), .to = Vector(kFlipper, 0), .radius = kFlipperRadius}, flipper.frame(),
        0.3f, 0, flipper.pivot, flipper.turning);

  // One that gets nowhere is nudged: it lies there, or goes up and down on the same place. But the
  // time does not count in which the player keeps it on a flipper that is up
  const bool kept = ball_.y() > 170 && flippers_[ball_.x() < kMiddle ? 0 : 1].held;
  if ((ball_ - near_).magnitude_squared() > 12 * 12) {
    near_ = ball_;
    still_ = 0;
  } else if (!kept) {
    still_ += kStep;
  }
  if (still_ > 3) {
    speed_ += Vector(random() * 160 - 80, -120);
    still_ = 0;
  }
  if (ball_.y() > kHeight + 2 * kBall) {
    balls_--;
    best_ = std::max(best_, score_);
    new_ball();
  }
}

void Table::advance(float seconds, const Controls &controls) {
  for (size_t i = 0; i < 2; i++)
    flippers_[i].held = !is_over() && (i == 0 ? controls.left : controls.right);
  // (who has just lost the last ball is still pressing, and wants to see the points)
  over_ = is_over() ? over_ + seconds : 0;
  if (controls.start && (!is_over() || over_ > 1)) {
    if (is_over()) {
      balls_ = 3;
      score_ = 0;
      for (auto *lights : {&targets_, &lanes_})
        for (Light &one : *lights)
          one.on = false;
      new_ball();
    } else if (waiting_) {
      waiting_ = false;
      speed_ = Vector(0, -470 - 90 * random());
    }
  }
  const auto fade = [&](float &glow) { glow = std::max(glow - seconds, 0.0f); };
  for (Bumper &bumper : bumpers_)
    fade(bumper.glow);
  for (Sling &sling : slings_)
    fade(sling.glow);
  fade(flash_);
  for (rest_ += std::min(seconds, 0.1f); rest_ >= kStep; rest_ -= kStep)
    step(controls);
}

void Table::draw(render2d::Renderer &renderer) const {
  const uint16_t steel = rgb565(150, 160, 185), red = rgb565(230, 60, 70),
                 yellow = rgb565(255, 205, 70), white = 0xffff, dark = rgb565(48, 40, 92),
                 cyan = rgb565(70, 210, 230);
  renderer.begin();

  // what is painted on the table
  for (int i = 0; i < 3; i++)
    renderer.draw(Round{.radius = 74.0f - 20.0f * static_cast<float>(i)},
                  frame_at(Vector(kMiddle, 100)),
                  {.color = i % 2 == 0 ? dark : rgb565(30, 26, 62)});
  for (const float side : {-1.0f, 1.0f})
    for (int i = 0; i < 4; i++) {
      const float x = static_cast<float>(12 + 11 * i), y = static_cast<float>(196 - 9 * i);
      renderer.draw_line(Vector(kMiddle + side * x, y), Vector(kMiddle + side * (x - 7), y - 5), 2,
                         {.color = flash_ > 0 ? yellow : rgb565(90, 70, 160)});
      renderer.draw_line(Vector(kMiddle + side * x, y), Vector(kMiddle + side * (x + 2), y - 9), 2,
                         {.color = flash_ > 0 ? yellow : rgb565(90, 70, 160)});
    }

  for (const Light &lane : lanes_)
    renderer.draw(Round{.radius = 4}, frame_at(lane.at),
                  {.color = lane.on ? yellow : rgb565(80, 70, 40)});
  for (const Light &target : targets_)
    renderer.draw(kTarget, frame_at(target.at), {.color = target.on ? yellow : red});
  for (const Sling &sling : slings_)
    renderer.draw(collision::HullView2<float>{.points = sling.corners, .radius = 3}, Frame{},
                  {.color = sling.glow > 0 ? white : cyan});

  for (const Bar &wall : walls_)
    renderer.draw(wall, Frame{}, {.color = steel});
  if (in_play_)
    renderer.draw_line(Vector(294, 84), Vector(314, 60), 2, {.color = red});

  for (const Bumper &bumper : bumpers_) {
    const bool glows = bumper.glow > 0;
    renderer.draw(Round{.radius = kBumper}, frame_at(bumper.at), {.color = glows ? white : red});
    renderer.draw(Round{.radius = kBumper - 3}, frame_at(bumper.at),
                  {.color = glows ? yellow : white});
    renderer.draw(Round{.radius = kBumper - 6}, frame_at(bumper.at), {.color = red});
  }
  renderer.draw(Bar{.from = Vector(-kMillHalf, 0), .to = Vector(kMillHalf, 0), .radius = 3},
                frame_at(kMill, mill_), {.color = rgb565(120, 220, 120)});
  renderer.draw(Round{.radius = 2}, frame_at(kMill), {.color = dark});

  for (const Flipper &flipper : flippers_) {
    renderer.draw(Bar{.from = Vector(), .to = Vector(kFlipper, 0), .radius = kFlipperRadius},
                  flipper.frame(), {.color = yellow});
    renderer.draw(Round{.radius = 2}, frame_at(flipper.pivot), {.color = red});
  }

  if (!is_over()) {
    renderer.draw(Round{.radius = kBall}, frame_at(ball_ + Vector(1.5f, 2)),
                  {.color = 0, .opacity = 0.4f});
    renderer.draw(Round{.radius = kBall}, frame_at(ball_), {.color = rgb565(205, 210, 220)});
    renderer.draw(Round{.radius = 1.5f}, frame_at(ball_ - Vector(1.5f, 1.7f)), {.color = white});
  }

  // in the corners, where nothing else is
  const auto text = [&](const std::string &what, float x, float y, int size, uint16_t color) {
    const Vector room = render2d::kSmallFont.size_of(what, size);
    renderer.draw_text(what, Vector(x - (x > kMiddle ? room.x() : 0), y), {.color = color}, size);
  };
  text(std::to_string(score_), 4, 224, 2, white);
  for (int i = 0; i < balls_ - (waiting_ || is_over() ? 0 : 1); i++)
    renderer.draw(Round{.radius = 3}, frame_at(Vector(8 + 9 * static_cast<float>(i), 215)),
                  {.color = steel});
  if (best_ > 0)
    text("BEST " + std::to_string(best_), 290, 230, 1, steel);
  if (is_over() || waiting_) {
    const std::string what = is_over() ? "GAME OVER" : "TOUCH TO SHOOT";
    const int size = is_over() ? 3 : 1;
    const Vector room = render2d::kSmallFont.size_of(what, size);
    renderer.draw_text(what, Vector(kMiddle - room.x() / 2, is_over() ? 160.0f : 196.0f),
                       {.color = yellow}, size);
  }
}
} // namespace pinball
