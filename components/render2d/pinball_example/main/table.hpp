#pragma once

#include <array>
#include <cstdint>
#include <span>
#include <utility>
#include <vector>

#include "collision.hpp"
#include "render2d.hpp"

namespace pinball {
using espp::render2d::Frame;
using espp::render2d::Vector;

/// What the player does.
struct Controls {
  bool left{false}, right{false}; ///< whether a flipper is held up
  bool start{false};              ///< shoot the ball in, or begin a new game
  Vector tilt{};                  ///< how far the table is tilted from how it stands: -1 to 1
};

/// Tells from a motion sensor how far the table is tilted from how it was held until now.
class Level {
public:
  /// @param felt What the sensor feels, g: what holds the table up, so y is -1 if it stands
  /// upright.
  ///        As in the picture x is to the right and y down.
  /// @param seconds How long it is since the last time.
  /// @return For Controls::tilt: down the table if that is steeper than before.
  Vector tilt(const Vector &felt, float seconds);

private:
  Vector level_{}; ///< which way was down, and it goes slowly after which way is
  bool known_{false};
};

/**
 * A small pinball table of 320 x 240: what is on it, how the ball moves, and what it looks like.
 *
 * All that the ball can hit is a shape of the collision component, and what is seen is made of the
 * same ones. A unit is a pixel.
 */
class Table {
public:
  static constexpr int kWidth = 320, kHeight = 240;
  static constexpr float kBall = 5;          ///< its radius
  static constexpr float kStep = 1 / 600.0f; ///< of the simulation: no more than 1.5 pixels, s

  Table();

  /// Let some time go by, up to a tenth of a second at once.
  void advance(float seconds, const Controls &controls);
  /// Put all of it into a picture.
  void draw(espp::render2d::Renderer &renderer) const;

  uint32_t score() const { return score_; }
  uint32_t best() const { return best_; }
  int balls_left() const { return balls_; }
  bool is_over() const { return balls_ == 0; }
  bool is_waiting() const { return waiting_; } ///< the ball is in the lane, to be shot in
  Vector ball() const { return ball_; }
  Vector speed() const { return speed_; }
  /// How many times two shapes were asked for how far apart they are, since the last call.
  uint32_t asked() { return std::exchange(asked_, 0); }
  /// Put the ball somewhere, for a test.
  void place(const Vector &at, const Vector &moving);

private:
  using Bar = espp::collision::Capsule2<float>;
  using Round = espp::collision::Ball2<float>;

  struct Flipper {
    Vector pivot{};
    float side{1};    ///< 1 for the left one, which points to the right
    float angle{0};   ///< up is less
    float turning{0}; ///< how fast, rad/s
    bool held{false};
    Frame frame() const {
      return espp::render2d::frame_at(pivot, side > 0 ? angle : 3.14159265f - angle);
    }
  };
  struct Bumper {
    Vector at{};
    float glow{0}; ///< s
  };
  struct Sling {
    std::array<Vector, 3> corners{};
    float glow{0};
  };
  struct Light {
    Vector at{};
    bool on{false};
  };

  void step(const Controls &controls);
  void new_ball();
  void add(uint32_t points) { score_ += points; }
  template <typename Shape>
  bool hit(const Shape &shape, const Frame &frame, float bounce, float kick, const Vector &center,
           float turning);
  void light(std::span<Light> lights, size_t which, uint32_t bonus);
  float random();

  std::vector<Bar> walls_;
  std::array<Bumper, 3> bumpers_;
  std::array<Sling, 2> slings_;
  std::array<Light, 3> targets_, lanes_;
  std::array<Flipper, 2> flippers_;
  float mill_{0}; ///< how far the bar in the middle has turned

  Vector ball_{}, speed_{};
  bool waiting_{true};  ///< in the lane, at rest
  bool in_play_{false}; ///< out of the lane, which is closed behind it
  int balls_{3};
  uint32_t score_{0}, best_{0}, asked_{0};
  float rest_{0};  ///< time that did not make a step yet
  Vector near_{};  ///< where the ball was when it last got somewhere else
  float still_{0}; ///< and how long ago that was, s
  float over_{0};  ///< how long the game has been over, s
  float flash_{0}; ///< for a bonus
  uint32_t random_{12345};
};
} // namespace pinball
