#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <variant>
#include <vector>

#include "collision_contacts.hpp"

/// A small simulation of things that fall, slide, roll and lie on each other, on top of the
/// collision component. It is a part of this example, and not of espp.
///
/// Once a step it looks for where things touch. Then it goes through a few shorter steps: gravity
/// speeds things up, and at each contact they push each other apart, and rub against each other.
/// Contacts are a little soft and are let go of what they add to the speed (as in Box2D's soft step
/// solver), so that piles are calm. What lies still for a while falls asleep and takes no time. It
/// wakes when something touches it, when what it touched is gone, and when gravity changes.
namespace crates {
using Vector = espp::Vector3f;
using Turn = espp::Quaternion<float>;
using Frame = espp::collision::Frame3<float>;
using Shape = std::variant<espp::collision::Box3<float>, espp::collision::Ball3<float>>;

/// A thing. Without a mass it is a wall: nothing moves it.
struct Body {
  Shape shape{espp::collision::Ball3<float>{}};
  Vector position{}; ///< of its middle, m
  Turn turn{Turn::identity()};
  Vector velocity{}; ///< m/s
  Vector spin{};     ///< rad/s
  float inverse_mass{0};
  Vector inverse_inertia{}; ///< about its own axes
  float reach{0};           ///< how far it reaches out from its middle; 0 for a wall
  float friction{0.5f};
  float bounce{0}; ///< how much of its speed it has after it hit something, 0 to 1
  bool asleep{false};
  float calm{0};      ///< for how long it has hardly moved, s
  Vector asleep_in{}; ///< the gravity in which it fell asleep
  Frame frame{};      ///< the same as position and turn

  /// A box, or a wall when it weighs nothing.
  static Body box(const Vector &half, const Vector &position, float density);
  static Body ball(float radius, const Vector &position, float density);

  bool moves() const { return inverse_mass > 0 && !asleep; }
  void wake() {
    asleep = false;
    calm = 0;
  }
};

class World {
public:
  /// What there was to do in the last step.
  struct Counts {
    size_t awake{0}, pairs{0}, contacts{0};
  };

  /// What a line of sight meets.
  struct Met {
    size_t body{0};
    float ahead{0}; ///< how far along the line, as a multiple of its way
  };

  /// Something that is pulled to a place, as by a hand.
  struct Pull {
    size_t body{0};
    Vector to{}; ///< where its middle is to be
  };

  /// Two things that came together.
  struct Hit {
    size_t a{0}, b{0};
    Vector place{};
    Vector normal{}; ///< from a to b
    float speed{0};  ///< how fast they did, m/s; less than 0 if they do not any more
  };

  Vector gravity{0, -9.81f, 0}; ///< m/s^2
  /// What is held while time goes on. It pushes away what is in its way, but only so hard.
  std::optional<Pull> pull{};

  /// Make room for so many bodies, so that nothing is allocated later on.
  explicit World(size_t bodies);
  /// Put something in. What it returns stays valid.
  Body &add(const Body &body);
  std::vector<Body> &bodies() { return bodies_; }
  const std::vector<Body> &bodies() const { return bodies_; }
  /// Let time go on.
  void step(float seconds);
  /// What a line of sight meets first, of all that can be moved.
  /// @param from Where it begins.
  /// @param way Which way it goes.
  /// @param furthest How far, as a multiple of `way`.
  /// @param beside It also meets what it passes no further away than this.
  std::optional<Met> first_met(const Vector &from, const Vector &way, float furthest,
                               float beside = 0) const;
  const Counts &counts() const { return counts_; }
  /// What came together in the last step that was apart before it, but not all of it if that is a
  /// lot.
  const std::vector<Hit> &hits() const { return hits_; }

private:
  /// A place where two things touch.
  struct Contact {
    Vector on_a{}, on_b{};         ///< from the middle of each, in its own frame
    float apart{0};                ///< at the beginning of the step, less than 0 in each other
    float push{0};                 ///< the impulse that keeps them apart
    std::array<float, 2> rub{};    ///< and those of the friction
    float mass{0};                 ///< how much they resist a push there
    std::array<float, 2> masses{}; ///< and a rub
    float closing{0};              ///< how fast they came together
  };
  struct Pair {
    uint16_t a{0}, b{0};
    bool touching{false};
    espp::collision::Hint<Vector> hint{};
    Vector normal{};
    std::array<Vector, 2> along{}; ///< square to the normal
    float friction{0}, bounce{0};
    std::array<Contact, 4> contacts{};
    size_t count{0};
  };

  void wake_in_other_gravity();
  bool floats() const; ///< whether there is no gravity
  void find_contacts();
  bool may_touch(const Body &a, const Body &b) const;
  void look_at(Pair &pair);
  Pair *pair_of(size_t a, size_t b);
  void solve(float seconds);
  void pull_along(float seconds);
  void solve_contacts(float seconds, bool soft);
  void bounce_off();
  void move(float seconds);
  void fall_asleep(float seconds);

  std::vector<Body> bodies_;
  std::vector<Pair> pairs_;
  std::vector<uint16_t> piles_; ///< which things touch each other, for falling asleep
  std::vector<float> calm_;
  std::vector<Hit> hits_;
  Counts counts_{};
};
} // namespace crates
