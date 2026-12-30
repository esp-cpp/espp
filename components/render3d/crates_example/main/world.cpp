#include "world.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

using namespace crates;
namespace collision = espp::collision;

namespace {
constexpr int kShortSteps = 4;      // in each step
constexpr float kWithin = 0.01f;    // things that are nearer than this touch, m
constexpr float kFastestPush = 3;   // out of each other, m/s
constexpr float kSoftness = 30;     // how fast a contact swings, Hz
constexpr float kDamping = 10;      // and how strongly that is damped (1 is without swinging over)
constexpr float kCalmSpeed = 0.06f; // m/s
constexpr float kCalmSpin = 0.12f;  // rad/s
constexpr float kCalmTime = 0.5f;   // until it falls asleep, s
constexpr float kSlowestBounce = 0.5f;  // m/s
constexpr float kNoGravity = 0.5f;      // or less is none, m/s^2
constexpr float kFloatingBounce = 0.9f; // where there is none everything bounces, however slow
constexpr float kOtherGravity = 0.25f;  // is one that wakes things: 1.5 degrees, m/s^2
constexpr float kPull = 12;             // the speed at which something is pulled, for each m, 1/s
constexpr float kFastestPull = 6;       // and at the most, m/s
constexpr float kPullGrip = 50;         // how soon it has that speed, 1/s
constexpr float kHardestPull = 80;      // but no sooner than this, m/s^2
constexpr size_t kMostHits = 16;        // that are told of, in a step

/// What a turning impulse does to the spin.
Vector turned_by(const Body &body, const Vector &impulse) {
  const Vector own = body.frame.turn_to_body(impulse);
  return body.frame.turn_to_world(Vector(own.x() * body.inverse_inertia.x(),
                                         own.y() * body.inverse_inertia.y(),
                                         own.z() * body.inverse_inertia.z()));
}

/// An impulse on b, and the same against a, at places from their middles.
void push_apart(Body &a, Body &b, const Vector &from_a, const Vector &from_b,
                const Vector &impulse) {
  if (a.moves()) {
    a.velocity = a.velocity - impulse * a.inverse_mass;
    a.spin = a.spin - turned_by(a, from_a.cross(impulse));
  }
  if (b.moves()) {
    b.velocity = b.velocity + impulse * b.inverse_mass;
    b.spin = b.spin + turned_by(b, from_b.cross(impulse));
  }
}

/// How fast b goes away from a at a place.
Vector parting(const Body &a, const Body &b, const Vector &from_a, const Vector &from_b) {
  return b.velocity + b.spin.cross(from_b) - a.velocity - a.spin.cross(from_a);
}
} // namespace

Body Body::box(const Vector &half, const Vector &position, float density) {
  constexpr float kRounded = 0.01f;
  Body body;
  body.shape = collision::Box3<float>{.half = half - Vector(kRounded, kRounded, kRounded),
                                      .radius = kRounded};
  body.position = position;
  body.frame.origin = position;
  const float mass = 8 * half.x() * half.y() * half.z() * density;
  if (mass > 0) {
    const float x = half.x() * half.x(), y = half.y() * half.y(), z = half.z() * half.z();
    body.inverse_mass = 1 / mass;
    body.inverse_inertia = Vector(3 / (y + z), 3 / (x + z), 3 / (x + y)) * (1 / mass);
    body.reach = half.magnitude();
  }
  return body;
}

Body Body::ball(float radius, const Vector &position, float density) {
  Body body;
  body.shape = collision::Ball3<float>{.radius = radius};
  body.position = position;
  body.frame.origin = position;
  const float mass = 4 / 3.0f * std::numbers::pi_v<float> * radius * radius * radius * density;
  const float inverse_inertia = 2.5f / (mass * radius * radius);
  body.inverse_mass = 1 / mass;
  body.inverse_inertia = Vector(inverse_inertia, inverse_inertia, inverse_inertia);
  body.reach = radius;
  body.bounce = 0.5f;
  return body;
}

World::World(size_t bodies) {
  bodies_.reserve(bodies);
  pairs_.reserve(bodies * 8);
  piles_.reserve(bodies);
  calm_.reserve(bodies);
  hits_.reserve(kMostHits);
}

Body &World::add(const Body &body) {
  bodies_.push_back(body);
  return bodies_.back();
}

void World::step(float seconds) {
  if (pull)
    bodies_[pull->body].wake();
  wake_in_other_gravity();
  find_contacts();
  solve(seconds);
  fall_asleep(seconds);
}

std::optional<World::Met> World::first_met(const Vector &from, const Vector &way, float furthest,
                                           float beside) const {
  // whether the line gets that far without meeting it
  const auto passes = [&](const Body &body, float ahead) {
    const collision::Capsule3<float> line{.from = from, .to = from + way * ahead, .radius = beside};
    return std::visit(
        [&](const auto &shape) {
          return collision::are_apart(line, Frame{}, shape, body.frame, 0.0f);
        },
        body.shape);
  };
  std::optional<Met> met;
  for (size_t i = 0; i < bodies_.size(); i++) {
    if (bodies_[i].inverse_mass == 0 || passes(bodies_[i], furthest))
      continue;
    float before = 0;
    for (int halves = 0; halves < 20; halves++) {
      const float middle = (before + furthest) / 2;
      (passes(bodies_[i], middle) ? before : furthest) = middle;
    }
    met = Met{.body = i, .ahead = furthest}; // (the next one has to be nearer)
  }
  return met;
}

void World::wake_in_other_gravity() {
  // (Other than what it fell asleep in, and not than in the last step: so it is also seen to turn
  // slowly, and the noise of a motion sensor wakes nothing.)
  for (auto &body : bodies_) {
    if (body.asleep &&
        (gravity - body.asleep_in).magnitude_squared() > kOtherGravity * kOtherGravity)
      body.wake();
  }
}

bool World::floats() const { return gravity.magnitude_squared() < kNoGravity * kNoGravity; }

World::Pair *World::pair_of(size_t a, size_t b) {
  const auto found = std::find_if(pairs_.begin(), pairs_.end(),
                                  [&](const Pair &p) { return p.a == a && p.b == b; });
  return found == pairs_.end() ? nullptr : &*found;
}

bool World::may_touch(const Body &a, const Body &b) const {
  if (a.reach > 0 && b.reach > 0) {
    const float near = a.reach + b.reach + kWithin;
    return (b.position - a.position).magnitude_squared() < near * near;
  }
  const Body &wall = a.reach > 0 ? b : a, &thing = a.reach > 0 ? a : b;
  const auto *box = std::get_if<collision::Box3<float>>(&wall.shape);
  if (box == nullptr)
    return true;
  const Vector at = wall.frame.to_body(thing.position);
  const float near = thing.reach + box->radius + kWithin;
  return std::abs(at.x()) < box->half.x() + near && std::abs(at.y()) < box->half.y() + near &&
         std::abs(at.z()) < box->half.z() + near;
}

void World::find_contacts() {
  counts_ = {};
  hits_.clear();
  for (auto &pair : pairs_)
    pair.touching = false;
  for (size_t i = 0; i < bodies_.size(); i++) {
    counts_.awake += bodies_[i].moves();
    for (size_t j = i + 1; j < bodies_.size(); j++) {
      const Body &a = bodies_[i], &b = bodies_[j];
      if (a.inverse_mass == 0 && b.inverse_mass == 0)
        continue;
      Pair *pair = pair_of(i, j);
      if (!a.moves() && !b.moves()) { // both lie still, as they did
        if (pair != nullptr)
          pair->touching = true;
        continue;
      }
      if (!may_touch(a, b))
        continue;
      if (pair == nullptr) {
        pairs_.push_back({.a = static_cast<uint16_t>(i), .b = static_cast<uint16_t>(j)});
        pair = &pairs_.back();
      }
      counts_.pairs++;
      look_at(*pair);
    }
  }
  // what something lay on or leaned against is gone, so it may not lie still any more
  for (const auto &pair : pairs_) {
    if (pair.touching || pair.count == 0)
      continue;
    for (const uint16_t i : {pair.a, pair.b}) {
      if (bodies_[i].asleep)
        bodies_[i].wake();
    }
  }
  std::erase_if(pairs_, [](const Pair &pair) { return !pair.touching; });
}

void World::look_at(Pair &pair) {
  Body &a = bodies_[pair.a], &b = bodies_[pair.b];
  const auto found = std::visit(
      [&](const auto &one, const auto &other) {
        return collision::contacts(one, a.frame, other, b.frame, kWithin, pair.hint);
      },
      a.shape, b.shape);
  if (found.count == 0)
    return;
  pair.touching = true;
  counts_.contacts += found.count;
  pair.normal = found.normal;
  const Vector aside = std::abs(found.normal.x()) < 0.7f ? Vector::unit_x() : Vector::unit_y();
  pair.along[0] = aside.cross(found.normal).normalized();
  pair.along[1] = found.normal.cross(pair.along[0]);
  pair.friction = std::sqrt(a.friction * b.friction);
  pair.bounce = std::max({a.bounce, b.bounce, floats() ? kFloatingBounce : 0.0f});

  const auto before = pair.contacts;
  const size_t had = pair.count;
  pair.count = 0;
  for (const auto &place : found) {
    const Vector from_a = place.position - a.position, from_b = place.position - b.position;
    Contact contact{.on_a = a.frame.turn_to_body(from_a),
                    .on_b = b.frame.turn_to_body(from_b),
                    .apart = place.distance};
    // it goes on from the impulse that there was in the last step at about the same place
    float nearest = 0.06f * 0.06f;
    for (size_t i = 0; i < had; i++) {
      const float away = std::min((before[i].on_a - contact.on_a).magnitude_squared(),
                                  (before[i].on_b - contact.on_b).magnitude_squared());
      if (away < nearest) {
        nearest = away;
        contact.push = before[i].push;
        contact.rub = before[i].rub;
      }
    }
    const auto mass_along = [&](const Vector &way) {
      const Vector arm_a = from_a.cross(way), arm_b = from_b.cross(way);
      return 1 / (a.inverse_mass + b.inverse_mass + turned_by(a, arm_a).dot(arm_a) +
                  turned_by(b, arm_b).dot(arm_b));
    };
    contact.mass = mass_along(pair.normal);
    contact.masses = {mass_along(pair.along[0]), mass_along(pair.along[1])};
    contact.closing = pair.normal.dot(parting(a, b, from_a, from_b));
    pair.contacts[pair.count++] = contact;
  }
  if (had == 0 && hits_.size() < kMostHits) { // (at several places, it is the fastest that counts)
    const auto end = pair.contacts.begin() + static_cast<std::ptrdiff_t>(pair.count);
    const auto fastest =
        std::min_element(pair.contacts.begin(), end, [](const Contact &one, const Contact &other) {
          return one.closing < other.closing;
        });
    hits_.push_back({.a = pair.a,
                     .b = pair.b,
                     .place = a.position + a.frame.turn_to_world(fastest->on_a),
                     .normal = pair.normal,
                     .speed = -fastest->closing});
  }

  // something that moves wakes what lies still
  const auto wakes = [](const Body &body) {
    return body.moves() && body.velocity.magnitude_squared() > 4 * kCalmSpeed * kCalmSpeed;
  };
  if (a.asleep && wakes(b))
    a.wake();
  else if (b.asleep && wakes(a))
    b.wake();
}

void World::solve(float seconds) {
  const float h = seconds / kShortSteps;
  const float air = floats() ? 0.01f : 0.05f; // (it is to go on for a while)
  for (int i = 0; i < kShortSteps; i++) {
    for (auto &body : bodies_) {
      if (!body.moves())
        continue;
      body.velocity = (body.velocity + gravity * h) * (1 / (1 + air * h));
      body.spin = body.spin * (1 / (1 + 3 * air * h));
    }
    if (pull)
      pull_along(h);
    for (auto &pair : pairs_) { // begin with what it took the last time
      Body &a = bodies_[pair.a], &b = bodies_[pair.b];
      for (size_t c = 0; c < pair.count; c++) {
        const Contact &contact = pair.contacts[c];
        push_apart(a, b, a.frame.turn_to_world(contact.on_a), b.frame.turn_to_world(contact.on_b),
                   pair.normal * contact.push + pair.along[0] * contact.rub[0] +
                       pair.along[1] * contact.rub[1]);
      }
    }
    solve_contacts(h, true);
    move(h);
    solve_contacts(h, false); // without the speed that takes them out of each other
  }
  bounce_off();
}

void World::pull_along(float seconds) {
  // (With a force, as gravity is one, and in each short step. To set its speed instead once in a
  // step makes it tremble where it is held against something.)
  Body &body = bodies_[pull->body];
  const auto no_more_than = [](const Vector &v, float most) {
    const float length = v.magnitude();
    return length > most ? v * (most / length) : v;
  };
  const Vector speed = no_more_than((pull->to - body.position) * kPull, kFastestPull);
  body.velocity =
      body.velocity - gravity * seconds + // (its weight is carried)
      no_more_than((speed - body.velocity) * (kPullGrip * seconds), kHardestPull * seconds);
  body.spin = body.spin * (1 / (1 + 6 * seconds));
}

void World::solve_contacts(float seconds, bool soft) {
  const float omega = 2 * std::numbers::pi_v<float> * std::min(kSoftness, 0.25f / seconds);
  const float a1 = 2 * kDamping + seconds * omega, a2 = seconds * omega * a1, a3 = 1 / (1 + a2);
  for (auto &pair : pairs_) {
    Body &a = bodies_[pair.a], &b = bodies_[pair.b];
    if (!a.moves() && !b.moves())
      continue;
    for (size_t c = 0; c < pair.count; c++) {
      Contact &contact = pair.contacts[c];
      const Vector from_a = a.frame.turn_to_world(contact.on_a),
                   from_b = b.frame.turn_to_world(contact.on_b);
      // friction, as much as the push allows
      const Vector sliding = parting(a, b, from_a, from_b);
      const float most = pair.friction * contact.push;
      Vector impulse;
      for (size_t i = 0; i < 2; i++) {
        const float now = std::clamp(
            contact.rub[i] - contact.masses[i] * sliding.dot(pair.along[i]), -most, most);
        impulse = impulse + pair.along[i] * (now - contact.rub[i]);
        contact.rub[i] = now;
      }
      push_apart(a, b, from_a, from_b, impulse);
      // the push, with which they are apart at the end of this step, or a little less in each other
      const float apart =
          contact.apart + pair.normal.dot((b.position + from_b) - (a.position + from_a));
      float faster = 0, stiff = 1, give = 0;
      if (apart > 0) {
        faster = apart / seconds;
      } else if (soft) {
        faster = std::max(omega / a1 * apart, -kFastestPush);
        stiff = a2 * a3;
        give = a3;
      }
      const float speed = pair.normal.dot(parting(a, b, from_a, from_b));
      const float now = std::max(
          contact.push - contact.mass * stiff * (speed + faster) - give * contact.push, 0.0f);
      push_apart(a, b, from_a, from_b, pair.normal * (now - contact.push));
      contact.push = now;
    }
  }
}

void World::bounce_off() {
  const float slowest = floats() ? 0.0f : kSlowestBounce;
  for (auto &pair : pairs_) {
    if (pair.bounce == 0)
      continue;
    Body &a = bodies_[pair.a], &b = bodies_[pair.b];
    for (size_t c = 0; c < pair.count; c++) {
      Contact &contact = pair.contacts[c];
      if (contact.closing > -slowest || contact.push == 0)
        continue;
      const Vector from_a = a.frame.turn_to_world(contact.on_a),
                   from_b = b.frame.turn_to_world(contact.on_b);
      const float speed = pair.normal.dot(parting(a, b, from_a, from_b));
      const float now =
          std::max(contact.push - contact.mass * (speed + pair.bounce * contact.closing), 0.0f);
      push_apart(a, b, from_a, from_b, pair.normal * (now - contact.push));
      contact.push = now;
    }
  }
}

void World::move(float seconds) {
  for (auto &body : bodies_) {
    if (!body.moves())
      continue;
    body.position = body.position + body.velocity * seconds;
    const Vector half = body.spin * (seconds / 2);
    const Turn q = body.turn;
    body.turn = Turn(q.w() - half.x() * q.x() - half.y() * q.y() - half.z() * q.z(),
                     q.x() + half.x() * q.w() + half.y() * q.z() - half.z() * q.y(),
                     q.y() + half.y() * q.w() + half.z() * q.x() - half.x() * q.z(),
                     q.z() + half.z() * q.w() + half.x() * q.y() - half.y() * q.x())
                    .normalized();
    body.frame = Frame::from(body.position, body.turn);
  }
}

void World::fall_asleep(float seconds) {
  // things that touch each other are a pile, which falls asleep when all of it has been calm
  piles_.resize(bodies_.size());
  calm_.assign(bodies_.size(), 1e9f);
  for (size_t i = 0; i < piles_.size(); i++)
    piles_[i] = static_cast<uint16_t>(i);
  const auto pile_of = [&](uint16_t i) {
    while (piles_[i] != i)
      i = piles_[i] = piles_[piles_[i]];
    return i;
  };
  for (const auto &pair : pairs_) {
    if (pair.count > 0 && bodies_[pair.a].inverse_mass > 0 && bodies_[pair.b].inverse_mass > 0)
      piles_[pile_of(pair.a)] = pile_of(pair.b);
  }
  for (size_t i = 0; i < bodies_.size(); i++) {
    Body &body = bodies_[i];
    if (!body.moves())
      continue;
    const bool is_calm = body.velocity.magnitude_squared() < kCalmSpeed * kCalmSpeed &&
                         body.spin.magnitude_squared() < kCalmSpin * kCalmSpin;
    body.calm = is_calm ? body.calm + seconds : 0;
    float &pile = calm_[pile_of(static_cast<uint16_t>(i))];
    pile = std::min(pile, body.calm);
  }
  for (size_t i = 0; i < bodies_.size(); i++) {
    Body &body = bodies_[i];
    if (body.inverse_mass == 0)
      continue;
    const bool rests = calm_[pile_of(static_cast<uint16_t>(i))] >= kCalmTime;
    if (rests && !body.asleep) {
      body.asleep = true;
      body.asleep_in = gravity;
      body.velocity = body.spin = {};
    } else if (!rests && body.asleep) {
      body.wake();
    }
  }
}
