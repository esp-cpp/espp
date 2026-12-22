// Host-buildable unit tests for the drive_kinematics component:
// DiffDriveKinematics, OmniDriveKinematics, PlanarOdometry and
// DiffDriveOdometry. No ESP-IDF headers required.
//
// From the repository root:
//   ./run_host_tests.sh drive_kinematics_host_test

#include <algorithm>
#include <cmath>
#include <numbers>
#include <numeric>
#include <random>

#include <doctest/doctest.h>

#include "diff_drive_kinematics.hpp"
#include "format.hpp"
#include "omni_drive_kinematics.hpp"
#include "planar_odometry.hpp"

using namespace espp;

static constexpr double kPi = std::numbers::pi;

static DiffDriveKinematics::Config chair() {
  // a power chair: 17 cm wheels, 56 cm track, 18:1 gearing, the right motor mirrored
  return {.wheel_radius = 0.17f,
          .track_width = 0.56f,
          .gear_ratio = 18.0f,
          .invert_left = false,
          .invert_right = true};
}

TEST_CASE("DiffDriveKinematics: straight, turning in place, and back again") {
  DiffDriveKinematics k(chair());
  REQUIRE(k.is_valid());

  // 1 m/s straight: each wheel at 1/0.17 rad/s, times 18 at the motor; the right one negated
  auto m = k.motor_speeds({1.0f, 0.0f, 0.0f});
  CHECK(m.left == doctest::Approx(18.0 / 0.17));
  CHECK(m.right == doctest::Approx(-18.0 / 0.17));

  // turning left in place: the left wheel backward, the right forward
  m = k.motor_speeds({0.0f, 0.0f, 1.0f});
  CHECK(m.left == doctest::Approx(-0.28 / 0.17 * 18.0));
  CHECK(m.right == doctest::Approx(-0.28 / 0.17 * 18.0)); // forward, but mirrored

  // forward kinematics inverts it; vy is dropped
  for (Twist2d t : {Twist2d{0.8f, 0.0f, 0.3f}, Twist2d{-0.4f, 0.0f, -1.2f}, Twist2d{0, 0.5f, 0}}) {
    Twist2d back = k.twist(k.motor_speeds(t));
    CAPTURE(t);
    CHECK(back.vx == doctest::Approx(t.vx));
    CHECK(back.vy == 0.0f);
    CHECK(back.wz == doctest::Approx(t.wz));
  }
}

TEST_CASE("DiffDriveKinematics: a motor speed limit keeps the curvature") {
  auto cfg = chair();
  cfg.max_motor_speed = 50.0f;
  DiffDriveKinematics k(cfg);
  Twist2d wanted{1.5f, 0.0f, 0.9f};
  auto m = k.motor_speeds(wanted);
  CHECK(std::max(std::abs(m.left), std::abs(m.right)) == doctest::Approx(50.0f));
  Twist2d got = k.twist(m);
  // slower, on the same path: the same turn per metre
  CHECK(got.vx < wanted.vx);
  CHECK(got.wz / got.vx == doctest::Approx(wanted.wz / wanted.vx));
  // under the limit, untouched
  CHECK(DiffDriveKinematics::desaturate({10.0f, -20.0f}, 50.0f) ==
        DiffDriveKinematics::MotorSpeeds{10.0f, -20.0f});
  CHECK(DiffDriveKinematics::desaturate({100.0f, -20.0f}, 0.0f) ==
        DiffDriveKinematics::MotorSpeeds{100.0f, -20.0f});
}

TEST_CASE("DiffDriveKinematics: an invalid geometry gives zero") {
  DiffDriveKinematics k({.wheel_radius = 0.0f, .track_width = 0.5f});
  CHECK_FALSE(k.is_valid());
  CHECK(k.motor_speeds({1.0f, 0.0f, 1.0f}) == DiffDriveKinematics::MotorSpeeds{});
  CHECK(k.twist({5.0f, 5.0f}) == Twist2d{});
  DiffDriveKinematics nan_gear({.wheel_radius = 0.1f, .track_width = 0.5f, .gear_ratio = NAN});
  CHECK_FALSE(nan_gear.is_valid());
}

TEST_CASE("PlanarOdometry: straight lines and turns") {
  PlanarOdometry o;
  o.move_by(Twist2d{1.0f, 0.0f, 0.0f});
  CHECK(o.pose().x == doctest::Approx(1.0));
  // a quarter turn in place, then forward: along +y
  o.move_by(Twist2d{0.0f, 0.0f, static_cast<float>(kPi / 2)});
  o.move_by(Twist2d{2.0f, 0.0f, 0.0f});
  CHECK(o.pose().x == doctest::Approx(1.0));
  CHECK(o.pose().y == doctest::Approx(2.0));
  CHECK(o.pose().yaw == doctest::Approx(kPi / 2));
  // sideways (a holonomic base): +vy is to the body's left, here -x
  o.move_by(Twist2d{0.0f, 0.5f, 0.0f});
  CHECK(o.pose().x == doctest::Approx(0.5));
  // a velocity over a time step
  o.reset();
  o.integrate(Twist2d{0.5f, 0.0f, 0.0f}, 4.0);
  CHECK(o.pose().x == doctest::Approx(2.0));
}

TEST_CASE("PlanarOdometry: an arc is exact whatever the step") {
  // radius 2 m: 1 m/s, 0.5 rad/s; a quarter circle takes pi seconds
  const Twist2d v{1.0f, 0.0f, 0.5f};
  for (int steps : {1, 3, 1000}) {
    PlanarOdometry o;
    for (int i = 0; i < steps; i++) {
      o.integrate(v, kPi / steps);
    }
    CAPTURE(steps);
    CHECK(o.pose().x == doctest::Approx(2.0).epsilon(1e-6));
    CHECK(o.pose().y == doctest::Approx(2.0).epsilon(1e-6));
    CHECK(o.pose().yaw == doctest::Approx(kPi / 2).epsilon(1e-6));
  }
  // a full circle closes, and the yaw wraps
  PlanarOdometry o;
  for (int i = 0; i < 400; i++) {
    o.integrate(v, 4.0 * kPi / 400);
  }
  CHECK(std::abs(o.pose().x) < 1e-5);
  CHECK(std::abs(o.pose().y) < 1e-5);
  CHECK(std::abs(o.pose().yaw) < 1e-5);
}

TEST_CASE("DiffDriveOdometry: from motor angles") {
  auto cfg = chair();
  DiffDriveOdometry odo(cfg);
  DiffDriveKinematics k(cfg);
  // drive 1 m straight: each motor turns 18 / 0.17 rad (the right one negatively)
  const double turn = 18.0 / 0.17;
  odo.update(100.0, -50.0); // first update: only records
  CHECK(odo.pose() == Pose2d{});
  odo.update(100.0 + turn, -50.0 - turn);
  CHECK(odo.pose().x == doctest::Approx(1.0));
  CHECK(odo.pose().y == doctest::Approx(0.0));
  // a controller reboot: its angle restarts near zero; resync drops the jump
  odo.resync();
  odo.update(0.0, 0.0);
  CHECK(odo.pose().x == doctest::Approx(1.0));
  // half a turn in place: the wheels move pi * track / 2 each way
  const double spin = kPi * 0.28 / 0.17 * 18.0;
  odo.update(-spin, -spin);
  CHECK(std::abs(odo.pose().yaw) == doctest::Approx(kPi));
  CHECK(odo.pose().x == doctest::Approx(1.0));
  CHECK(odo.velocity(k.motor_speeds({0.3f, 0.0f, 0.2f})).vx == doctest::Approx(0.3f));
  odo.reset();
  CHECK(odo.pose() == Pose2d{});
}

// a kiwi drive: three omni wheels 120 degrees apart, each pushing tangentially
static OmniDriveKinematics<3>::Config kiwi() {
  OmniDriveKinematics<3>::Config c;
  for (int i = 0; i < 3; i++) {
    const float a = static_cast<float>(i * 2.0 * kPi / 3.0);
    c.wheels[i] = {.x = 0.2f * std::cos(a),
                   .y = 0.2f * std::sin(a),
                   .roll_direction = a + static_cast<float>(kPi / 2),
                   .radius = 0.05f};
  }
  return c;
}

// four omni wheels at the corners of a 0.6 x 0.5 m base, rolling at 45 degrees ("X" layout)
static OmniDriveKinematics<4>::Config x_layout() {
  OmniDriveKinematics<4>::Config c;
  const float d = static_cast<float>(kPi / 4);
  c.wheels[0] = {.x = 0.3f, .y = 0.25f, .roll_direction = -d, .radius = 0.1f, .gear_ratio = 10.0f};
  c.wheels[1] = {.x = 0.3f, .y = -0.25f, .roll_direction = d, .radius = 0.1f, .gear_ratio = 10.0f};
  c.wheels[2] = {.x = -0.3f, .y = 0.25f, .roll_direction = d, .radius = 0.1f, .gear_ratio = 10.0f};
  c.wheels[3] = {.x = -0.3f,
                 .y = -0.25f,
                 .roll_direction = -d,
                 .radius = 0.1f,
                 .gear_ratio = 10.0f,
                 .invert = true};
  return c;
}

TEST_CASE("OmniDriveKinematics: round trips on kiwi and X layouts") {
  OmniDriveKinematics<3> k3(kiwi());
  OmniDriveKinematics<4> k4(x_layout());
  REQUIRE(k3.is_full_rank());
  REQUIRE(k4.is_full_rank());
  for (Twist2d t : {Twist2d{0.5f, 0.0f, 0.0f}, Twist2d{0.0f, -0.4f, 0.0f},
                    Twist2d{0.0f, 0.0f, 1.0f}, Twist2d{0.3f, 0.2f, -0.7f}}) {
    CAPTURE(t);
    auto e3 = k3.estimate(k3.motor_speeds(t));
    CHECK(e3.twist.vx == doctest::Approx(t.vx).epsilon(1e-5));
    CHECK(e3.twist.vy == doctest::Approx(t.vy).epsilon(1e-5));
    CHECK(e3.twist.wz == doctest::Approx(t.wz).epsilon(1e-5));
    CHECK(e3.residual < 1e-5f);
    auto e4 = k4.estimate(k4.motor_speeds(t));
    CHECK(e4.twist.vx == doctest::Approx(t.vx).epsilon(1e-5));
    CHECK(e4.twist.vy == doctest::Approx(t.vy).epsilon(1e-5));
    CHECK(e4.twist.wz == doctest::Approx(t.wz).epsilon(1e-5));
    CHECK(e4.residual < 1e-5f);
  }
  // a wheel's speed is the body velocity at its contact point along its roll
  // direction: driving straight ahead, the front-left X wheel (rolling at -45
  // degrees) turns at cos(45) of the speed, over its radius, times its gearing
  auto m = k4.motor_speeds({1.0f, 0.0f, 0.0f});
  CHECK(m[0] == doctest::Approx(std::cos(kPi / 4) / 0.1 * 10.0));
  CHECK(m[3] == doctest::Approx(-std::cos(kPi / 4) / 0.1 * 10.0)); // inverted
}

TEST_CASE("OmniDriveKinematics: slip shows in the residual") {
  OmniDriveKinematics<4> k(x_layout());
  auto m = k.motor_speeds({0.5f, 0.0f, 0.0f});
  m[2] *= 1.2f; // one wheel spinning 20 % fast
  auto e = k.estimate(m);
  CHECK(e.residual > 0.01f);
  CHECK(e.twist.vx == doctest::Approx(0.5f).epsilon(0.1)); // still about right
}

TEST_CASE("OmniDriveKinematics: layouts that cannot move every way") {
  // every wheel pushing forward: no sideways motion
  OmniDriveKinematics<3>::Config parallel;
  for (int i = 0; i < 3; i++) {
    parallel.wheels[i] = {.x = 0.0f, .y = 0.3f * (i - 1), .roll_direction = 0.0f, .radius = 0.1f};
  }
  OmniDriveKinematics<3> p(parallel);
  CHECK(p.is_valid());
  CHECK_FALSE(p.is_full_rank());
  CHECK(p.twist({1.0f, 1.0f, 1.0f}) == Twist2d{});
  // every roll direction through the origin: no turning
  OmniDriveKinematics<3>::Config radial = kiwi();
  for (auto &w : radial.wheels) {
    w.roll_direction = std::atan2(w.y, w.x);
  }
  CHECK_FALSE(OmniDriveKinematics<3>(radial).is_full_rank());
  // a bad radius
  auto bad = kiwi();
  bad.wheels[1].radius = -1.0f;
  OmniDriveKinematics<3> b(bad);
  CHECK_FALSE(b.is_valid());
  CHECK(b.motor_speeds({1.0f, 0.0f, 0.0f}) == OmniDriveKinematics<3>::MotorSpeeds{});
}

TEST_CASE("OmniDriveKinematics: a motor speed limit keeps the direction") {
  auto cfg = x_layout();
  cfg.max_motor_speed = 40.0f;
  OmniDriveKinematics<4> k(cfg);
  Twist2d wanted{0.6f, 0.3f, 0.4f};
  auto m = k.motor_speeds(wanted);
  const float peak = std::accumulate(m.begin(), m.end(), 0.0f,
                                     [](float acc, float v) { return std::max(acc, std::abs(v)); });
  CHECK(peak == doctest::Approx(40.0f));
  Twist2d got = k.twist(m);
  CHECK(got.vy / got.vx == doctest::Approx(wanted.vy / wanted.vx));
  CHECK(got.wz / got.vx == doctest::Approx(wanted.wz / wanted.vx));
}

TEST_CASE("OmniDriveKinematics: odometry from motor turns") {
  OmniDriveKinematics<3> k(kiwi());
  PlanarOdometry o;
  // 1 m sideways (left) in 100 steps
  auto per_step = k.motor_speeds({0.0f, 0.01f, 0.0f});
  for (int i = 0; i < 100; i++) {
    o.move_by(k.displacement({per_step[0], per_step[1], per_step[2]}));
  }
  CHECK(o.pose().x == doctest::Approx(0.0).epsilon(1e-5));
  CHECK(o.pose().y == doctest::Approx(1.0).epsilon(1e-5));
}

TEST_CASE("DiffDriveOdometry: a quarter turn left is +pi/2") {
  DiffDriveOdometry odo(chair());
  // turning left in place: the left wheel backward, the right forward, each by
  // a quarter of the circle of the track's radius; the right motor is inverted
  const double q = (kPi / 2) * 0.28 / 0.17 * 18.0;
  odo.update(0.0, 0.0);
  odo.update(-q, -q);
  CHECK(odo.pose().yaw == doctest::Approx(kPi / 2).epsilon(1e-6));
  CHECK(std::abs(odo.pose().x) < 1e-9);
  CHECK(std::abs(odo.pose().y) < 1e-9);
  // and back to the right
  odo.update(0.0, 0.0);
  CHECK(std::abs(odo.pose().yaw) < 1e-9);
}

TEST_CASE("DiffDriveOdometry: angles that are not finite are ignored") {
  DiffDriveOdometry odo(chair());
  odo.update(0.0, 0.0);
  odo.update(NAN, 1.0);
  CHECK(odo.pose() == Pose2d{});
  odo.update(1.0, INFINITY);
  CHECK(odo.pose() == Pose2d{});
  odo.resync();
  odo.update(0.0, 0.0);
  const double turn = 18.0 / 0.17; // 1 m
  odo.update(turn, -turn);
  CHECK(odo.pose().x == doctest::Approx(1.0));
  CHECK(std::isfinite(odo.pose().y));
  CHECK(std::isfinite(odo.pose().yaw));
  // a bad sample between two good ones: the next good one measures from the last good one
  odo.update(NAN, NAN);
  odo.update(2 * turn, -2 * turn);
  CHECK(odo.pose().x == doctest::Approx(2.0));
}

TEST_CASE("DiffDriveOdometry: a jump past max_step_angle is a resync") {
  const double turn = 18.0 / 0.17; // 1 m
  DiffDriveOdometry odo({.kinematics = chair(), .max_step_angle = 2 * turn});
  odo.update(0.0, 0.0);
  odo.update(turn, -turn);
  CHECK(odo.pose().x == doctest::Approx(1.0));
  // the left motor's multiturn count wraps: taken as a restart, not a move
  odo.update(turn - 65536.0, -turn);
  CHECK(odo.pose().x == doctest::Approx(1.0));
  odo.update(2 * turn - 65536.0, -2 * turn);
  CHECK(odo.pose().x == doctest::Approx(2.0));
}

TEST_CASE("PlanarOdometry: steps that are not finite, and wrapped starting yaws") {
  PlanarOdometry o(Pose2d{1.0, 2.0, 3 * kPi / 2});
  CHECK(o.pose().yaw == doctest::Approx(-kPi / 2));
  o.move_by(Twist2d{NAN, 0.0f, 0.0f});
  o.move_by(Twist2d{1.0f, 0.0f, INFINITY});
  o.integrate(Twist2d{1.0f, 0.0f, 0.0f}, NAN);
  CHECK(o.pose().x == 1.0);
  CHECK(o.pose().y == 2.0);
  o.move_by(Twist2d{1.0f, 0.0f, 0.0f});
  CHECK(o.pose().y == doctest::Approx(1.0)); // facing -y
  o.reset(Pose2d{0.0, 0.0, 7.0});
  CHECK(o.pose().yaw == doctest::Approx(7.0 - 2 * kPi));
}

TEST_CASE("desaturate: a speed that is not finite stops the motors") {
  using M = DiffDriveKinematics::MotorSpeeds;
  for (float limit : {10.0f, 0.0f}) {
    CHECK(DiffDriveKinematics::desaturate(M{100.0f, NAN}, limit) == M{});
    CHECK(DiffDriveKinematics::desaturate(M{NAN, 100.0f}, limit) == M{});
    CHECK(DiffDriveKinematics::desaturate(M{INFINITY, 1.0f}, limit) == M{});
    using O = OmniDriveKinematics<3>;
    CHECK(O::desaturate({1.0f, NAN, 100.0f}, limit) == O::MotorSpeeds{});
    CHECK(O::desaturate({-INFINITY, 1.0f, 2.0f}, limit) == O::MotorSpeeds{});
  }
  DiffDriveKinematics k(chair());
  CHECK(k.motor_speeds({NAN, 0.0f, 0.0f}) == M{});
  OmniDriveKinematics<3> k3(kiwi());
  CHECK(k3.motor_speeds({0.0f, 0.0f, NAN}) == OmniDriveKinematics<3>::MotorSpeeds{});
}

TEST_CASE("OmniDriveKinematics: absolute wheel speeds, not just round trips") {
  // kiwi: wheels at 0, 120 and 240 degrees, 0.2 m out, rolling tangentially (CCW)
  OmniDriveKinematics<3> k(kiwi());
  // turning CCW at 1 rad/s, every contact point moves 0.2 m/s along its roll direction
  for (float m : k.motor_speeds({0.0f, 0.0f, 1.0f})) {
    CHECK(m == doctest::Approx(0.2 / 0.05).epsilon(1e-6));
  }
  // forward at 0.3 m/s: the wheel at 0 deg rolls across it; the others at -+cos(30)
  auto f = k.motor_speeds({0.3f, 0.0f, 0.0f});
  CHECK(std::abs(f[0]) < 1e-6f);
  CHECK(f[1] == doctest::Approx(-0.3 * std::sin(2 * kPi / 3) / 0.05).epsilon(1e-6));
  CHECK(f[2] == doctest::Approx(0.3 * std::sin(2 * kPi / 3) / 0.05).epsilon(1e-6));
  // and a quarter turn from the motors' turns is +pi/2
  PlanarOdometry o;
  const auto q = k.motor_speeds({0.0f, 0.0f, static_cast<float>(kPi / 2)});
  o.move_by(k.displacement({q[0], q[1], q[2]}));
  CHECK(o.pose().yaw == doctest::Approx(kPi / 2).epsilon(1e-6));
}

TEST_CASE("OmniDriveKinematics: mecanum against the closed form") {
  // an X layout of mecanum wheels with 45 degree rollers: r = 0.05 m, the wheels
  // lx = 0.2 m ahead or behind and ly = 0.15 m beside the centre. Each pushes
  // along heading -+45 degrees, with the effective radius r cos(45 degrees).
  const double r = 0.05, lx = 0.2, ly = 0.15;
  const float d = static_cast<float>(kPi / 4);
  const float re = static_cast<float>(r * std::cos(kPi / 4));
  OmniDriveKinematics<4>::Config c;
  c.wheels[0] = {.x = float(lx), .y = float(ly), .roll_direction = -d, .radius = re};   // FL
  c.wheels[1] = {.x = float(lx), .y = float(-ly), .roll_direction = d, .radius = re};   // FR
  c.wheels[2] = {.x = float(-lx), .y = float(ly), .roll_direction = d, .radius = re};   // RL
  c.wheels[3] = {.x = float(-lx), .y = float(-ly), .roll_direction = -d, .radius = re}; // RR
  OmniDriveKinematics<4> k(c);
  REQUIRE(k.is_full_rank());
  const double vx = 0.7, vy = 0.3, wz = 0.5;
  const double closed[4] = {(vx - vy - (lx + ly) * wz) / r, (vx + vy + (lx + ly) * wz) / r,
                            (vx + vy - (lx + ly) * wz) / r, (vx - vy + (lx + ly) * wz) / r};
  CHECK(closed[0] == doctest::Approx(4.5));
  CHECK(closed[1] == doctest::Approx(23.5));
  CHECK(closed[2] == doctest::Approx(16.5));
  CHECK(closed[3] == doctest::Approx(11.5));
  auto m = k.motor_speeds({float(vx), float(vy), float(wz)});
  for (int i = 0; i < 4; i++) {
    CAPTURE(i);
    CHECK(m[i] == doctest::Approx(closed[i]).epsilon(1e-6));
  }
  auto t = k.twist(m);
  CHECK(t.vx == doctest::Approx(vx).epsilon(1e-6));
  CHECK(t.vy == doctest::Approx(vy).epsilon(1e-6));
  CHECK(t.wz == doctest::Approx(wz).epsilon(1e-6));
}

TEST_CASE("OmniDriveKinematics: displacement stays in double") {
  // a kiwi whose origin is 100 m from its wheels: badly conditioned, so the
  // float rounding of motor speeds shows in estimate(), but displacement() of
  // double turns recovers the motion
  auto c = kiwi();
  for (auto &w : c.wheels) {
    w.x += 100.0f;
  }
  OmniDriveKinematics<3> k(c);
  REQUIRE(k.is_full_rank());
  const double vx = 0.1, vy = 0.2, wz = 0.3;
  std::array<double, 3> turns{};
  for (int i = 0; i < 3; i++) {
    const auto &w = c.wheels[i];
    const double th = w.roll_direction, x = w.x, y = w.y;
    turns[i] = (std::cos(th) * (vx - wz * y) + std::sin(th) * (vy + wz * x)) / w.radius;
  }
  auto t = k.displacement(turns);
  CHECK(t.vx == doctest::Approx(vx).epsilon(1e-6));
  CHECK(t.vy == doctest::Approx(vy).epsilon(1e-6));
  CHECK(t.wz == doctest::Approx(wz).epsilon(1e-6));
  CHECK(k.displacement({NAN, 0.0, 0.0}) == Twist2d{});
}

TEST_CASE("OmniDriveKinematics: float speeds agree with the double model") {
  // motor_speeds() and estimate() multiply by float matrices worked out once
  // in double: they stay within a few float epsilons of the model in double
  const auto c = x_layout();
  OmniDriveKinematics<4> k(c);
  for (int n = 0; n < 200; n++) {
    CAPTURE(n);
    const double vx = std::sin(1.3 * n), vy = std::cos(0.7 * n), wz = 2.0 * std::sin(2.1 * n + 1);
    const auto m =
        k.motor_speeds({static_cast<float>(vx), static_cast<float>(vy), static_cast<float>(wz)});
    for (int i = 0; i < 4; i++) {
      const auto &w = c.wheels[i];
      const double th = w.roll_direction, x = w.x, y = w.y;
      const double speed = (std::cos(th) * (vx - wz * y) + std::sin(th) * (vy + wz * x)) /
                           w.radius * w.gear_ratio * (w.invert ? -1 : 1);
      CHECK(std::abs(m[i] - speed) < 1e-4); // speeds up to about 150 rad/s
    }
    const auto e = k.estimate(m);
    CHECK(std::abs(e.twist.vx - vx) < 1e-6);
    CHECK(std::abs(e.twist.vy - vy) < 1e-6);
    CHECK(std::abs(e.twist.wz - wz) < 2e-6);
    CHECK(e.residual < 1e-6f);
    // the same fit as displacement()'s, in double
    const auto d = k.displacement({m[0], m[1], m[2], m[3]});
    CHECK(e.twist.is_near(d, 2e-6f));
  }
  CHECK(k.estimate({INFINITY, 0.0f, 0.0f, 0.0f}).twist == Twist2d{});
  CHECK(k.motor_speeds({0.0f, NAN, 0.0f}) == OmniDriveKinematics<4>::MotorSpeeds{});
}

TEST_CASE("Non-finite input: diff and omni agree, and a start pose that is not a number") {
  DiffDriveKinematics k(chair());
  CHECK(k.twist({NAN, 1.0f}) == Twist2d{});
  CHECK(k.twist({1.0f, INFINITY}) == Twist2d{});
  CHECK(k.displacement(NAN, 0.0) == Twist2d{});
  OmniDriveKinematics<3> k3(kiwi());
  CHECK(k3.twist({NAN, 1.0f, 1.0f}) == Twist2d{});
  PlanarOdometry o(Pose2d{NAN, 1.0, 0.0});
  CHECK(o.pose() == Pose2d{});
  o.reset(Pose2d{1.0, 2.0, INFINITY});
  CHECK(o.pose() == Pose2d{});
  o.reset(Pose2d{1.0, 2.0, 0.5});
  CHECK(o.pose() == Pose2d{1.0, 2.0, 0.5});
  // the Config constructor and the kinematics-only one agree
  DiffDriveOdometry a(chair()), b(DiffDriveOdometry::Config{.kinematics = chair()});
  a.update(0, 0);
  b.update(0, 0);
  CHECK(a.update(100, -100) == b.update(100, -100));
}

TEST_CASE("OmniDriveKinematics: parallel lines of action are not full rank, whatever their signs") {
  // float angles of pi and -pi/2: their sines and cosines are not quite 0, so
  // the lines are parallel only to float precision
  for (auto dirs : {std::array<float, 3>{static_cast<float>(kPi / 2), static_cast<float>(-kPi / 2),
                                         static_cast<float>(kPi / 2)},
                    std::array<float, 3>{0.0f, static_cast<float>(kPi), static_cast<float>(kPi)}}) {
    OmniDriveKinematics<3>::Config c;
    const float xs[3] = {-0.2f, 0.0f, 0.2f};
    for (int i = 0; i < 3; i++) {
      c.wheels[i] = {.x = xs[i], .y = 0.1f, .roll_direction = dirs[i], .radius = 0.05f};
    }
    OmniDriveKinematics<3> k(c);
    CAPTURE(dirs[0]);
    CHECK(k.is_valid());
    CHECK_FALSE(k.is_full_rank());
    CHECK(k.twist({1.0f, 1.0f, 1.0f}) == Twist2d{});
    CHECK(k.displacement({1.0, 2.0, 3.0}) == Twist2d{});
  }
}

TEST_CASE("OmniDriveKinematics: the residual is the rms of the wheels' disagreement") {
  // a mecanum X (45 degree rollers): the wheels' ground speeds always satisfy
  // FL + FR - RL - RR = 0, so slip of d on one wheel leaves d / 2 along
  // (1, 1, -1, -1) / 2: d / 4 on each wheel, rms d / 4
  const float d = static_cast<float>(kPi / 4);
  const float re = static_cast<float>(0.05 * std::cos(kPi / 4));
  OmniDriveKinematics<4>::Config c;
  c.wheels[0] = {.x = 0.2f, .y = 0.15f, .roll_direction = -d, .radius = re};
  c.wheels[1] = {.x = 0.2f, .y = -0.15f, .roll_direction = d, .radius = re};
  c.wheels[2] = {.x = -0.2f, .y = 0.15f, .roll_direction = d, .radius = re};
  c.wheels[3] = {.x = -0.2f, .y = -0.15f, .roll_direction = -d, .radius = re};
  OmniDriveKinematics<4> k(c);
  auto m = k.motor_speeds({0.5f, 0.2f, 0.3f});
  CHECK(k.estimate(m).residual < 1e-6f);
  m[0] += 2.0f; // rad/s of slip on the front-left wheel: 2 * re m/s on the ground
  CHECK(k.estimate(m).residual == doctest::Approx(2.0 * re / 4).epsilon(1e-5));
}

TEST_CASE("DiffDriveKinematics: a mirrored left motor") {
  // the left motor mirrored instead of the right
  DiffDriveKinematics k({.wheel_radius = 0.17f,
                         .track_width = 0.56f,
                         .gear_ratio = 18.0f,
                         .invert_left = true,
                         .invert_right = false});
  auto fwd = k.motor_speeds({1.0f, 0.0f, 0.0f});
  CHECK(fwd.left == doctest::Approx(-18.0 / 0.17));
  CHECK(fwd.right == doctest::Approx(18.0 / 0.17));
  auto t = k.twist(k.motor_speeds({0.4f, 0.0f, 0.5f}));
  CHECK(t.vx == doctest::Approx(0.4));
  CHECK(t.wz == doctest::Approx(0.5));
  auto step = k.displacement(-18.0 / 0.17, 18.0 / 0.17); // 1 m forward
  CHECK(step.vx == doctest::Approx(1.0));
  CHECK(std::abs(step.wz) < 1e-6f);
}

TEST_CASE("PlanarOdometry: moving sideways while turning") {
  // body velocity (0, 0.5, 0.5) for pi s: a quarter circle of radius 1 about
  // (-1, 0): x = (cos(t / 2) - 1), y = sin(t / 2)
  PlanarOdometry one;
  one.integrate(Twist2d{0.0f, 0.5f, 0.5f}, kPi);
  PlanarOdometry many;
  for (int i = 0; i < 1000; i++) {
    many.integrate(Twist2d{0.0f, 0.5f, 0.5f}, kPi / 1000);
  }
  for (const auto &o : {one, many}) {
    CHECK(o.pose().x == doctest::Approx(-1.0).epsilon(1e-6));
    CHECK(o.pose().y == doctest::Approx(1.0).epsilon(1e-6));
    CHECK(o.pose().yaw == doctest::Approx(kPi / 2).epsilon(1e-6));
  }
  // and a small turn keeps its sideways drift (the chord's precision)
  PlanarOdometry tiny;
  tiny.move_by(Twist2d{1.0f, 0.0f, 1e-7f});
  CHECK(tiny.pose().y == doctest::Approx(0.5e-7).epsilon(1e-6));
}

TEST_CASE("DiffDriveOdometry: reset keeps the recorded angles") {
  DiffDriveOdometry odo(chair());
  const double turn = 18.0 / 0.17; // 1 m
  odo.update(0.0, 0.0);
  odo.update(turn, -turn);
  odo.reset();
  CHECK(odo.pose() == Pose2d{});
  odo.update(2 * turn, -2 * turn); // 1 m since the reset, not 2
  CHECK(odo.pose().x == doctest::Approx(1.0));
}

TEST_CASE("desaturate never passes the limit") {
  // scaling can round the peak a hair over the limit; it is clamped
  auto m = DiffDriveKinematics::desaturate({-737.936279f, -597.923096f}, 479.56424f);
  CHECK(std::abs(m.left) <= 479.56424f);
  CHECK(std::abs(m.right) <= 479.56424f);
  std::mt19937 rng(3);
  std::uniform_real_distribution<float> u(-1000.0f, 1000.0f), lim(1.0f, 500.0f);
  for (int i = 0; i < 10000; i++) {
    const float l = lim(rng);
    auto d = DiffDriveKinematics::desaturate({u(rng), u(rng)}, l);
    CHECK(std::abs(d.left) <= l);
    CHECK(std::abs(d.right) <= l);
    auto o = OmniDriveKinematics<3>::desaturate({u(rng), u(rng), u(rng)}, l);
    CHECK(std::all_of(o.begin(), o.end(), [l](float v) { return std::abs(v) <= l; }));
  }
  // a NaN sideways velocity is not a number either
  DiffDriveKinematics k(chair());
  CHECK(k.motor_speeds({1.0f, NAN, 0.0f}) == DiffDriveKinematics::MotorSpeeds{});
}

TEST_CASE("Braced and default construction") {
  // a braced list picks DiffDriveOdometry's Config constructor; PlanarOdometry
  // defaults from {}
  DiffDriveOdometry odo({.kinematics = chair(), .max_step_angle = 10.0});
  CHECK(odo.kinematics().is_valid());
  PlanarOdometry p = {};
  CHECK(p.pose() == Pose2d{});
  std::array<PlanarOdometry, 2> two{};
  CHECK(two[1].pose() == Pose2d{});
}

TEST_CASE("formatters") {
  CHECK(fmt::format("{}", Twist2d{1.0f, 0.0f, -0.5f}) ==
        "Twist2d {vx: 1 m/s, vy: 0 m/s, wz: -0.5 rad/s}");
  CHECK(fmt::format("{}", Pose2d{1.0, 2.0, 0.5}) == "Pose2d {x: 1 m, y: 2 m, yaw: 0.5 rad}");
  CHECK(wrap_angle(3 * kPi / 2) == doctest::Approx(-kPi / 2));
}
