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
  o.integrate(Twist2d{1.0f, 0.0f, 0.0f});
  CHECK(o.pose().x == doctest::Approx(1.0));
  // a quarter turn in place, then forward: along +y
  o.integrate(Twist2d{0.0f, 0.0f, static_cast<float>(kPi / 2)});
  o.integrate(Twist2d{2.0f, 0.0f, 0.0f});
  CHECK(o.pose().x == doctest::Approx(1.0));
  CHECK(o.pose().y == doctest::Approx(2.0));
  CHECK(o.pose().yaw == doctest::Approx(kPi / 2));
  // sideways (a holonomic base): +vy is to the body's left, here -x
  o.integrate(Twist2d{0.0f, 0.5f, 0.0f});
  CHECK(o.pose().x == doctest::Approx(0.5));
  // a velocity over a time step
  o.reset();
  o.integrate(Twist2d{0.5f, 0.0f, 0.0f}, 4.0);
  CHECK(o.pose().x == doctest::Approx(2.0));
  CHECK(o.pose() == o.pose());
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
  for (Twist2d t : {Twist2d{0.5f, 0.0f, 0.0f}, Twist2d{0.0f, -0.4f, 0.0f}, Twist2d{0.0f, 0.0f, 1.0f},
                    Twist2d{0.3f, 0.2f, -0.7f}}) {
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
    o.integrate(k.displacement({per_step[0], per_step[1], per_step[2]}));
  }
  CHECK(o.pose().x == doctest::Approx(0.0).epsilon(1e-5));
  CHECK(o.pose().y == doctest::Approx(1.0).epsilon(1e-5));
}

TEST_CASE("formatters") {
  CHECK(fmt::format("{}", Twist2d{1.0f, 0.0f, -0.5f}) ==
        "Twist2d {vx: 1 m/s, vy: 0 m/s, wz: -0.5 rad/s}");
  CHECK(fmt::format("{}", Pose2d{1.0, 2.0, 0.5}) == "Pose2d {x: 1 m, y: 2 m, yaw: 0.5 rad}");
  CHECK(wrap_angle(3 * kPi / 2) == doctest::Approx(-kPi / 2));
}
