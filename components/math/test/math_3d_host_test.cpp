// Host-buildable unit tests for espp's 3D math: Vector3d (vector3d.hpp) and
// Quaternion (quaternion.hpp). No ESP-IDF headers required.
//
// From the repository root:
//   ./run_host_tests.sh math_3d_host_test

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>
#include <random>

#include <doctest/doctest.h>

#include "format.hpp"
#include "quaternion.hpp"
#include "vector2d.hpp"
#include "vector3d.hpp"

using espp::Quaternion;
using espp::Vector3d;
using Q = espp::Quaternionf64;
using V = espp::Vector3f64;

static constexpr double kPi = std::numbers::pi;
static constexpr double kTol = 1e-12;

// doctest's default Approx allows about 1.2e-5: in double, hold results to 1e-12.
static doctest::Approx approx(double v) { return doctest::Approx(v).epsilon(1e-12); }

TEST_CASE_TEMPLATE("Vector3d basics", T, float, double) {
  Vector3d<T> a(1, 2, 3);
  Vector3d<T> b(4, -5, 6);
  CHECK(a.x() == 1);
  CHECK(a[1] == 2);
  CHECK(a.z() == 3);
  CHECK(a + b == Vector3d<T>(5, -3, 9));
  CHECK(a - b == Vector3d<T>(-3, 7, -3));
  CHECK(-a == Vector3d<T>(-1, -2, -3));
  CHECK(a * T(2) == Vector3d<T>(2, 4, 6));
  CHECK(T(2) * a == Vector3d<T>(2, 4, 6));
  CHECK(a / T(2) == Vector3d<T>(T(0.5), 1, T(1.5)));
  CHECK(a / T(0) == a); // division by zero leaves the vector unchanged
  CHECK(a.dot(b) == T(4 - 10 + 18));
  CHECK(a.scaled(b) == Vector3d<T>(4, -10, 18));
  CHECK(a.magnitude_squared() == T(14));
  CHECK(a.magnitude() ==
        doctest::Approx(std::sqrt(14.0)).epsilon(std::numeric_limits<T>::epsilon() * 4));

  Vector3d<T> c = a;
  c += b;
  c -= a;
  CHECK(c == b);
  c *= T(3);
  c /= T(3);
  CHECK(c.is_near(b, T(1e-6)));
  c.x(7);
  c[2] = 9;
  CHECK(c == Vector3d<T>(7, -5, 9));
  CHECK(c.to_array() == std::array<T, 3>{7, -5, 9});
}

TEST_CASE("Vector3d cross product is right-handed") {
  CHECK(V::unit_x().cross(V::unit_y()) == V::unit_z());
  CHECK(V::unit_y().cross(V::unit_z()) == V::unit_x());
  CHECK(V::unit_z().cross(V::unit_x()) == V::unit_y());
  CHECK(V::unit_y().cross(V::unit_x()) == -V::unit_z());
  V a(1, 2, 3), b(-2, 0.5, 4);
  V c = a.cross(b);
  CHECK(c.dot(a) == approx(0.0));
  CHECK(c.dot(b) == approx(0.0));
}

TEST_CASE("Vector3d normalization, angles and projection") {
  CHECK(V(3, 0, 4).normalized().is_near(V(0.6, 0, 0.8), kTol));
  CHECK(V::zero().normalized() == V::zero());
  V n(0, -2, 0);
  n.normalize();
  CHECK(n == V(0, -1, 0));

  CHECK(V::unit_x().angle(V::unit_y()) == approx(kPi / 2));
  CHECK(V::unit_x().angle(-V::unit_x()) == approx(kPi));
  CHECK(V(1, 1, 0).angle(V(1, 0, 0)) == approx(kPi / 4));
  CHECK(V::unit_x().angle(V::zero()) == 0.0);
  // nearly parallel: atan2 keeps the small angle (acos of the dot would not)
  CHECK(std::abs(V(1, 0, 0).angle(V(1, 1e-9, 0)) / 1e-9 - 1) < 1e-6); // relative

  CHECK(V(2, 3, 4).projected_onto(V(0, 0, 10)) == V(0, 0, 4));
  CHECK(V(2, 3, 4).projected_onto(V::zero()) == V::zero());
  CHECK(V(1, 2, 3).distance(V(1, 2, 5)) == approx(2.0));
}

TEST_CASE("Vector3d formats") { CHECK(fmt::format("{}", espp::Vector3i(1, -2, 3)) == "(1,-2,3)"); }

TEST_CASE("Quaternion identity and axis-angle") {
  Q id = Q::identity();
  V v(1, 2, 3);
  CHECK(id.rotate(v) == v);
  CHECK(Q().w() == 1.0);

  // a quarter turn about z takes x to y (counter-clockwise looking down z)
  Q qz = Q::from_axis_angle(V::unit_z(), kPi / 2);
  CHECK(qz.rotate(V::unit_x()).is_near(V::unit_y(), kTol));
  CHECK(qz.rotate(V::unit_y()).is_near(-V::unit_x(), kTol));
  CHECK(qz.rotate(V::unit_z()).is_near(V::unit_z(), kTol));
  // about x takes y to z; about y takes z to x
  CHECK(Q::from_axis_angle(V::unit_x(), kPi / 2).rotate(V::unit_y()).is_near(V::unit_z(), kTol));
  CHECK(Q::from_axis_angle(V::unit_y(), kPi / 2).rotate(V::unit_z()).is_near(V::unit_x(), kTol));
  // the axis need not be unit length; a zero axis is the identity
  CHECK(Q::from_axis_angle(V(0, 0, 5), kPi / 2).is_near(qz, kTol));
  CHECK(Q::from_axis_angle(V::zero(), 1.0) == Q::identity());

  auto aa = qz.to_axis_angle();
  CHECK(aa.axis.is_near(V::unit_z(), kTol));
  CHECK(aa.angle == approx(kPi / 2));
  // -q is the same rotation: the axis-angle takes the shorter way
  auto aa2 = (-qz).to_axis_angle();
  CHECK(aa2.axis.is_near(V::unit_z(), kTol));
  CHECK(aa2.angle == approx(kPi / 2));
  CHECK(Q::identity().to_axis_angle().angle == 0.0);
  CHECK(qz.to_rotation_vector().is_near(V(0, 0, kPi / 2), kTol));
  CHECK(Q::from_rotation_vector(V(0, 0, kPi / 2)).is_near(qz, kTol));
  CHECK(Q::from_rotation_vector(V(1e-20, 0, 0)).angle_to(Q::identity()) < 1e-15);
}

TEST_CASE("Quaternion composition applies the right operand first") {
  Q a = Q::from_axis_angle(V::unit_z(), kPi / 2);
  Q b = Q::from_axis_angle(V::unit_x(), kPi / 2);
  V v(0.3, -1.2, 2.5);
  CHECK((a * b).rotate(v).is_near(a.rotate(b.rotate(v)), kTol));
  CHECK((a * v).is_near(a.rotate(v), kTol));
  Q c = a;
  c *= b;
  CHECK(c.is_near(a * b, kTol));
  // inverse and conjugate undo the rotation
  CHECK((a * a.conjugate()).is_near(Q::identity(), kTol));
  CHECK(a.inverse().rotate(a.rotate(v)).is_near(v, kTol));
  Q scaled(2, 0, 0, 0);
  CHECK((scaled * scaled.inverse()).is_near(Q::identity(), kTol));
}

TEST_CASE("Quaternion Euler angles follow ROS (intrinsic Z-Y-X)") {
  // tf2's setRPY(0.1, 0.2, 0.3), computed by hand: yaw * pitch * roll
  double r = 0.1, p = 0.2, y = 0.3;
  Q expected = Q::from_axis_angle(V::unit_z(), y) * Q::from_axis_angle(V::unit_y(), p) *
               Q::from_axis_angle(V::unit_x(), r);
  Q q = Q::from_euler(r, p, y);
  CHECK(q.is_near(expected, kTol));
  auto e = q.to_euler();
  CHECK(e.roll == approx(r));
  CHECK(e.pitch == approx(p));
  CHECK(e.yaw == approx(y));
  CHECK(Q::from_euler(e).is_near(q, kTol));

  // pitch up (positive about y) turns the nose (x) down (-z), as REP-103 has it
  CHECK(Q::from_euler(0, 0.5, 0).rotate(V::unit_x()).z() < 0);

  // round trips over the whole range, away from gimbal lock
  std::mt19937 rng(42);
  std::uniform_real_distribution<double> angle(-kPi, kPi), half(-kPi / 2 + 0.01, kPi / 2 - 0.01);
  for (int i = 0; i < 500; ++i) {
    double rr = angle(rng), pp = half(rng), yy = angle(rng);
    auto back = Q::from_euler(rr, pp, yy).to_euler();
    CAPTURE(rr);
    CAPTURE(pp);
    CAPTURE(yy);
    CHECK(Q::from_euler(back).angle_to(Q::from_euler(rr, pp, yy)) < 1e-9);
    CHECK(back.pitch == approx(pp));
  }
}

TEST_CASE("Quaternion Euler angles at gimbal lock") {
  for (double sign : {1.0, -1.0}) {
    Q q = Q::from_euler(0.4, sign * kPi / 2, -0.7);
    auto e = q.to_euler();
    CHECK(e.pitch == approx(sign * kPi / 2));
    CHECK(e.roll == 0.0);
    // roll and yaw are not unique here, but the rotation is the same
    CHECK(Q::from_euler(e).angle_to(q) < 1e-14);
  }
}

TEST_CASE("Quaternion from two vectors") {
  V a(1, 2, 3), b(-3, 0.5, 2);
  Q q = Q::from_two_vectors(a, b);
  CHECK(q.rotate(a).normalized().is_near(b.normalized(), 1e-12));
  CHECK(q.norm() == approx(1.0));
  // the smallest rotation: its axis is perpendicular to both
  CHECK(q.to_axis_angle().axis.dot(a) == approx(0.0));
  CHECK(q.to_axis_angle().angle == approx(a.angle(b)));
  // the same direction: the identity
  CHECK(Q::from_two_vectors(a, a * 3.0).angle_to(Q::identity()) < 1e-15);
  // opposite directions: a half turn about a perpendicular axis
  for (V d : {V::unit_x(), V::unit_y(), V::unit_z(), V(1, 1, 1)}) {
    Q h = Q::from_two_vectors(d, -d);
    CHECK(h.rotate(d).normalized().is_near(-d.normalized(), 1e-12));
    CHECK(h.to_axis_angle().angle == approx(kPi));
  }
  CHECK(Q::from_two_vectors(V::zero(), a) == Q::identity());

  // tilt from gravity: a body pitched up 10 degrees reads gravity (its "down")
  // rotated the other way; the rotation from the measured down to the world's
  // down is the body's tilt (no yaw)
  Q body = Q::from_euler(0, 10 * kPi / 180, 0);
  V down_in_body = body.conjugate().rotate(-V::unit_z());
  Q tilt = Q::from_two_vectors(down_in_body, -V::unit_z());
  CHECK(tilt.angle_to(body) < 1e-12);
}

TEST_CASE("Quaternion swing-twist about up separates heading from tilt") {
  Q heading = Q::from_axis_angle(V::unit_z(), 1.1);
  Q lean = Q::from_axis_angle(V(1, -0.5, 0), 0.2);
  Q q = lean * heading;
  auto st = q.swing_twist(V::unit_z());
  CHECK(st.twist.angle_to(heading) < 1e-12);
  CHECK(st.swing.angle_to(lean) < 1e-12);
  CHECK((st.swing * st.twist).angle_to(q) < 1e-12);
  // the swing's axis is horizontal
  CHECK(st.swing.to_axis_angle().axis.z() == approx(0.0));
  // a half turn about a horizontal axis has no twist
  auto flip = Q::from_axis_angle(V::unit_x(), kPi).swing_twist(V::unit_z());
  CHECK(flip.twist == Q::identity());
}

TEST_CASE("Quaternion integrates a body rate") {
  // 0.5 rad/s about the body's z for 2 s, in 1 ms steps: a 1 rad turn
  Q q = Q::identity();
  for (int i = 0; i < 2000; ++i) {
    q = q.integrated(V(0, 0, 0.5), 0.001);
  }
  CHECK(q.angle_to(Q::from_axis_angle(V::unit_z(), 1.0)) < 1e-9);
  // a body rate turns about the BODY's axis: after a quarter turn about y, the
  // body's z is the world's +x, so a body-z rate turns about world x
  Q pitched = Q::from_axis_angle(V::unit_y(), kPi / 2);
  Q after = pitched.integrated(V(0, 0, 0.1), 1.0);
  CHECK((after * pitched.conjugate()).to_axis_angle().axis.is_near(V::unit_x(), 1e-9));
}

TEST_CASE("Quaternion slerp") {
  Q a = Q::identity();
  Q b = Q::from_axis_angle(V::unit_z(), 1.0);
  CHECK(Q::slerp(a, b, 0.0).angle_to(a) < 1e-12);
  CHECK(Q::slerp(a, b, 1.0).angle_to(b) < 1e-12);
  CHECK(Q::slerp(a, b, 0.25).angle_to(Q::from_axis_angle(V::unit_z(), 0.25)) < 1e-12);
  // the shorter way round, whatever b's sign
  CHECK(Q::slerp(a, -b, 0.5).angle_to(Q::from_axis_angle(V::unit_z(), 0.5)) < 1e-12);
  // nearly equal ends take the linear path and stay unit
  Q c = Q::from_axis_angle(V::unit_x(), 1e-9);
  CHECK(Q::slerp(a, c, 0.5).norm() == approx(1.0));
}

TEST_CASE_TEMPLATE("Quaternion: a NaN in any part is not the identity", T, float, double) {
  using R = espp::Quaternion<T>;
  const T nan = std::numeric_limits<T>::quiet_NaN();
  const auto lost = [](const R &q) {
    return std::isnan(q.w()) && std::isnan(q.x()) && std::isnan(q.y()) && std::isnan(q.z());
  };
  // beside zeros as well, which it was not seen among
  for (const T other : {T(0), T(1), std::numeric_limits<T>::max(), std::numeric_limits<T>::min()}) {
    for (int which = 1; which < 16; which++) {
      const R q(which & 1 ? nan : other, which & 2 ? nan : other, which & 4 ? nan : other,
                which & 8 ? nan : other);
      CAPTURE(which);
      CHECK(lost(q.normalized()));
      CHECK(std::isnan(q.norm()));
      R again = q;
      CHECK(lost(again.normalize()));
      CHECK(std::isnan(q.to_axis_angle().angle));
      CHECK(std::isnan(q.to_rotation_vector().x()));
      CHECK(std::isnan(q.to_rotation_matrix()[0][0]));
    }
  }
  // while zero still is made the identity, as documented
  CHECK(R(0, 0, 0, 0).normalized() == R::identity());
  CHECK(R(0, 0, 0, 0).norm() == 0);
  CHECK(R(0, 0, 0, T(1e-30)).normalized().z() == doctest::Approx(1));
}

TEST_CASE("Quaternion rotation matrices") {
  Q q = Q::from_euler(0.3, -0.6, 2.2);
  auto m = q.to_rotation_matrix();
  V v(0.7, -1.1, 0.4);
  V mv(m[0][0] * v.x() + m[0][1] * v.y() + m[0][2] * v.z(),
       m[1][0] * v.x() + m[1][1] * v.y() + m[1][2] * v.z(),
       m[2][0] * v.x() + m[2][1] * v.y() + m[2][2] * v.z());
  CHECK(mv.is_near(q.rotate(v), kTol));
  // back again, through every branch of Shepperd's method
  for (Q r : {q, Q::from_axis_angle(V::unit_x(), 3.0), Q::from_axis_angle(V::unit_y(), 3.0),
              Q::from_axis_angle(V::unit_z(), 3.0), Q::identity()}) {
    CHECK(Q::from_rotation_matrix(r.to_rotation_matrix()).angle_to(r) < 1e-12);
  }
}

TEST_CASE("Quaternion in float") {
  using Qf = espp::Quaternionf;
  using Vf = espp::Vector3f;
  Qf q = Qf::from_euler(0.1f, 0.2f, 0.3f);
  auto e = q.to_euler();
  CHECK(e.roll == doctest::Approx(0.1f).epsilon(1e-5));
  CHECK(e.pitch == doctest::Approx(0.2f).epsilon(1e-5));
  CHECK(e.yaw == doctest::Approx(0.3f).epsilon(1e-5));
  CHECK(q.rotate(Vf(1, 0, 0)).magnitude() == doctest::Approx(1.0f));
  CHECK(fmt::format("{}", Qf::identity()) == "(1,0,0,0)");
}

TEST_CASE("Vector2d, Vector3d and Quaternion default-initialize from {}") {
  // designated-initializer configs leave them out, or give them as {}
  // (copy-list-initialization from {}, which an explicit default constructor rejects)
  struct Config {
    espp::Vector3f offset = {};
    espp::Quaternionf attitude = {};
    espp::Vector2f point = {};
    int a = 0;
  };
  Config c{.a = 1};
  CHECK(c.point == espp::Vector2f(0, 0));
  CHECK(espp::Vector2f(3) == espp::Vector2f(3, 0));
  auto zero = []() -> espp::Vector3f { return {}; };
  CHECK(zero() == espp::Vector3f::zero());
  CHECK(c.offset == espp::Vector3f(0, 0, 0));
  CHECK(c.attitude == espp::Quaternionf::identity());
  espp::Vector3f v = {};
  CHECK(v == espp::Vector3f::zero());
  espp::Quaternionf::SwingTwist st{};
  CHECK(st.swing == espp::Quaternionf::identity());
  CHECK(st.twist == espp::Quaternionf::identity());
}

TEST_CASE("Vector3d magnitudes without overflow or underflow") {
  using Vf = espp::Vector3f;
  CHECK(Vf(3e19f, 4e19f, 0).magnitude() == doctest::Approx(5e19f));
  CHECK(Vf(3e19f, 4e19f, 0).normalized().is_near(Vf(0.6f, 0.8f, 0), 1e-6f));
  CHECK(Vf(3e-24f, 4e-24f, 0).normalized().is_near(Vf(0.6f, 0.8f, 0), 1e-6f));
  CHECK(Vf(1e30f, 0, 0).angle(Vf(0, 1e30f, 0)) == doctest::Approx(kPi / 2));
  CHECK(espp::Quaternionf::from_two_vectors(Vf(3e-24f, 0, 0), Vf(0, 4e19f, 0))
            .rotate(Vf::unit_x())
            .is_near(Vf::unit_y(), 1e-6f));
  // an integer vector's magnitude is the truncated square root
  CHECK(espp::Vector3i(1, 1, 1).magnitude() == 1);
  CHECK(espp::Vector3i(3, 0, 4).magnitude() == 5);
}

TEST_CASE("Quaternion Euler angles near gimbal lock") {
  // within a hair of +-90 deg pitch the angles still come back as given
  for (double sign : {1.0, -1.0}) {
    for (double delta : {1e-3, 4e-4, 1e-5, 1e-6}) {
      Q q = Q::from_euler(0.4, sign * (kPi / 2 - delta), -0.7);
      auto e = q.to_euler();
      CAPTURE(sign);
      CAPTURE(delta);
      CHECK(e.pitch == doctest::Approx(sign * (kPi / 2 - delta)).epsilon(1e-12));
      // roll and yaw each lose about eps / cos(pitch) there, as any Z-Y-X
      // extraction must, but together they still give back the rotation
      CHECK(Q::from_euler(e).angle_to(q) < 1e-14);
      if (delta >= 1e-5) {
        CHECK(e.roll == doctest::Approx(0.4).epsilon(1e-9));
        CHECK(e.yaw == doctest::Approx(-0.7).epsilon(1e-9));
      }
    }
  }
}

TEST_CASE("Quaternion Euler angles at gimbal lock in float") {
  using Qf = espp::Quaternionf;
  for (float sign : {1.0f, -1.0f}) {
    Qf q = Qf::from_euler(0.4f, sign * std::numbers::pi_v<float> / 2, -0.7f);
    auto e = q.to_euler();
    CHECK(e.pitch == doctest::Approx(sign * std::numbers::pi_v<float> / 2).epsilon(1e-6));
    CHECK(e.roll == 0.0f);
    CHECK(Qf::from_euler(e).angle_to(q) < 1e-6f);
  }
}

TEST_CASE("Quaternion Euler angles near gimbal lock in float") {
  // the band beside the lock: the round trip stays at float's rounding
  using Qf = espp::Quaternionf;
  constexpr float half_pi = std::numbers::pi_v<float> / 2;
  for (float sign : {1.0f, -1.0f}) {
    for (float delta : {3e-3f, 2e-3f, 1e-3f, 3e-4f, 1e-4f, 1e-5f, 1e-6f, 3e-7f}) {
      Qf q = Qf::from_euler(0.4f, sign * (half_pi - delta), -0.7f);
      auto e = q.to_euler();
      CAPTURE(sign);
      CAPTURE(delta);
      CHECK(Qf::from_euler(e).angle_to(q) < 2e-6f);
      CHECK(std::abs(e.pitch - sign * (half_pi - delta)) < 2e-6f);
    }
  }
  // and over random rotations, near the lock and away from it
  std::mt19937 rng(11);
  std::uniform_real_distribution<float> u(-3.1f, 3.1f), d(0.0f, 3e-3f), any(-1.0f, 1.0f);
  float worst = 0;
  for (int i = 0; i < 20000; i++) {
    Qf near = Qf::from_euler(u(rng), (i & 1 ? 1 : -1) * (half_pi - d(rng)), u(rng));
    Qf anywhere = Qf(any(rng), any(rng), any(rng), any(rng)).normalized();
    for (const Qf &q : {near, anywhere}) {
      worst = std::max(worst, Qf::from_euler(q.to_euler()).angle_to(q));
    }
  }
  CHECK(worst < 2e-6f);
}

TEST_CASE("Quaternion NaN stays NaN") {
  const double nan = std::numeric_limits<double>::quiet_NaN();
  auto aa = Q(nan, 0, 0, 0).to_axis_angle();
  CHECK(std::isnan(aa.angle));
  CHECK(std::isnan(Q::from_euler(nan, 0, 0).to_rotation_vector().x()));
  CHECK(std::isnan(Q::from_euler(nan, 0, 0).to_euler().roll));
}

TEST_CASE("Quaternion from nearly opposite vectors") {
  // just short of opposite, the rotation still takes from to to
  for (double eps : {1e-2, 1e-3, 1e-5, 1e-7, 1e-9, 1e-12}) {
    for (V from : {V::unit_x(), V(1, 2, 3), V(-0.3, 0.1, 0.9)}) {
      V perp = from.cross(V(0.2, -1, 0.4)).normalized();
      V to = -from.normalized() + perp * eps;
      Q q = Q::from_two_vectors(from, to);
      CAPTURE(eps);
      CHECK(q.rotate(from).normalized().angle(to) < 1e-12);
      CHECK(q.norm() == approx(1.0));
    }
  }
  using Qf = espp::Quaternionf;
  using Vf = espp::Vector3f;
  for (float eps : {1e-2f, 1e-3f, 1e-4f}) {
    Vf to(-1, eps, 0);
    CHECK(Qf::from_two_vectors(Vf::unit_x(), to).rotate(Vf::unit_x()).angle(to) < 1e-6f);
  }
}

TEST_CASE("Quaternion small rotations keep their size") {
  CHECK(Q::from_rotation_vector(V(1e-7, 0, 0)).to_rotation_vector().is_near(V(1e-7, 0, 0), 1e-20));
  CHECK(Q::from_rotation_vector(V(0, -3e-12, 1e-12))
            .to_rotation_vector()
            .is_near(V(0, -3e-12, 1e-12), 1e-24));
  auto aa = Q::from_rotation_vector(V(0, 0, 2e-9)).to_axis_angle();
  CHECK(aa.axis.is_near(V::unit_z(), kTol));
  // relative checks: doctest's Approx is absolute below 1
  CHECK(std::abs(aa.angle / 2e-9 - 1) < 1e-12);
  // in float, below the old cut-off at epsilon (half-angle sine 5e-8 < 1.2e-7)
  using Qf = espp::Quaternionf;
  using Vf = espp::Vector3f;
  Vf small = Qf::from_rotation_vector(Vf(1e-7f, 0, 0)).to_rotation_vector();
  CHECK(std::abs(small.x() / 1e-7f - 1) < 1e-6f);
  auto aaf = Qf::from_rotation_vector(Vf(0, 1e-7f, 0)).to_axis_angle();
  CHECK(aaf.axis.is_near(Vf::unit_y(), 1e-6f));
  CHECK(std::abs(aaf.angle / 1e-7f - 1) < 1e-6f);
  CHECK(Qf::identity().to_rotation_vector() == Vf::zero());
}

TEST_CASE("Quaternion swing-twist on random rotations") {
  std::mt19937 rng(7);
  std::uniform_real_distribution<double> u(-1, 1);
  for (int i = 0; i < 1000; ++i) {
    Q q = Q(u(rng), u(rng), u(rng), u(rng)).normalized();
    V d(u(rng), u(rng), u(rng));
    if (d.magnitude() < 1e-3) {
      continue;
    }
    auto st = q.swing_twist(d);
    CHECK((st.swing * st.twist).angle_to(q) < 1e-12);
    // the twist turns about d, the swing about an axis across d
    CHECK(st.twist.vec().cross(d.normalized()).magnitude() < 1e-12);
    CHECK(std::abs(st.swing.vec().dot(d.normalized())) < 1e-12);
  }
}

TEST_CASE("Quaternion from rotation matrices: random rotations, and half turns") {
  // every branch of Shepperd's method, with all the off-diagonal terms in play
  std::mt19937 rng(21);
  std::uniform_real_distribution<double> u(-1, 1);
  for (int i = 0; i < 2000; i++) {
    Q q = Q(u(rng), u(rng), u(rng), u(rng)).normalized();
    CHECK(Q::from_rotation_matrix(q.to_rotation_matrix()).angle_to(q) < 1e-14);
    // near a half turn about a random axis (w near 0: the x, y or z branch)
    V axis(u(rng), u(rng), u(rng));
    if (axis.magnitude() < 1e-3) {
      continue;
    }
    Q h = Q::from_axis_angle(axis, kPi - 1e-6 * u(rng));
    CHECK(Q::from_rotation_matrix(h.to_rotation_matrix()).angle_to(h) < 1e-12);
  }
}

TEST_CASE("Quaternion inverse, negation and ranges on general rotations") {
  std::mt19937 rng(22);
  std::uniform_real_distribution<double> u(-1, 1);
  for (int i = 0; i < 1000; i++) {
    Q q = Q(u(rng), u(rng), u(rng), u(rng));
    // inverse of a non-unit quaternion: q * q^-1 = identity
    CHECK((q * q.inverse()).angle_to(Q::identity()) < 1e-12);
    CHECK((q * q.inverse()).norm() == approx(1.0));
    // -q is the same rotation: same rotation vector (angle in [0, pi]) and Euler angles in range
    Q n = q.normalized();
    CHECK((-n).to_rotation_vector().is_near(n.to_rotation_vector(), 1e-12));
    CHECK((-n).to_rotation_vector().magnitude() <= kPi + 1e-12);
    auto e = (-n).to_euler();
    CHECK(std::abs(e.yaw) <= kPi);
    CHECK(std::abs(e.roll) <= kPi);
    CHECK(std::abs(e.pitch) <= kPi / 2);
  }
  // zero quaternions: normalized() and inverse() give the identity
  CHECK(Q(0, 0, 0, 0).normalized() == Q::identity());
  CHECK(Q(0, 0, 0, 0).inverse() == Q::identity());
}

TEST_CASE("Quaternion slerp keeps its precision for small angles") {
  for (double angle : {3e-3, 2.8e-3, 1e-3, 1e-4, 1e-6}) {
    Q a = Q::identity();
    Q b = Q::from_axis_angle(V::unit_z(), angle);
    for (double t : {0.25, 0.5, 0.75}) {
      Q s = Q::slerp(a, b, t);
      CAPTURE(angle);
      CAPTURE(t);
      CHECK(std::abs(s.angle_to(a) / (t * angle) - 1) < 1e-9);
      CHECK(std::abs(s.norm() - 1) < 1e-15);
    }
  }
}

TEST_CASE("Quaternion swing-twist near a half-turn swing") {
  // float: a swing just short of a half turn, and a twist of 1 rad about z
  using Qf = espp::Quaternionf;
  using Vf = espp::Vector3f;
  Qf q = Qf::from_axis_angle(Vf::unit_x(), std::numbers::pi_v<float> - 1e-4f) *
         Qf::from_axis_angle(Vf::unit_z(), 1.0f);
  auto st = q.swing_twist(Vf::unit_z());
  CHECK((st.swing * st.twist).angle_to(q) < 1e-5f);
  CHECK(st.twist.to_euler().yaw == doctest::Approx(1.0f).epsilon(1e-3));
  CHECK(std::abs(st.swing.vec().dot(Vf::unit_z())) < 1e-6f);
  // a zero direction: all swing
  auto none = q.swing_twist(Vf::zero());
  CHECK(none.twist == Qf::identity());
  CHECK(none.swing.angle_to(q) < 1e-6f);
}

TEST_CASE("Projections and norms of very large and very small values") {
  using Vf = espp::Vector3f;
  using Qf = espp::Quaternionf;
  for (float k : {1e-25f, 1e-20f, 1e20f}) {
    CAPTURE(k);
    Vf p = Vf(2, 3, 4).projected_onto(Vf(0, 0, k));
    CHECK(p.is_near(Vf(0, 0, 4), 1e-5f));
  }
  constexpr float big = std::numeric_limits<float>::max();
  CHECK(Vf(big, big, 0).normalized().is_near(Vf(0.70710678f, 0.70710678f, 0), 1e-6f));
  CHECK(Vf(1e-40f, 0, 0).normalized().is_near(Vf::unit_x(), 1e-6f)); // subnormal
  Qf q(3e19f, 0, 0, 3e19f);
  CHECK(q.norm() == doctest::Approx(4.2426407e19f).epsilon(1e-6));
  CHECK(q.normalized().is_near(Qf(0.70710678f, 0, 0, 0.70710678f), 1e-6f));
  CHECK(q.to_axis_angle().angle == doctest::Approx(std::numbers::pi_v<float> / 2).epsilon(1e-6));
  CHECK(Qf(1e-30f, 1e-30f, 0, 0).normalized().is_near(Qf(0.70710678f, 0.70710678f, 0, 0), 1e-6f));
  CHECK(std::isnan(Qf(std::numeric_limits<float>::quiet_NaN(), 0, 0, 0).norm()));
}

TEST_CASE("Quaternion from an AxisAngle") {
  auto aa = Q::from_euler(0.3, -0.2, 1.1).to_axis_angle();
  CHECK(Q::from_axis_angle(aa).angle_to(Q::from_euler(0.3, -0.2, 1.1)) < 1e-14);
}
