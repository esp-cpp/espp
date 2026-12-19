// Host-buildable unit tests for espp's 3D math: Vector3d (vector3d.hpp) and
// Quaternion (quaternion.hpp). No ESP-IDF headers required.
//
// From the repository root:
//   ./run_host_tests.sh math_3d_host_test

#include <cmath>
#include <numbers>
#include <random>

#include <doctest/doctest.h>

#include "format.hpp"
#include "quaternion.hpp"
#include "vector3d.hpp"

using espp::Quaternion;
using espp::Vector3d;
using Q = espp::Quaternionf64;
using V = espp::Vector3f64;

static constexpr double kPi = std::numbers::pi;
static constexpr double kTol = 1e-12;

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
  CHECK(a.magnitude() == doctest::Approx(std::sqrt(14.0)));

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
  CHECK(c.dot(a) == doctest::Approx(0.0));
  CHECK(c.dot(b) == doctest::Approx(0.0));
}

TEST_CASE("Vector3d normalization, angles and projection") {
  CHECK(V(3, 0, 4).normalized().is_near(V(0.6, 0, 0.8), kTol));
  CHECK(V::zero().normalized() == V::zero());
  V n(0, -2, 0);
  n.normalize();
  CHECK(n == V(0, -1, 0));

  CHECK(V::unit_x().angle(V::unit_y()) == doctest::Approx(kPi / 2));
  CHECK(V::unit_x().angle(-V::unit_x()) == doctest::Approx(kPi));
  CHECK(V(1, 1, 0).angle(V(1, 0, 0)) == doctest::Approx(kPi / 4));
  CHECK(V::unit_x().angle(V::zero()) == 0.0);
  // nearly parallel: atan2 keeps the small angle (acos of the dot would not)
  CHECK(V(1, 0, 0).angle(V(1, 1e-9, 0)) == doctest::Approx(1e-9).epsilon(1e-6));

  CHECK(V(2, 3, 4).projected_onto(V(0, 0, 10)) == V(0, 0, 4));
  CHECK(V(2, 3, 4).projected_onto(V::zero()) == V::zero());
  CHECK(V(1, 2, 3).distance(V(1, 2, 5)) == doctest::Approx(2.0));
}

TEST_CASE("Vector3d formats") {
  CHECK(fmt::format("{}", espp::Vector3i(1, -2, 3)) == "(1,-2,3)");
}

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
  CHECK(aa.angle == doctest::Approx(kPi / 2));
  // -q is the same rotation: the axis-angle takes the shorter way
  auto aa2 = (-qz).to_axis_angle();
  CHECK(aa2.axis.is_near(V::unit_z(), kTol));
  CHECK(aa2.angle == doctest::Approx(kPi / 2));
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
  CHECK(e.roll == doctest::Approx(r));
  CHECK(e.pitch == doctest::Approx(p));
  CHECK(e.yaw == doctest::Approx(y));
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
    CHECK(back.pitch == doctest::Approx(pp));
  }
}

TEST_CASE("Quaternion Euler angles at gimbal lock") {
  for (double sign : {1.0, -1.0}) {
    Q q = Q::from_euler(0.4, sign * kPi / 2, -0.7);
    auto e = q.to_euler();
    CHECK(e.pitch == doctest::Approx(sign * kPi / 2));
    CHECK(e.roll == 0.0);
    // roll and yaw are not unique here, but the rotation is the same
    CHECK(Q::from_euler(e).angle_to(q) < 1e-6);
  }
}

TEST_CASE("Quaternion from two vectors") {
  V a(1, 2, 3), b(-3, 0.5, 2);
  Q q = Q::from_two_vectors(a, b);
  CHECK(q.rotate(a).normalized().is_near(b.normalized(), 1e-12));
  CHECK(q.norm() == doctest::Approx(1.0));
  // the smallest rotation: its axis is perpendicular to both
  CHECK(q.to_axis_angle().axis.dot(a) == doctest::Approx(0.0));
  CHECK(q.to_axis_angle().angle == doctest::Approx(a.angle(b)));
  // the same direction: the identity
  CHECK(Q::from_two_vectors(a, a * 3.0).angle_to(Q::identity()) < 1e-7);
  // opposite directions: a half turn about a perpendicular axis
  for (V d : {V::unit_x(), V::unit_y(), V::unit_z(), V(1, 1, 1)}) {
    Q h = Q::from_two_vectors(d, -d);
    CHECK(h.rotate(d).normalized().is_near(-d.normalized(), 1e-12));
    CHECK(h.to_axis_angle().angle == doctest::Approx(kPi));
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
  CHECK(st.swing.to_axis_angle().axis.z() == doctest::Approx(0.0));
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
  // a body rate turns about the BODY's axis: pitched 90 deg, body z is world -x... here
  // after a quarter turn about y, a body-z rate turns about world x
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
  CHECK(Q::slerp(a, c, 0.5).norm() == doctest::Approx(1.0));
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
