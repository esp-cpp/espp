// Host-buildable unit tests for espp's planar math and small linear algebra:
// angle helpers (angle.hpp), Vector2d (vector2d.hpp), Twist2d / Pose2d
// (twist2d.hpp, pose2d.hpp) and Matrix (matrix.hpp). No ESP-IDF headers required.
//
// From the repository root:
//   ./run_host_tests.sh math_2d_host_test

#include <cmath>
#include <limits>
#include <numbers>
#include <random>
#include <type_traits>

#include <doctest/doctest.h>

#include "angle.hpp"
#include "format.hpp"
#include "matrix.hpp"
#include "pose2d.hpp"
#include "twist2d.hpp"
#include "vector2d.hpp"

using espp::Matrix;
using espp::Vector2d;

static constexpr double kPi = std::numbers::pi;

// doctest's default Approx allows about 1.2e-5: in double, hold results to 1e-12.
static doctest::Approx approx(double v) { return doctest::Approx(v).epsilon(1e-12); }

// ---------------------------------------------------------------- angles

TEST_CASE_TEMPLATE("wrap_angle maps any angle to [-pi, pi]", T, float, double) {
  const T pi = std::numbers::pi_v<T>;
  CHECK(espp::wrap_angle(T(0)) == T(0));
  CHECK(espp::wrap_angle(T(3) * pi / T(2)) == doctest::Approx(-pi / 2));
  CHECK(espp::wrap_angle(-T(3) * pi / T(2)) == doctest::Approx(pi / 2));
  CHECK(espp::wrap_angle(T(10) * pi + T(0.25)) == doctest::Approx(0.25).epsilon(1e-4));
  for (int i = -1000; i <= 1000; i++) {
    const T a = espp::wrap_angle(T(i) * T(0.37));
    CHECK(a >= -pi);
    CHECK(a <= pi);
  }
}

TEST_CASE_TEMPLATE("wrap_angle is std::remainder, to the last bit", T, float, double) {
  // the quick way for angles up to a turn and a half has to give what the slow one does
  constexpr T pi = std::numbers::pi_v<T>;
  const auto same = [&](T angle) {
    if (espp::wrap_angle(angle) != std::remainder(angle, 2 * pi))
      FAIL_CHECK("not the same for ", angle);
  };
  int looked = 0;
  for (const T middle : {T(0), pi, 2 * pi, T(9), 3 * pi, 5 * pi}) {
    // each number next to the turning points, and a sweep of the rest
    for (T up = middle, down = middle; looked % 1000 != 999; looked++) {
      for (const T angle : {up, down, -up, -down})
        same(angle);
      up = std::nextafter(up, T(100));
      down = std::nextafter(down, T(-100));
    }
    looked++;
  }
  for (T angle = -40; angle < 40; angle += T(0.00137))
    same(angle);
  CHECK(looked > 5000);
  CHECK(std::isnan(espp::wrap_angle(std::numeric_limits<T>::quiet_NaN())));
  CHECK(std::isnan(espp::wrap_angle(std::numeric_limits<T>::infinity())));
}

TEST_CASE_TEMPLATE("wrap_angle_positive maps any angle to [0, 2 pi)", T, float, double) {
  const T two_pi = T(2) * std::numbers::pi_v<T>;
  CHECK(espp::wrap_angle_positive(T(0)) == T(0));
  CHECK(espp::wrap_angle_positive(-std::numbers::pi_v<T> / 2) ==
        doctest::Approx(3 * std::numbers::pi_v<T> / 2));
  // a tiny negative angle would round to 2 pi itself
  const T tiny = espp::wrap_angle_positive(-std::numeric_limits<T>::denorm_min());
  CHECK(tiny >= T(0));
  CHECK(tiny < two_pi);
  for (int i = -1000; i <= 1000; i++) {
    const T a = espp::wrap_angle_positive(T(i) * T(0.37));
    CHECK(a >= T(0));
    CHECK(a < two_pi);
  }
}

TEST_CASE("angle_difference is the shortest signed rotation") {
  CHECK(espp::angle_difference(0.1, 0.3) == approx(0.2));
  // across +-pi: from just below pi to just above -pi is a small positive step
  CHECK(espp::angle_difference(kPi - 0.1, -kPi + 0.1) == approx(0.2));
  CHECK(espp::angle_difference(-kPi + 0.1, kPi - 0.1) == approx(-0.2));
}

TEST_CASE("unwrap_angle follows a wrapped reading without jumps") {
  // a joint turning steadily through +-pi, read wrapped to [-pi, pi]
  double unwrapped = 0.0;
  double truth = 0.0;
  for (int i = 0; i < 2000; i++) {
    truth += 0.01;
    const double reading = espp::wrap_angle(truth);
    unwrapped = espp::unwrap_angle(reading, unwrapped);
    CHECK(unwrapped == doctest::Approx(truth).epsilon(1e-9));
  }
  // a travel that crosses +-pi reads continuously around its middle
  const double middle = kPi; // travel from pi/2 to 3 pi/2
  CHECK(espp::unwrap_angle(-kPi + 0.2, middle) == approx(kPi + 0.2));
  CHECK(espp::unwrap_angle(kPi - 0.2, middle) == approx(kPi - 0.2));
}

// ---------------------------------------------------------------- Vector2d

TEST_CASE("Vector2d is constexpr and trivially copyable") {
  static_assert(std::is_trivially_copyable_v<espp::Vector2f>);
  static_assert(std::is_trivially_copyable_v<espp::Vector2f64>);
  constexpr espp::Vector2f64 a(3.0, 4.0);
  constexpr espp::Vector2f64 b = a + espp::Vector2f64::unit_x() * 2.0;
  static_assert(b.x() == 5.0 && b.y() == 4.0);
  static_assert(a.dot(a) == 25.0);
  static_assert(a.cross(espp::Vector2f64::unit_x()) == -4.0);
  static_assert(a.perpendicular() == espp::Vector2f64(-4.0, 3.0));
  static_assert(espp::Vector2f64{} == espp::Vector2f64::zero());
  CHECK(a.to_array() == std::array<double, 2>{3.0, 4.0});
}

TEST_CASE_TEMPLATE("Vector2d basics", T, float, double) {
  Vector2d<T> a(3, 4);
  CHECK(a.magnitude() == doctest::Approx(5));
  CHECK(a.distance(Vector2d<T>(0, 0)) == doctest::Approx(5));
  CHECK(a[0] == 3);
  a[1] = 7;
  CHECK(a.y() == 7);
  const Vector2d<T> &ca = a;
  // the const operator[] reads what the non-const one wrote
  CHECK(ca[1] == a.y());
  CHECK(ca[0] == a.x());
  CHECK(a.scaled(Vector2d<T>(2, 3)) == Vector2d<T>(6, 21));
  CHECK(a.is_near(Vector2d<T>(T(3.0001), 7), T(0.001)));
  CHECK_FALSE(a.is_near(Vector2d<T>(3, 8), T(0.5)));
  // division by zero leaves the vector unchanged, as it always has
  CHECK(a / T(0) == a);
  CHECK(a / Vector2d<T>(0, 7) == Vector2d<T>(3, 1));
  // operator<=> orders by x, then y (python's comparisons come from it)
  // (called by name: it returns int, which cppcheck takes <=> to be a bool)
  CHECK(Vector2d<T>(1, 5).operator<=>(Vector2d<T>(2, 0)) == -1);
  CHECK(Vector2d<T>(2, 1).operator<=>(Vector2d<T>(2, 0)) == 1);
  CHECK(Vector2d<T>(2, 0).operator<=>(Vector2d<T>(2, 0)) == 0);
  CHECK(Vector2d<T>(1, 5) < Vector2d<T>(2, 0));
  // scalar on the left, of any arithmetic type
  CHECK(2 * Vector2d<T>(1, 2) == Vector2d<T>(2, 4));
}

TEST_CASE("Vector2d<double> computes in double") {
  // two directions 1e-10 rad apart: float math would see them as parallel
  const espp::Vector2f64 a(1.0, 0.0);
  const espp::Vector2f64 b(std::cos(1e-10), std::sin(1e-10));
  CHECK(a.signed_angle(b) == doctest::Approx(1e-10).epsilon(1e-6));
  CHECK(b.signed_angle(a) == doctest::Approx(-1e-10).epsilon(1e-6));
  CHECK(a.angle(b) == doctest::Approx(1e-10).epsilon(1e-6));
  // a rotation by a double angle stays exact to double precision
  const espp::Vector2f64 r = espp::Vector2f64(1.0, 0.0).rotated(kPi / 3);
  CHECK(r.x() == approx(0.5));
  CHECK(r.y() == approx(std::sqrt(3.0) / 2));
}

TEST_CASE_TEMPLATE("Vector2d normalization of huge, tiny and zero vectors", T, float, double) {
  const T big = std::numeric_limits<T>::max() / 2;
  const Vector2d<T> h = Vector2d<T>(big, big).normalized();
  CHECK(h.x() == doctest::Approx(std::sqrt(T(0.5))));
  CHECK(h.y() == doctest::Approx(std::sqrt(T(0.5))));
  const T tiny = std::numeric_limits<T>::denorm_min() * 4;
  const Vector2d<T> t = Vector2d<T>(tiny, 0).normalized();
  CHECK(t.x() == doctest::Approx(1));
  CHECK(Vector2d<T>().normalized() == Vector2d<T>());
  Vector2d<T> v(0, 2);
  v.normalize();
  CHECK(v == Vector2d<T>(0, 1));
  CHECK(Vector2d<T>(3, 4).projected_onto(Vector2d<T>(10, 0)) == Vector2d<T>(3, 0));
}

TEST_CASE("Vector2d<int> keeps its integer behaviour") {
  const espp::Vector2i a(1, 1);
  CHECK(a.magnitude() == 1); // truncated, as before
  CHECK(espp::Vector2i(3, 4).magnitude() == 5);
  CHECK(espp::Vector2i(3, 4).normalized() == espp::Vector2i(0, 0)); // 3/5 and 4/5 truncate
  CHECK(espp::Vector2i(2, 3).cross(espp::Vector2i(4, 5)) == -2);
}

// ---------------------------------------------------------------- Twist2d / Pose2d

TEST_CASE("Twist2d and Pose2d keep their existing shape") {
  // Twist2d stays a float aggregate, Pose2d a double one
  static_assert(std::is_same_v<decltype(espp::Twist2d{}.vx), float>);
  static_assert(std::is_same_v<decltype(espp::Pose2d{}.x), double>);
  const espp::Twist2d t{1.0f, 2.0f, 3.0f};
  const espp::Twist2d d{.vx = 1.0f, .wz = 3.0f};
  CHECK(t * 2.0f == espp::Twist2d{2.0f, 4.0f, 6.0f});
  CHECK(t - d == espp::Twist2d{0.0f, 2.0f, 0.0f});
  CHECK(t.cast<double>() == espp::Twist2f64{1.0, 2.0, 3.0});
  const espp::Pose2d p{.x = 1.0, .y = 2.0, .yaw = 0.5};
  CHECK(p.translation() == espp::Vector2f64(1.0, 2.0));
  CHECK(fmt::format("{}", p) == "Pose2d {x: 1 m, y: 2 m, yaw: 0.5 rad}");
  CHECK(fmt::format("{}", t) == "Twist2d {vx: 1 m/s, vy: 2 m/s, wz: 3 rad/s}");
}

TEST_CASE("Pose2d composes like frames") {
  // B at (1, 0) facing +y in A; C at (2, 0) facing +x in B
  const espp::Pose2d a{1.0, 0.0, kPi / 2};
  const espp::Pose2d b{2.0, 0.0, -kPi / 2};
  const espp::Pose2d c = a * b;
  CHECK(c.x == approx(1.0));
  CHECK(c.y == approx(2.0));
  CHECK(c.yaw == doctest::Approx(0.0).epsilon(1e-12));
  // a point 1 m ahead of B is at (1, 1) in A
  const espp::Vector2f64 p = a.transform(espp::Vector2f64(1.0, 0.0));
  CHECK(p.x() == approx(1.0));
  CHECK(p.y() == approx(1.0));
  // directions only rotate
  const espp::Vector2f64 dir = a.rotate(espp::Vector2f64(1.0, 0.0));
  CHECK(dir.x() == doctest::Approx(0.0).epsilon(1e-12));
  CHECK(dir.y() == approx(1.0));
}

TEST_CASE("Pose2d inverse, between and identities, over random poses") {
  std::mt19937 rng(7);
  std::uniform_real_distribution<double> pos(-10.0, 10.0), ang(-kPi, kPi);
  for (int i = 0; i < 1000; i++) {
    const espp::Pose2d a{pos(rng), pos(rng), ang(rng)};
    const espp::Pose2d b{pos(rng), pos(rng), ang(rng)};
    CHECK((a * a.inverse()).is_near(espp::Pose2d::identity(), 1e-12, 1e-12));
    CHECK((a.inverse() * a).is_near(espp::Pose2d::identity(), 1e-12, 1e-12));
    // b seen from a, put back in a's frame, is b
    CHECK((a * a.between(b)).is_near(b, 1e-11, 1e-12));
    // transform and inverse transform round-trip a point
    const espp::Vector2f64 q(pos(rng), pos(rng));
    const espp::Vector2f64 back = a.inverse().transform(a.transform(q));
    CHECK(back.is_near(q, 1e-11));
    // composition is associative
    const espp::Pose2d c{pos(rng), pos(rng), ang(rng)};
    CHECK(((a * b) * c).is_near(a * (b * c), 1e-10, 1e-12));
  }
}

TEST_CASE("Pose2d exp and log are inverses") {
  std::mt19937 rng(11);
  std::uniform_real_distribution<double> lin(-5.0, 5.0), ang(-3.0, 3.0);
  for (int i = 0; i < 1000; i++) {
    const espp::Twist2f64 d{lin(rng), lin(rng), ang(rng)};
    const espp::Twist2f64 back = espp::Pose2d::exp(d).log();
    CHECK(back.is_near(d, 1e-9));
  }
  // straight line and the small-angle limit
  CHECK(espp::Pose2d::exp(espp::Twist2f64{2.0, 1.0, 0.0}) == espp::Pose2d{2.0, 1.0, 0.0});
  const espp::Pose2d tiny = espp::Pose2d::exp(espp::Twist2f64{1.0, 0.0, 1e-12});
  CHECK(tiny.x == approx(1.0));
  CHECK(std::abs(tiny.y) < 1e-11);
  // a quarter circle of radius 1: forward 1 m and left 1 m, facing +y
  const espp::Pose2d q = espp::Pose2d::exp(espp::Twist2f64{kPi / 2, 0.0, kPi / 2});
  CHECK(q.x == approx(1.0));
  CHECK(q.y == approx(1.0));
  CHECK(q.yaw == approx(kPi / 2));
}

TEST_CASE("Pose2d::moved_by does not depend on the step size along an arc") {
  // drive an arc of 1.5 pi in one step and in 3000 steps
  const espp::Twist2f64 whole{1.5 * kPi, 0.0, 1.5 * kPi};
  const espp::Pose2d one = espp::Pose2d::identity().moved_by(whole);
  espp::Pose2d many = espp::Pose2d::identity();
  for (int i = 0; i < 3000; i++) {
    many = many.moved_by(whole * (1.0 / 3000.0));
  }
  CHECK(many.is_near(one, 1e-9, 1e-9));
}

TEST_CASE("Pose2f works in float") {
  const espp::Pose2f a{1.0f, 0.0f, std::numbers::pi_v<float> / 2};
  const espp::Pose2f b = a * a.inverse();
  CHECK(b.is_near(espp::Pose2f::identity(), 1e-6f, 1e-6f));
  CHECK(a.cast<double>().x == 1.0);
}

// ---------------------------------------------------------------- Matrix

TEST_CASE("Matrix basics") {
  constexpr espp::Matrix2f64 a(std::array<double, 4>{1, 2, 3, 4});
  constexpr espp::Matrix2f64 i = espp::Matrix2f64::identity();
  static_assert(a * i == a);
  static_assert(a(1, 0) == 3.0);
  static_assert(a.transposed()(0, 1) == 3.0);
  static_assert((a + a) == a * 2.0);
  CHECK(a - a == espp::Matrix2f64::zero());
  CHECK(2.0 * a == a * 2.0);
  // a 2x3 times a 3x2 is a 2x2
  const Matrix<double, 2, 3> m(std::array<double, 6>{1, 2, 3, 4, 5, 6});
  const Matrix<double, 2, 2> mmt = m * m.transposed();
  CHECK(mmt == espp::Matrix2f64(std::array<double, 4>{14, 32, 32, 77}));
  CHECK(a * espp::Vector2f64(1.0, 1.0) == espp::Vector2f64(3.0, 7.0));
  const espp::Matrix3f64 r(std::array<double, 9>{0, -1, 0, 1, 0, 0, 0, 0, 1});
  CHECK(r * espp::Vector3f64(1.0, 0.0, 0.0) == espp::Vector3f64(0.0, 1.0, 0.0));
  CHECK(a.max_abs() == 4.0);
  CHECK(fmt::format("{}", a) == "[[1, 2], [3, 4]]");
}

TEST_CASE("Matrix determinant, closed form and from LU") {
  CHECK(espp::Matrix2f64(std::array<double, 4>{1, 2, 3, 4}).determinant() == approx(-2.0));
  CHECK(espp::Matrix3f64(std::array<double, 9>{2, 0, 1, 1, 3, 2, 1, 1, 2}).determinant() ==
        approx(6.0));
  // 4x4 through LU: diag(1, 1, 2, 3) with its first two rows swapped, det = -6
  const Matrix<double, 4, 4> m(
      std::array<double, 16>{0, 1, 0, 0, 1, 0, 0, 0, 0, 0, 2, 0, 0, 0, 0, 3});
  CHECK(m.determinant() == approx(-6.0));
  CHECK(Matrix<double, 4, 4>::identity().determinant() == approx(1.0));
}

TEST_CASE("Matrix solve and inverse") {
  const espp::Matrix3f64 a(std::array<double, 9>{4, -2, 1, -2, 4, -2, 1, -2, 4});
  const espp::ColumnVector<double, 3> x(std::array<double, 3>{1, -2, 3});
  const auto b = a * x;
  const auto solved = a.solve(b);
  REQUIRE(solved.has_value());
  CHECK(solved->is_near(x, 1e-12));
  const auto inv = a.inverse();
  REQUIRE(inv.has_value());
  CHECK((a * *inv).is_near(espp::Matrix3f64::identity(), 1e-12));
  // a needs pivoting: zero on the first diagonal
  const espp::Matrix2f64 p(std::array<double, 4>{0, 1, 1, 0});
  const auto ps = p.solve(espp::ColumnVector<double, 2>(std::array<double, 2>{2, 3}));
  REQUIRE(ps.has_value());
  CHECK((*ps)(0, 0) == approx(3.0));
  CHECK((*ps)(1, 0) == approx(2.0));
}

TEST_CASE("Matrix solves refuse singular and non-finite systems") {
  const espp::Matrix2f64 singular(std::array<double, 4>{1, 2, 2, 4});
  const espp::ColumnVector<double, 2> b(std::array<double, 2>{1, 2});
  CHECK_FALSE(singular.solve(b).has_value());
  CHECK_FALSE(singular.inverse().has_value());
  CHECK_FALSE(espp::Matrix2f64::zero().solve(b).has_value());
  const espp::Matrix2f64 nan_m(std::array<double, 4>{1, 0, 0, NAN});
  CHECK_FALSE(nan_m.solve(b).has_value());
  const espp::ColumnVector<double, 2> nan_b(std::array<double, 2>{1, INFINITY});
  CHECK_FALSE(espp::Matrix2f64::identity().solve(nan_b).has_value());
}

TEST_CASE("Matrix::solve_symmetric solves normal equations and sees rank loss") {
  // the normal matrix of a well-conditioned 4x3 system
  const Matrix<double, 4, 3> j(std::array<double, 12>{1, 0, 2, 0, 1, -1, 1, 1, 0, 2, -1, 1});
  const espp::Matrix3f64 n = j.transposed() * j;
  const espp::ColumnVector<double, 3> rhs(std::array<double, 3>{1, 2, 3});
  const auto sym = n.solve_symmetric(rhs);
  const auto lu = n.solve(rhs);
  REQUIRE(sym.has_value());
  REQUIRE(lu.has_value());
  CHECK(sym->is_near(*lu, 1e-12));
  // a rank-2 normal matrix: the third column is the sum of the first two
  const Matrix<double, 4, 3> r(std::array<double, 12>{1, 0, 1, 0, 1, 1, 1, 1, 2, 2, -1, 1});
  CHECK_FALSE((r.transposed() * r).solve_symmetric(rhs).has_value());
}

TEST_CASE("Matrix::solve_symmetric in float sees rank loss through float rounding") {
  // rank-2 normal matrices whose third column mixes the first two: rounding
  // leaves a last pivot of a few float epsilons, not zero
  const espp::ColumnVector<float, 3> rhs(std::array<float, 3>{1, 2, 3});
  for (int k = 1; k <= 200; k++) {
    CAPTURE(k);
    const float a = std::sin(1.7f * k), b = std::cos(2.3f * k), c = std::sin(0.9f * k + 1.0f),
                d = std::cos(1.1f * k + 2.0f);
    const Matrix<float, 2, 3> j(
        std::array<float, 6>{a, b, 1.3f * a - 0.7f * b, c, d, 1.3f * c - 0.7f * d});
    CHECK_FALSE((j.transposed() * j).solve_symmetric(rhs).has_value());
  }
  // and still solves a full-rank one
  const Matrix<float, 4, 3> j(std::array<float, 12>{1, 0, 2, 0, 1, -1, 1, 1, 0, 2, -1, 1});
  const auto n = j.transposed() * j;
  const auto x = n.solve_symmetric(rhs);
  REQUIRE(x.has_value());
  CHECK((n * *x).is_near(rhs, 1e-5f));
}

TEST_CASE("damped_least_squares: least squares, minimum norm, and bounded near a singularity") {
  // over-determined, consistent: the exact solution
  const Matrix<double, 3, 2> j(std::array<double, 6>{1, 0, 0, 1, 1, 1});
  const espp::ColumnVector<double, 2> x(std::array<double, 2>{2, -1});
  const auto fit = espp::damped_least_squares(j, j * x, 0.0);
  REQUIRE(fit.has_value());
  CHECK(fit->is_near(x, 1e-12));
  // under-determined: x + y = 2 has minimum-norm solution (1, 1)
  const Matrix<double, 1, 2> u(std::array<double, 2>{1, 1});
  const auto mn =
      espp::damped_least_squares(u, espp::ColumnVector<double, 1>(std::array<double, 1>{2}), 0.0);
  REQUIRE(mn.has_value());
  CHECK((*mn)(0, 0) == approx(1.0));
  CHECK((*mn)(1, 0) == approx(1.0));
  // nearly singular: plain least squares takes a huge step, damping keeps it small
  const espp::Matrix2f64 s(std::array<double, 4>{1, 1, 1, 1 + 1e-9});
  const espp::ColumnVector<double, 2> target(std::array<double, 2>{0, 1});
  const auto damped = espp::damped_least_squares(s, target, 0.1);
  REQUIRE(damped.has_value());
  CHECK(damped->max_abs() < 10.0);
  // singular with no damping: refused
  const espp::Matrix2f64 z(std::array<double, 4>{1, 1, 1, 1});
  CHECK_FALSE(espp::damped_least_squares(z, target, 0.0).has_value());
}
