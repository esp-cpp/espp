// Host tests of collision. The distance is checked against another way to find it, written
// out here in double: along every direction that can separate two shapes with corners, and
// between every pair of their corners, edges and faces. Then what a limit relies on: that it
// is never told too much, whatever the hint, the size, the turn or the rounding.

#include <algorithm>
#include <array>
#include <cmath>
#include <concepts>
#include <cstddef>
#include <iterator>
#include <limits>
#include <numbers>
#include <random>
#include <span>
#include <vector>

#include <doctest/doctest.h>

#include "collision.hpp"

using espp::BasicPose2d;
using espp::Quaternion;
using espp::Vector2d;
using espp::Vector3d;
using espp::collision::are_apart;
using espp::collision::Ball;
using espp::collision::Box;
using espp::collision::Capsule;
using espp::collision::distance;
using espp::collision::Distance;
using espp::collision::Frame;
using espp::collision::Hint;
using espp::collision::Hull;
using espp::collision::HullView;
using espp::collision::Known;
using espp::collision::Options;
using espp::collision::ScalarOf;
using espp::collision::Shape;

namespace {
template <typename T> using V2 = Vector2d<T>;
template <typename T> using V3 = Vector3d<T>;
using D2 = V2<double>;
using D3 = V3<double>;
constexpr double kInfinity = std::numeric_limits<double>::infinity();
constexpr double kNan = std::numeric_limits<double>::quiet_NaN();
constexpr double kPi = std::numbers::pi;

// what each type rounds by, for shapes about 1 in size that are as far apart
template <typename T> constexpr double rounding() { return sizeof(T) == 4 ? 3e-6 : 1e-13; }

/// Numbers that are the same with every standard library.
class Random {
public:
  explicit Random(unsigned seed)
      : rng_(seed) {}
  double between(double low, double high) {
    return low + (high - low) * (static_cast<double>(rng_()) / 4294967296.0);
  }
  /// As often of any size.
  double size(double low, double high) { return std::exp(between(std::log(low), std::log(high))); }
  int below(int n) { return static_cast<int>(between(0, n)); }
  D3 direction() {
    for (;;) {
      const D3 v(between(-1, 1), between(-1, 1), between(-1, 1));
      const double l = v.magnitude();
      if (l > 0.1 && l < 1)
        return v / l;
    }
  }
  Quaternion<double> turn() {
    return Quaternion<double>::from_axis_angle(direction(), between(-kPi, kPi));
  }

private:
  std::mt19937 rng_;
};

template <typename T> V2<T> cast(const D2 &v) {
  return V2<T>(static_cast<T>(v.x()), static_cast<T>(v.y()));
}
template <typename T> V3<T> cast(const D3 &v) {
  return V3<T>(static_cast<T>(v.x()), static_cast<T>(v.y()), static_cast<T>(v.z()));
}
template <typename T> D2 exact(const V2<T> &v) {
  return D2(static_cast<double>(v.x()), static_cast<double>(v.y()));
}
template <typename T> D3 exact(const V3<T> &v) {
  return D3(static_cast<double>(v.x()), static_cast<double>(v.y()), static_cast<double>(v.z()));
}
template <typename T> Frame<D2> exact(const Frame<V2<T>> &f) {
  return {.origin = exact(f.origin), .along = exact(f.along)};
}
template <typename T> Frame<D3> exact(const Frame<V3<T>> &f) {
  return {.origin = exact(f.origin),
          .axes = {exact(f.axes[0]), exact(f.axes[1]), exact(f.axes[2])}};
}
template <typename V> std::vector<V> cast_all(const auto &points) {
  std::vector<V> all;
  std::transform(points.begin(), points.end(), std::back_inserter(all),
                 [](const auto &p) { return cast<ScalarOf<V>>(p); });
  return all;
}
/// And where a body has them.
template <typename V, typename E>
std::vector<E> placed(const std::vector<V> &points, const Frame<E> &frame) {
  std::vector<E> all;
  std::transform(points.begin(), points.end(), std::back_inserter(all),
                 [&](const auto &p) { return frame.to_world(exact(p)); });
  return all;
}

template <typename T> Frame<V2<T>> at(double x, double y, double degrees = 0) {
  return Frame<V2<T>>::from(
      {static_cast<T>(x), static_cast<T>(y), static_cast<T>(degrees * kPi / 180)});
}
template <typename T> Frame<V3<T>> at(const D3 &p, const Quaternion<double> &q = {}) {
  return Frame<V3<T>>::from(cast<T>(p),
                            Quaternion<T>(static_cast<T>(q.w()), static_cast<T>(q.x()),
                                          static_cast<T>(q.y()), static_cast<T>(q.z())));
}

/// The nearest that a point is to a line between two.
template <typename V> double to_line(const V &p, const V &a, const V &b) {
  const V along = b - a;
  const double length = along.magnitude_squared();
  const double share = length > 0 ? std::clamp((p - a).dot(along) / length, 0.0, 1.0) : 0.0;
  return (a + along * share - p).magnitude();
}
/// The nearest that two lines, each between two points, are to each other.
double line_to_line(const D3 &a, const D3 &b, const D3 &c, const D3 &d) {
  double least = std::min({to_line(a, c, d), to_line(b, c, d), to_line(c, a, b), to_line(d, a, b)});
  const D3 u = b - a, v = d - c, w = a - c, square = u.cross(v);
  const double n = square.magnitude_squared();
  if (n > 1e-24 * u.magnitude_squared() * v.magnitude_squared()) {
    const double s = -w.cross(v).dot(square) / n, t = -w.cross(u).dot(square) / n;
    if (s > 0 && s < 1 && t > 0 && t < 1)
      least = std::min(least, (w + u * s - v * t).magnitude());
  }
  return least;
}
double to_triangle(const D3 &p, const std::array<D3, 3> &t) {
  double least = std::min({to_line(p, t[0], t[1]), to_line(p, t[1], t[2]), to_line(p, t[2], t[0])});
  const D3 square = (t[1] - t[0]).cross(t[2] - t[0]);
  const double n = square.magnitude();
  if (n > 0) {
    bool inside = true;
    for (size_t i = 0; i < 3; i++)
      inside = inside && square.dot((t[(i + 1) % 3] - t[i]).cross(p - t[i])) >= 0;
    if (inside)
      least = std::min(least, std::abs((p - t[0]).dot(square)) / n);
  }
  return least;
}

/// Something with corners, whose edges and faces are known.
struct Solid {
  std::vector<D3> corners{};
  std::vector<std::array<size_t, 2>> edges{};
  std::vector<std::array<size_t, 3>> faces{}; ///< triangles

  static Solid tetrahedron(Random &random, double size) {
    Solid s;
    for (int i = 0; i < 4; i++)
      s.corners.push_back(random.direction() * size * random.between(0.2, 1));
    for (size_t i = 0; i < 4; i++) {
      for (size_t j = i + 1; j < 4; j++)
        s.edges.push_back({i, j});
      s.faces.push_back({(i + 1) % 4, (i + 2) % 4, (i + 3) % 4});
    }
    return s;
  }
  static Solid box(const D3 &half) {
    Solid s;
    for (size_t i = 0; i < 8; i++)
      s.corners.push_back(D3((i & 1) != 0 ? half.x() : -half.x(),
                             (i & 2) != 0 ? half.y() : -half.y(),
                             (i & 4) != 0 ? half.z() : -half.z()));
    for (size_t i = 0; i < 8; i++) {
      for (size_t bit = 1; bit < 8; bit *= 2) {
        const size_t other = i | bit;
        if (other != i)
          s.edges.push_back({i, other});
      }
    }
    for (size_t bit = 0; bit < 3; bit++) {
      const size_t u = size_t(1) << ((bit + 1) % 3), v = size_t(1) << ((bit + 2) % 3);
      for (const size_t side : {size_t(0), size_t(1) << bit}) {
        s.faces.push_back({side, side | u, side | u | v});
        s.faces.push_back({side, side | u | v, side | v});
      }
    }
    return s;
  }
  Solid placed(const Frame<D3> &frame) const {
    return {.corners = ::placed(corners, frame), .edges = edges, .faces = faces};
  }
};

/// How far apart two sets of points are along a direction, either way.
template <typename V>
double along(const std::vector<V> &a, const std::vector<V> &b, const V &direction) {
  double a_low = kInfinity, a_high = -kInfinity, b_low = kInfinity, b_high = -kInfinity;
  for (const auto &p : a) {
    a_low = std::min(a_low, direction.dot(p));
    a_high = std::max(a_high, direction.dot(p));
  }
  for (const auto &p : b) {
    b_low = std::min(b_low, direction.dot(p));
    b_high = std::max(b_high, direction.dot(p));
  }
  return std::max(b_low - a_high, a_low - b_high);
}

/// The distance between two solids, and < 0 where they overlap: minus the shortest move that
/// takes them apart.
double real_distance(const Solid &a, const Solid &b) {
  double depth = -kInfinity;
  const auto look = [&](const D3 &direction) {
    const double l = direction.magnitude();
    if (l > 1e-9)
      depth = std::max(depth, along(a.corners, b.corners, direction / l));
  };
  const auto normal = [](const Solid &s, const std::array<size_t, 3> &f) {
    return (s.corners[f[1]] - s.corners[f[0]]).cross(s.corners[f[2]] - s.corners[f[0]]);
  };
  for (const auto &f : a.faces)
    look(normal(a, f));
  for (const auto &f : b.faces)
    look(normal(b, f));
  for (const auto &e : a.edges) {
    for (const auto &f : b.edges)
      look((a.corners[e[1]] - a.corners[e[0]]).cross(b.corners[f[1]] - b.corners[f[0]]));
  }
  if (depth <= 0)
    return depth;
  double least = kInfinity;
  const auto near = [&](double found) { least = std::min(least, found); };
  for (const auto &p : a.corners) {
    for (const auto &f : b.faces)
      near(to_triangle(p, {b.corners[f[0]], b.corners[f[1]], b.corners[f[2]]}));
  }
  for (const auto &p : b.corners) {
    for (const auto &f : a.faces)
      near(to_triangle(p, {a.corners[f[0]], a.corners[f[1]], a.corners[f[2]]}));
  }
  for (const auto &e : a.edges) {
    for (const auto &f : b.edges)
      near(line_to_line(a.corners[e[0]], a.corners[e[1]], b.corners[f[0]], b.corners[f[1]]));
  }
  return least;
}

/// The same in the plane, for corners in order.
double real_distance(const std::vector<D2> &a, const std::vector<D2> &b) {
  double depth = -kInfinity, least = kInfinity;
  for (const auto *shape : {&a, &b}) {
    for (size_t i = 0; i < shape->size(); i++) {
      const D2 edge = (*shape)[(i + 1) % shape->size()] - (*shape)[i];
      if (edge.magnitude() > 1e-12)
        depth = std::max(depth, along(a, b, edge.perpendicular() / edge.magnitude()));
    }
  }
  if (depth <= 0)
    return depth;
  for (size_t i = 0; i < a.size(); i++) {
    for (size_t j = 0; j < b.size(); j++)
      least = std::min({least, to_line(a[i], b[j], b[(j + 1) % b.size()]),
                        to_line(b[j], a[i], a[(i + 1) % a.size()])});
  }
  return least;
}

std::vector<D2> polygon(Random &random, double size) { // on an ellipse, so it is convex
  std::vector<double> angles;
  for (int i = random.below(8) + 3; i > 0; i--)
    angles.push_back(random.between(-kPi, kPi));
  std::sort(angles.begin(), angles.end());
  std::vector<D2> corners;
  const double x = size * random.between(0.1, 1), y = size * random.between(0.1, 1);
  std::transform(angles.begin(), angles.end(), std::back_inserter(corners),
                 [&](double angle) { return D2(x * std::cos(angle), y * std::sin(angle)); });
  return corners;
}

/// What is always true of an answer, whatever it is: with all of it in double.
template <typename V, typename A, typename B>
void check_answer(const Distance<V> &found, const A &a, const Frame<V> &frame_a, const B &b,
                  const Frame<V> &frame_b, double tolerance) {
  if (found.known == Known::Nothing || found.known == Known::Overlap)
    return;
  CHECK(static_cast<double>(found.normal.magnitude()) == doctest::Approx(1).epsilon(1e-5));
  // along its normal they are that far apart
  const auto normal = exact(found.normal);
  const auto near_a = exact(frame_a.to_world(a.support(frame_a.turn_to_body(found.normal)))),
             near_b = exact(frame_b.to_world(b.support(frame_b.turn_to_body(-found.normal))));
  const double apart =
      normal.dot(near_b - near_a) - static_cast<double>(a.radius) - static_cast<double>(b.radius);
  CHECK(static_cast<double>(found.distance) <= apart + tolerance);
  if (found.known == Known::Exactly) { // and so are the two points
    CHECK(
        normal.dot(exact(found.on_b) - exact(found.on_a)) ==
        doctest::Approx(static_cast<double>(found.distance)).epsilon(1e-5).scale(tolerance * 1e5));
    CHECK((exact(found.on_b) - exact(found.on_a) - normal * static_cast<double>(found.distance))
              .magnitude() <= 0.01 * std::abs(static_cast<double>(found.distance)) + 1e-3);
  }
}
} // namespace

TEST_CASE("a frame takes points out of a body and back") {
  const auto frame = at<double>(0.3, -0.2, 30);
  CHECK(frame.to_world(D2(1, 0)).is_near(D2(0.3 + std::sqrt(0.75), 0.3), 1e-12));
  CHECK(frame.to_body(frame.to_world(D2(0.4, 0.7))).is_near(D2(0.4, 0.7), 1e-12));
  CHECK(frame.turn_to_world(D2(0, 1)).is_near(D2(-0.5, std::sqrt(0.75)), 1e-12));
  Random random(1);
  for (int i = 0; i < 100; i++) {
    const Quaternion<double> q = random.turn(), r = random.turn();
    const D3 p = random.direction(), from = random.direction(), to = random.direction();
    const auto a = at<double>(from, q), b = at<double>(to, r);
    CHECK(a.to_world(p).is_near(from + q.rotate(p), 1e-12));
    CHECK(a.to_body(a.to_world(p)).is_near(p, 1e-12));
    CHECK(b.seen_from(a).to_world(p).is_near(a.to_body(b.to_world(p)), 1e-12));
    CHECK(a.compose(b).to_world(p).is_near(a.to_world(b.to_world(p)), 1e-12));
    const auto c = at<double>(p.x(), p.y(), 100 * p.z()),
               d = at<double>(to.x(), to.y(), 170 * to.z());
    const D2 s(from.x(), from.y());
    CHECK(d.seen_from(c).to_world(s).is_near(c.to_body(d.to_world(s)), 1e-12));
    CHECK(c.compose(d).to_world(s).is_near(c.to_world(d.to_world(s)), 1e-12));
  }
}

TEST_CASE_TEMPLATE("shapes in the plane, by hand", T, float, double) {
  using V = V2<T>;
  const Box<V> box{.half = V(T(0.2), T(0.1))};
  // a circle beside it, off its corner, and round one of its own
  const Ball<V> wheel{.radius = T(0.05)};
  auto found = distance(box, at<T>(0, 0), wheel, at<T>(0.5, 0.02));
  CHECK(found.known == Known::Exactly);
  CHECK(found.distance == doctest::Approx(0.25));
  CHECK(found.normal.is_near(V(1, 0), T(1e-5)));
  CHECK(found.on_a.is_near(V(T(0.2), T(0.02)), T(1e-5)));
  CHECK(found.on_b.is_near(V(T(0.45), T(0.02)), T(1e-5)));
  found = distance(box, at<T>(0, 0), wheel, at<T>(0.5, 0.5));
  CHECK(found.distance == doctest::Approx(0.45));
  CHECK(found.normal.is_near(V(T(0.6), T(0.8)), T(1e-5)));
  // the other way round
  found = distance(wheel, at<T>(0.5, 0.5), box, at<T>(0, 0));
  CHECK(found.distance == doctest::Approx(0.45));
  CHECK(found.normal.is_near(V(T(-0.6), T(-0.8)), T(1e-5)));
  // only its radius goes in: by how much is known
  found = distance(box, at<T>(0, 0), wheel, at<T>(0.22, 0));
  CHECK(found.known == Known::Exactly);
  CHECK(found.distance == doctest::Approx(-0.03));
  CHECK_FALSE(are_apart(box, at<T>(0, 0), wheel, at<T>(0.22, 0)));
  // its middle does
  found = distance(box, at<T>(0, 0), wheel, at<T>(0.19, 0));
  CHECK(found.known == Known::Overlap);
  CHECK(found.distance == -std::numeric_limits<T>::infinity());
  CHECK_FALSE(are_apart(box, at<T>(0, 0), wheel, at<T>(0.19, 0), T(-1)));
  // a bar with round ends across a corner of the box turned by an eighth
  const Capsule<V> bar{.from = V(T(-0.3), 0), .to = V(T(0.3), 0), .radius = T(0.01)};
  const Box<V> square{.half = V(T(0.1), T(0.1)), .radius = T(0.02)};
  found = distance(square, at<T>(0, 0, 45), bar, at<T>(0.05, 0.25));
  CHECK(found.distance == doctest::Approx(0.25 - std::sqrt(0.02) - 0.03));
  CHECK(found.normal.is_near(V(0, 1), T(1e-4)));
  // the same as a polygon, that is kept somewhere else
  static constexpr std::array<V, 4> corners{V(T(-0.2), T(-0.1)), V(T(0.2), T(0.1)),
                                            V(T(-0.2), T(0.1)), V(T(0.2), T(-0.1))};
  const HullView<V> view{.points = corners};
  CHECK(distance(view, at<T>(0, 0), wheel, at<T>(0.5, 0.5)).distance == doctest::Approx(0.45));
  const Hull<V> hull{.points = {corners.begin(), corners.end()}, .radius = T(0.1)};
  CHECK(distance(hull, at<T>(0, 0), wheel, at<T>(0.5, 0.5)).distance == doctest::Approx(0.35));
}

TEST_CASE_TEMPLATE("shapes in space, by hand", T, float, double) {
  using V = V3<T>;
  const Box<V> box{.half = V(T(0.2), T(0.1), T(0.3))};
  const Ball<V> ball{.radius = T(0.05)};
  auto found = distance(box, at<T>(D3()), ball, at<T>(D3(0.5, 0.5, 0.1)));
  CHECK(found.known == Known::Exactly);
  CHECK(found.distance == doctest::Approx(0.45));
  CHECK(found.normal.is_near(V(T(0.6), T(0.8), 0), T(1e-5)));
  CHECK(found.on_a.is_near(V(T(0.2), T(0.1), T(0.1)), T(1e-5)));
  CHECK(found.on_b.is_near(V(T(0.47), T(0.46), T(0.1)), T(1e-5)));
  // two bars that cross, each other's middle 0.2 over
  const Capsule<V> bar{.from = V(T(-0.5), 0, 0), .to = V(T(0.5), 0, 0), .radius = T(0.03)};
  const auto turned =
      at<T>(D3(0.1, 0.1, 0.2), Quaternion<double>::from_axis_angle(D3(0, 0, 1), 1.2));
  found = distance(bar, at<T>(D3()), bar, turned);
  CHECK(found.distance == doctest::Approx(0.14));
  CHECK(found.normal.is_near(V(0, 0, 1), T(1e-5)));
  // a seat that turns about a post: only a corner of it comes near the post beside it
  const Box<V> seat{.half = V(T(0.2), T(0.2), T(0.02))};
  const Capsule<V> post{.from = V(T(0.26), 0, -1), .to = V(T(0.26), 0, 1), .radius = T(0.02)};
  const auto swivelled = [](double degrees) {
    return at<T>(D3(), Quaternion<double>::from_axis_angle(D3(0, 0, 1), degrees * kPi / 180));
  };
  CHECK(distance(seat, swivelled(0), post, at<T>(D3())).distance == doctest::Approx(0.04));
  CHECK(distance(seat, swivelled(45), post, at<T>(D3())).known == Known::Overlap);
  CHECK(are_apart(seat, swivelled(0), post, at<T>(D3()), T(0.035)));
  CHECK_FALSE(are_apart(seat, swivelled(0), post, at<T>(D3()), T(0.045)));
}

TEST_CASE_TEMPLATE("polygons, against every edge and corner", T, float, double) {
  using V = V2<T>;
  Random random(2);
  int apart = 0, over = 0, steps = 0, most_steps = 0;
  for (int i = 0; i < 20000; i++) {
    const double size = random.between(0.1, 1), reach = random.size(1e-3, 3);
    const Hull<V> a{.points = cast_all<V>(polygon(random, size))},
        b{.points = cast_all<V>(polygon(random, random.between(0.1, 1)))};
    const double way = random.between(-kPi, kPi);
    const auto frame_a =
        at<T>(random.between(-1, 1), random.between(-1, 1), random.between(-180, 180));
    const auto frame_b = at<T>(static_cast<double>(frame_a.origin.x()) + reach * std::cos(way),
                               static_cast<double>(frame_a.origin.y()) + reach * std::sin(way),
                               random.between(-180, 180));
    const double real =
        real_distance(placed(a.points, exact(frame_a)), placed(b.points, exact(frame_b)));
    const auto found = distance(a, frame_a, b, frame_b);
    CAPTURE(i);
    CAPTURE(real);
    CAPTURE(found.distance);
    steps += found.steps;
    most_steps = std::max<int>(most_steps, found.steps);
    if (real > rounding<T>()) {
      CHECK(found.known == Known::Exactly);
      CHECK(std::abs(static_cast<double>(found.distance) - real) < rounding<T>());
      apart++;
    } else if (real < -rounding<T>()) {
      CHECK(found.known == Known::Overlap);
      over++;
    }
    check_answer(found, a, frame_a, b, frame_b, rounding<T>());
    CHECK(are_apart(a, frame_a, b, frame_b, static_cast<T>(real - 2 * rounding<T>())) ==
          (real > rounding<T>()));
    CHECK_FALSE(are_apart(a, frame_a, b, frame_b, static_cast<T>(real + 2 * rounding<T>())));
  }
  CHECK(apart > 5000);
  CHECK(over > 5000);
  CHECK(steps < 5 * 20000);
  CHECK(most_steps <= 12);
}

TEST_CASE_TEMPLATE("boxes and tetrahedra, against every face, edge and corner", T, float, double) {
  using V = V3<T>;
  Random random(3);
  int apart = 0, over = 0, steps = 0, most_steps = 0;
  for (int i = 0; i < 12000; i++) {
    // turned any way, or by quarters, so that faces and edges are parallel
    const auto turn = [&]() {
      return i % 3 != 0
                 ? random.turn()
                 : Quaternion<double>::from_axis_angle(D3(0, 0, 1), random.below(4) * kPi / 2);
    };
    const auto side = [&] { return random.between(0.05, 0.6); };
    const D3 half_a(side(), side(), side()), half_b(side(), side(), side());
    const auto frame_a = at<T>(random.direction(), turn());
    const auto frame_b =
        at<T>(exact(frame_a.origin) + random.direction() * random.size(1e-2, 3), turn());
    const bool box_a = i % 2 == 0, box_b = i % 4 < 2;
    const Box<V> as_box_a{.half = cast<T>(half_a)}, as_box_b{.half = cast<T>(half_b)};
    Solid solid_a = box_a ? Solid::box(exact(as_box_a.half)) : Solid::tetrahedron(random, 0.6),
          solid_b = box_b ? Solid::box(exact(as_box_b.half)) : Solid::tetrahedron(random, 0.6);
    const Hull<V> a{.points = cast_all<V>(solid_a.corners)},
        b{.points = cast_all<V>(solid_b.corners)};
    for (size_t k = 0; k < a.points.size(); k++)
      solid_a.corners[k] = exact(a.points[k]);
    for (size_t k = 0; k < b.points.size(); k++)
      solid_b.corners[k] = exact(b.points[k]);
    const double real =
        real_distance(solid_a.placed(exact(frame_a)), solid_b.placed(exact(frame_b)));
    const auto check = [&](const auto &shape_a, const auto &shape_b) {
      const auto found = distance(shape_a, frame_a, shape_b, frame_b);
      CAPTURE(i);
      CAPTURE(real);
      CAPTURE(found.distance);
      CAPTURE(found.steps);
      steps += found.steps;
      most_steps = std::max<int>(most_steps, found.steps);
      if (real > rounding<T>()) {
        CHECK(found.known == Known::Exactly);
        CHECK(std::abs(static_cast<double>(found.distance) - real) < rounding<T>());
        apart++;
      } else if (real < -rounding<T>()) {
        CHECK(found.known == Known::Overlap);
        over++;
      }
      check_answer(found, shape_a, frame_a, shape_b, frame_b, rounding<T>());
      CHECK(are_apart(shape_a, frame_a, shape_b, frame_b,
                      static_cast<T>(real - 2 * rounding<T>())) == (real > rounding<T>()));
      CHECK_FALSE(
          are_apart(shape_a, frame_a, shape_b, frame_b, static_cast<T>(real + 2 * rounding<T>())));
    };
    check(a, b);
    if (box_a && box_b)
      check(as_box_a, as_box_b);
  }
  CHECK(apart > 5000);
  CHECK(over > 2000);
  CHECK(steps < 7 * 18000);
  CHECK(most_steps <= 20);
}

TEST_CASE_TEMPLATE("shapes that rest on each other are 0 apart, whatever the hint", T, float,
                   double) {
  // not overlapping: a limit that keeps nothing has to let them touch
  using V = V3<T>;
  using W = V2<T>;
  Random random(4);
  const T close = static_cast<T>(rounding<T>());
  const Box<V> box{.half = V(T(0.2), T(0.1), T(0.3))};
  const Hull<V> wedge{
      .points = {V(T(-0.1), T(-0.2), 0), V(T(-0.1), T(0.2), 0), V(T(0.1), 0, 0), V(0, 0, T(0.3))}};
  const Capsule<V> edge{.from = V(T(-0.4), 0, 0), .to = V(T(0.4), 0, 0)};
  int touching = 0, over = 0;
  for (int i = 0; i < 3000; i++) {
    Hint<V> hint{.direction = cast<T>(random.direction())};
    const double turn = random.between(-kPi, kPi);
    const auto spun = Quaternion<double>::from_axis_angle(D3(0, 0, 1), turn);
    // a face on a face, an edge along a face, and an edge on an edge across it
    const D3 over_it(random.between(-0.15, 0.15), random.between(-0.05, 0.05), 0.3);
    const auto check = [&](const auto &on_top, const Frame<V> &frame) {
      const auto found = distance(box, at<T>(D3()), on_top, frame, {}, hint);
      CAPTURE(i);
      CAPTURE(found.distance);
      CHECK(found.known == Known::Exactly);
      CHECK(std::abs(found.distance) <= close);
      CHECK(are_apart(box, at<T>(D3()), on_top, frame, T(0), hint));
      touching += found.known == Known::Exactly;
      // a little into it, or off it
      Frame<V> lower = frame, higher = frame;
      lower.origin.z(lower.origin.z() - T(1e-3));
      higher.origin.z(higher.origin.z() + T(1e-3));
      over += distance(box, at<T>(D3()), on_top, lower, {}, hint).known == Known::Overlap;
      CHECK_FALSE(are_apart(box, at<T>(D3()), on_top, lower, T(0), hint));
      CHECK(are_apart(box, at<T>(D3()), on_top, higher, T(0), hint));
    };
    check(wedge, at<T>(over_it, spun));
    check(edge, at<T>(over_it, spun));
    const V across = cast<T>(D3(std::cos(turn), std::sqrt(2) * std::sin(turn), -std::cos(turn)));
    check(Capsule<V>{.from = across * T(-0.2), .to = across * T(0.2)},
          at<T>(D3(0.2, 0, 0.3))); // the middle of an edge of the box
    // in the plane
    Hint<W> flat{.direction = cast<T>(D2(std::cos(turn), std::sin(turn)))};
    const Box<W> block{.half = W(T(0.2), T(0.1))};
    const auto rests =
        distance(block, at<T>(0, 0), block, at<T>(random.between(-0.4, 0.4), 0.2), {}, flat);
    CHECK(rests.known == Known::Exactly);
    CHECK(std::abs(rests.distance) <= close);
  }
  CHECK(touching == 3 * 3000);
  CHECK(over == 3 * 3000);
}

TEST_CASE_TEMPLATE("a hint changes what it costs, not what comes out", T, float, double) {
  using V = V3<T>;
  Random random(5);
  int without = 0, with = 0, unknown = 0;
  for (int i = 0; i < 3000; i++) {
    const Box<V> a{.half = cast<T>(D3(random.between(0.05, 0.5), random.between(0.05, 0.5), 0.1))};
    const Hull<V> b{.points = cast_all<V>(Solid::tetrahedron(random, 0.5).corners)};
    const auto frame_a = at<T>(random.direction(), random.turn());
    const auto frame_b = at<T>(random.direction() * 1.5, random.turn());
    const auto found = distance(a, frame_a, b, frame_b);
    if (found.known != Known::Exactly)
      continue;
    // any direction, of any length, or not one at all
    const T nan = std::numeric_limits<T>::quiet_NaN();
    for (const V &direction : {cast<T>(random.direction()), cast<T>(random.direction()) * T(1e-15),
                               cast<T>(random.direction()) * T(1e15), found.normal * T(1.00004),
                               -found.normal, V(), V(nan, nan, nan)}) {
      Hint<V> hint{.direction = direction};
      const auto again = distance(a, frame_a, b, frame_b, {}, hint);
      CHECK(again.known == Known::Exactly);
      CHECK(std::abs(again.distance - found.distance) <= static_cast<T>(rounding<T>()));
      CHECK(hint.direction.is_near(again.normal, T(1e-6)));
    }
    // a little further on it is as good as an answer
    Hint<V> hint{.direction = found.normal};
    auto moved = frame_b;
    moved.origin = moved.origin + cast<T>(random.direction() * 1e-3);
    const T keep = found.distance * T(0.9) - T(2e-3);
    without += distance(a, frame_a, b, moved, {.enough = keep}).steps;
    const auto kept = distance(a, frame_a, b, moved, {.enough = keep}, hint);
    with += kept.steps;
    unknown += kept.known == Known::AtLeast;
    CHECK(kept.distance >= keep);
    CHECK(are_apart(a, frame_a, b, moved, keep, hint));
    // and are_apart() leaves one that is as good
    Hint<V> left;
    CHECK(are_apart(a, frame_a, b, frame_b, keep, left));
    CHECK(distance(a, frame_a, b, frame_b, {.enough = keep}, left).steps == 1);
    // one that is a little too long does not make it further
    left.direction = found.normal * T(1.00004);
    CHECK(distance(a, frame_a, b, frame_b, {.enough = 0}, left).distance <=
          found.distance + static_cast<T>(rounding<T>()));
  }
  CHECK(unknown > 2000);
  CHECK(with == unknown); // one step each
  CHECK(without > with + unknown / 4);
}

TEST_CASE_TEMPLATE("it is not told too much with little to go on", T, float, double) {
  // whatever is asked, the distance is never more than it is
  using V = V3<T>;
  Random random(6);
  for (int i = 0; i < 5000; i++) {
    const Solid solid_a = Solid::tetrahedron(random, 0.5),
                solid_b = Solid::tetrahedron(random, 0.5);
    const double radius = random.between(0, 0.1);
    const Hull<V> a{.points = cast_all<V>(solid_a.corners), .radius = static_cast<T>(radius)},
        b{.points = cast_all<V>(solid_b.corners)};
    const auto frame_a = at<T>(D3(), random.turn()),
               frame_b = at<T>(random.direction() * random.between(0.1, 2), random.turn());
    const double real =
                     real_distance(solid_a.placed(exact(frame_a)), solid_b.placed(exact(frame_b))),
                 shown = real > 0 ? real - radius : -kInfinity;
    Hint<V> hint{.direction = cast<T>(random.direction())};
    for (const double enough : {0.0, 0.01, 0.2, 1.0, -0.05}) {
      const auto found = distance(a, frame_a, b, frame_b,
                                  {.enough = static_cast<T>(enough), .tolerance = T(0.05)}, hint);
      const double said = static_cast<double>(found.distance);
      CAPTURE(i);
      CAPTURE(enough);
      if (std::abs(real) < 1e-4)
        continue; // (whether they touch is only rounding)
      CHECK(said <= std::max(shown, real > 0 ? real - radius : -radius) + rounding<T>());
      if (found.known == Known::Exactly)
        CHECK(said >= shown - 0.05 - rounding<T>());
      if (found.known == Known::AtLeast)
        CHECK(said >= enough);
      if (std::abs(shown - enough) > 1e-4)
        CHECK(are_apart(a, frame_a, b, frame_b, static_cast<T>(enough), hint) == (shown > enough));
    }
  }
}

namespace {
/// A wheel: a disc of some thickness, about the body's y axis.
template <typename T> struct Wheel {
  T disc{0};   ///< its radius
  T half{0};   ///< half of its thickness
  T radius{0}; ///< of its edge
  V3<T> support(const V3<T> &d) const {
    const T across = std::sqrt(d.x() * d.x() + d.z() * d.z()), out = across > 0 ? disc / across : 0;
    return V3<T>(d.x() * out, d.y() < 0 ? -half : half, d.z() * out);
  }
};
/// Not a shape: it has no radius.
struct Half {
  V3<float> support(const V3<float> &d) const { return d; }
};
static_assert(Shape<Wheel<float>, V3<float>>);
static_assert(!Shape<Half, V3<float>>);
static_assert(!Shape<Wheel<float>, V3<double>>);
static_assert(!Shape<Ball<V2<float>>, V3<float>>);
static_assert(!espp::collision::Vector<Vector2d<int>>);
static_assert(!espp::collision::Vector<float>);
} // namespace

TEST_CASE_TEMPLATE("a round shape of one's own", T, float, double) {
  using V = V3<T>;
  // by hand: a wheel standing on a floor that is 10 mm under it, and one beside another
  const Wheel<T> wheel{.disc = T(0.3), .half = T(0.03), .radius = T(0.01)};
  const Box<V> floor{.centre = V(0, 0, T(-0.1)), .half = V(3, 3, T(0.1))};
  auto found = distance(wheel, at<T>(D3(0.4, 0.1, 0.32)), floor, at<T>(D3()));
  CHECK(found.known == Known::Exactly);
  CHECK(found.distance == doctest::Approx(0.01).epsilon(1e-4));
  found = distance(wheel, at<T>(D3()), wheel, at<T>(D3(0.6, 0.0, 0.8)));
  CHECK(found.distance == doctest::Approx(1.0 - 0.62).epsilon(1e-4));
  // against one with 720 corners, which is a little smaller
  Random random(7);
  std::vector<D3> corners;
  for (int k = 0; k < 720; k++) {
    for (const double y : {-0.03, 0.03})
      corners.push_back(D3(0.3 * std::cos(k * kPi / 360), y, 0.3 * std::sin(k * kPi / 360)));
  }
  const Hull<V> rough{.points = cast_all<V>(corners), .radius = T(0.01)};
  int measured = 0, steps = 0, loose = 0;
  for (int i = 0; i < 1500; i++) {
    const Box<V> box{.half =
                         cast<T>(D3(random.between(0.02, 0.3), random.between(0.02, 0.3), 0.1))};
    const auto frame = at<T>(random.direction() * random.between(0.5, 1.5), random.turn());
    const auto real = distance(rough, at<T>(D3()), box, frame);
    found = distance(wheel, at<T>(D3()), box, frame);
    CAPTURE(i);
    if (real.known != Known::Exactly || real.distance < T(0.001))
      continue;
    CHECK(found.distance <= real.distance + static_cast<T>(rounding<T>()));
    CHECK(found.distance >= real.distance - T(2e-5)); // 0.3 (1 - cos(pi / 720))
    measured += found.known == Known::Exactly;
    steps += found.steps;
    // a tolerance makes it quicker, and is kept to
    const auto about = distance(wheel, at<T>(D3()), box, frame, {.tolerance = T(1e-3)});
    CHECK(about.known == Known::Exactly);
    CHECK(about.distance <= real.distance + static_cast<T>(rounding<T>()));
    CHECK(about.distance >= real.distance - T(1.1e-3));
    loose += about.steps;
  }
  CHECK(measured > 1000);
  CHECK(steps < (sizeof(T) == 4 ? 12 : 24) * measured); // it takes more for more digits
  CHECK(loose < steps * 3 / 4);
}

TEST_CASE_TEMPLATE("shapes that are flat, thin, or a point many times over", T, float, double) {
  using V = V3<T>;
  Random random(8);
  const auto point = [](double x, double y, double z) { return cast<T>(D3(x, y, z)); };
  // all of these are the point, line or square that they look like
  const Hull<V> once{.points = {point(0.1, 0.2, 0.3)}},
      often{.points = std::vector<V>(20, point(0.1, 0.2, 0.3))};
  const Hull<V> line{.points = {point(-1, 0, 0), point(1, 0, 0)}},
      beads{.points = {point(-1, 0, 0), point(0.5, 0, 0), point(0.1, 0, 0), point(1, 0, 0),
                       point(-0.3, 0, 0), point(1, 0, 0)}};
  const Hull<V> square{
      .points = {point(-1, -1, 0), point(1, -1, 0), point(1, 1, 0), point(-1, 1, 0)}},
      sheet{.points = {point(-1, -1, 0), point(1, 1, 0), point(0, 0, 0), point(1, -1, 0),
                       point(0.5, 0.5, 0), point(-1, 1, 0), point(-1, 0, 0), point(1, 1, 0)}};
  const Box<V> flat{.half = point(1, 1, 0)};
  const auto same = [&](const auto &a, const auto &b, const auto &with) {
    const auto frame = at<T>(random.direction() * random.size(1e-2, 3), random.turn());
    const auto one = distance(a, at<T>(D3()), with, frame),
               other = distance(b, at<T>(D3()), with, frame);
    CHECK(one.known == other.known);
    if (one.known == Known::Exactly)
      CHECK(std::abs(one.distance - other.distance) <= static_cast<T>(rounding<T>()));
  };
  for (int i = 0; i < 2000; i++) {
    same(once, often, sheet);
    same(line, beads, beads);
    same(line, Capsule<V>{.from = point(-1, 0, 0), .to = point(1, 0, 0)}, square);
    same(square, sheet, sheet);
    same(square, flat, beads);
    same(sheet, flat, flat);
    // in the plane, where they are all in it as well
    same(square, sheet, Hull<V>{.points = {point(0.1, 0.2, 0), point(3, 0.2, 0)}});
  }
  // two that are in one plane, a line through both, and one point twice
  CHECK(distance(square, at<T>(D3()), sheet, at<T>(D3(3, 0, 0))).distance == doctest::Approx(1));
  // with no thickness they only touch when they lie in each other: no way at all parts them
  CHECK(distance(sheet, at<T>(D3()), beads, at<T>(D3())).distance == doctest::Approx(0));
  CHECK(are_apart(line, at<T>(D3()), line, at<T>(D3(0.5, 0, 0))));
  Hull<V> thick = line;
  thick.radius = T(1e-3);
  CHECK_FALSE(are_apart(thick, at<T>(D3()), line, at<T>(D3(0.5, 0, 0))));
  CHECK(distance(thick, at<T>(D3()), line, at<T>(D3(0.5, 0, 0))).distance ==
        doctest::Approx(-1e-3));
  CHECK(distance(line, at<T>(D3()), beads, at<T>(D3(2.5, 0, 0))).distance == doctest::Approx(0.5));
  CHECK(distance(often, at<T>(D3()), once, at<T>(D3(0, 0, 2))).distance == doctest::Approx(2));
  CHECK(distance(often, at<T>(D3()), once, at<T>(D3())).distance == doctest::Approx(0));
}

TEST_CASE_TEMPLATE("slivers, and shapes in the middle of each other", T, float, double) {
  using V = V3<T>;
  Random random(10);
  int apart = 0, exactly = 0;
  for (int i = 0; i < 20000; i++) {
    // up to 20000 times as long as they are thick
    const auto thin = [&] { return random.size(1e-4, 2); };
    const D3 half_a(thin(), thin(), thin()), half_b(thin(), thin(), thin());
    const Box<V> a{.half = cast<T>(half_a)}, b{.half = cast<T>(half_b)};
    const auto frame_a = at<T>(D3(), random.turn()),
               frame_b = at<T>(random.direction() * random.size(0.01, 3), random.turn());
    const auto found = distance(a, frame_a, b, frame_b);
    CHECK(found.steps <= 16);
    if (i % 4 == 0 && found.known != Known::Overlap) { // (the other way takes its time)
      apart++;
      exactly += found.known == Known::Exactly;
      const double real = real_distance(Solid::box(exact(a.half)).placed(exact(frame_a)),
                                        Solid::box(exact(b.half)).placed(exact(frame_b)));
      CAPTURE(i);
      CHECK(static_cast<double>(found.distance) <= std::max(real, 0.0) + 2 * rounding<T>());
      CHECK(static_cast<double>(found.distance) >= real - 0.01);
    }
    // about the same middle there are lines through 0 to every side
    const auto inside = distance(a, frame_a, b, at<T>(D3(), random.turn()));
    CHECK(inside.known == Known::Overlap);
    CHECK(inside.steps <= 12);
  }
  CHECK(apart > 2000);
  CHECK(exactly > apart * 0.998);
}

namespace {
/// An egg: round all over, and so with no last step.
template <typename T> struct Egg {
  V3<T> half{};
  T radius{0};
  V3<T> support(const V3<T> &d) const {
    const V3<T> stretched = d.scaled(half);
    return stretched.scaled(half) / stretched.magnitude();
  }
};
} // namespace

TEST_CASE("when the steps run out it says so") {
  using V = D3;
  Random random(11);
  int exactly = 0, at_least = 0;
  for (int i = 0; i < 3000; i++) {
    const Egg<double> a{.half = V(random.size(0.001, 1), random.size(0.001, 1), 1)},
        b{.half = V(random.size(0.001, 1), 1, random.size(0.001, 1))};
    const auto frame = at<double>(random.direction() * random.between(1, 3), random.turn());
    const auto found = distance(a, at<double>(D3()), b, frame);
    if (found.known == Known::Overlap)
      continue;
    // the two points of any answer are on the two, so they are as far apart or further
    const auto about = distance(a, at<double>(D3()), b, frame, {.tolerance = 1e-3});
    CAPTURE(i);
    if (about.known == Known::Exactly) {
      const double most = about.on_a.distance(about.on_b);
      CHECK(found.distance <= most + rounding<double>());
      CHECK(about.distance <= most + rounding<double>());
      CHECK(about.distance >= most - 1.1e-3);
    }
    if (found.known == Known::Exactly) {
      CHECK(found.on_a.distance(found.on_b) - found.distance < rounding<double>());
      exactly++;
    } else {
      CHECK(found.known == Known::AtLeast);
      at_least++;
    }
  }
  CHECK(exactly > 1000);
  CHECK(at_least > 20);
}

TEST_CASE_TEMPLATE("any unit of length, and far from the origin", T, float, double) {
  using V = V3<T>;
  Random random(9);
  const std::array<D3, 4> corners{D3(-0.3, -0.1, 0.05), D3(0.2, -0.2, 0), D3(0.1, 0.3, -0.1),
                                  D3(0, 0.05, 0.4)};
  for (int i = 0; i < 500; i++) {
    const D3 to = random.direction() * random.between(0.7, 2);
    const auto turn_a = random.turn(), turn_b = random.turn();
    double first = 0;
    Known known = Known::Nothing;
    for (const double unit : {1.0, 1e-6, 1e-3, 1e3, 1e6}) {
      const auto scaled = [&](const D3 &p) { return cast<T>(p * unit); };
      Hull<V> hull;
      for (const auto &p : corners)
        hull.points.push_back(scaled(p));
      const Box<V> box{.half = scaled(D3(0.2, 0.1, 0.3)), .radius = static_cast<T>(0.01 * unit)};
      const auto found = distance(hull, at<T>(D3(), turn_a), box, at<T>(to * unit, turn_b));
      CAPTURE(unit);
      if (unit == 1.0) {
        first = static_cast<double>(found.distance);
        known = found.known;
      }
      CHECK(found.known == known);
      if (known == Known::Exactly)
        CHECK(std::abs(static_cast<double>(found.distance) / unit - first) < 2 * rounding<T>());
      // both far away, by a sum that float does not round
      auto there = at<T>(D3(), turn_a), beside = at<T>(to * unit, turn_b);
      const V away(static_cast<T>(64 * unit), static_cast<T>(-128 * unit),
                   static_cast<T>(32 * unit));
      there.origin += away;
      beside.origin += away;
      const auto far_off = distance(hull, there, box, beside);
      if (known == Known::Exactly && first > 1e-3)
        CHECK(std::abs(static_cast<double>(far_off.distance) / unit - first) < 150 * rounding<T>());
    }
  }
}

TEST_CASE_TEMPLATE("nothing is said of what is not a shape or a place", T, float, double) {
  using V = V3<T>;
  using W = V2<T>;
  const T nan = static_cast<T>(kNan), infinity = std::numeric_limits<T>::infinity();
  const Ball<V> ball{.radius = T(0.1)};
  const auto here = at<T>(D3()), there = at<T>(D3(1, 0, 0));
  const auto refused = [&](const auto &a, const auto &frame_a, const auto &b, const auto &frame_b) {
    const auto found = distance(a, frame_a, b, frame_b), back = distance(b, frame_b, a, frame_a);
    CHECK(found.known == Known::Nothing);
    CHECK(back.known == Known::Nothing);
    CHECK(std::isnan(found.distance));
    CHECK_FALSE(are_apart(a, frame_a, b, frame_b));
    CHECK_FALSE(are_apart(b, frame_b, a, frame_a, -10));
    CHECK(are_apart(ball, here, ball, there, T(0.79))); // (which is what the others are not)
  };
  refused(Hull<V>{}, here, ball, there);
  refused(HullView<V>{}, here, Hull<V>{}, there);
  refused(Hull<W>{}, at<T>(0, 0), Ball<W>{}, at<T>(1, 0));
  refused(Ball<V>{.radius = nan}, here, ball, there);
  refused(Ball<V>{.radius = T(-0.1)}, here, ball, there);
  refused(Ball<V>{.radius = infinity}, here, ball, there);
  refused(Ball<V>{.centre = V(nan, 0, 0)}, here, ball, there);
  refused(Hull<V>{.points = {V(nan, 0, 0), V(0, 0, 0)}}, here, ball, there);
  refused(Box<V>{.half = V(infinity, 1, 1)}, here, ball, there);
  refused(Box<V>{.half = V(1, nan, 1)}, here, ball, there);
  Frame<V> nowhere = there;
  nowhere.origin.x(nan);
  refused(ball, here, ball, nowhere);
  nowhere = there;
  nowhere.axes[1].z(nan);
  refused(Box<V>{.half = V(1, 1, 1)}, here, ball, nowhere);
  // nor of a distance that is not one
  CHECK_FALSE(are_apart(ball, here, ball, there, nan));
  CHECK_FALSE(are_apart(ball, here, ball, there, infinity));
  CHECK(distance(ball, here, ball, there, {.enough = nan}).distance == doctest::Approx(0.8));
  CHECK(distance(ball, here, ball, there, {.tolerance = nan}).distance == doctest::Approx(0.8));
  // and a box is as large if its size is given the other way round
  CHECK(distance(Box<V>{.half = V(T(-0.2), T(0.2), T(0.2))}, here, ball, there).distance ==
        doctest::Approx(0.7));
}
