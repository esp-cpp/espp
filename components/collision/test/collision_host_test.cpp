// Host tests of collision. The distance is checked against another way to find it, written
// out here in double: along every direction that can separate two shapes with corners, and
// between every pair of their corners, edges and faces; and how deep they are in each other
// along every direction that can take them apart. Then what a limit relies on: that it is never
// told too much, whatever the hint, the size, the turn or the rounding.

#include <algorithm>
#include <array>
#include <cmath>
#include <concepts>
#include <cstddef>
#include <iterator>
#include <limits>
#include <numbers>
#include <numeric>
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
using espp::collision::signed_distance;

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

/// How far apart two shapes are along the direction of an answer, worked out in double.
template <typename V, typename A, typename B>
double shown_by(const Distance<V> &found, const A &a, const Frame<V> &frame_a, const B &b,
                const Frame<V> &frame_b) {
  const auto near_a = exact(frame_a.to_world(a.support(frame_a.turn_to_body(found.normal)))),
             near_b = exact(frame_b.to_world(b.support(frame_b.turn_to_body(-found.normal))));
  return exact(found.normal).dot(near_b - near_a) - static_cast<double>(a.radius) -
         static_cast<double>(b.radius);
}

/// What is always true of an answer, whatever it is.
template <typename V, typename A, typename B>
void check_answer(const Distance<V> &found, const A &a, const Frame<V> &frame_a, const B &b,
                  const Frame<V> &frame_b, double tolerance) {
  if (found.known == Known::Nothing || found.known == Known::Overlap)
    return;
  CHECK(static_cast<double>(found.normal.magnitude()) == doctest::Approx(1).epsilon(1e-5));
  // along its normal they are that far apart
  CHECK(static_cast<double>(found.distance) <= shown_by(found, a, frame_a, b, frame_b) + tolerance);
  const auto normal = exact(found.normal);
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
    // a quaternion that is not quite a turn makes nothing larger
    const double much = random.between(0.9, 1.1);
    const auto same = Frame<D3>::from(
        from, Quaternion<double>(q.w() * much, q.x() * much, q.y() * much, q.z() * much));
    CHECK(same.to_world(p).is_near(a.to_world(p), 1e-12));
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
  for (int i = 0; i < 10000; i++) {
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
    if (std::abs(real) > rounding<T>()) // (nearer than that, whether they touch is rounding)
      CHECK(are_apart(a, frame_a, b, frame_b, static_cast<T>(real - 2 * rounding<T>())) ==
            (real > 0));
    CHECK_FALSE(are_apart(a, frame_a, b, frame_b, static_cast<T>(real + 2 * rounding<T>())));
  }
  CHECK(apart > 2500);
  CHECK(over > 2500);
  CHECK(steps < 5 * 10000);
  CHECK(most_steps <= 12);
}

TEST_CASE_TEMPLATE("boxes and tetrahedra, against every face, edge and corner", T, float, double) {
  using V = V3<T>;
  Random random(3);
  int apart = 0, found_out = 0, over = 0, steps = 0, many_steps = 0;
  for (int i = 0; i < 6000; i++) {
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
      many_steps += found.steps > 12;
      CHECK(static_cast<double>(found.distance) <= real + (1 + real) * rounding<T>());
      const bool kept =
          are_apart(shape_a, frame_a, shape_b, frame_b, static_cast<T>(real - 2 * rounding<T>()));
      if (real > rounding<T>()) {
        apart++;
        found_out += found.known == Known::Exactly && kept &&
                     static_cast<double>(found.distance) > real - (1 + real) * rounding<T>();
      } else if (real < -rounding<T>()) {
        over++;
        CHECK(found.known == Known::Overlap);
        CHECK_FALSE(kept);
      }
      check_answer(found, shape_a, frame_a, shape_b, frame_b, rounding<T>());
      CHECK_FALSE(
          are_apart(shape_a, frame_a, shape_b, frame_b, static_cast<T>(real + 2 * rounding<T>())));
    };
    check(a, b);
    if (box_a && box_b)
      check(as_box_a, as_box_b);
  }
  CHECK(apart > 2500);
  CHECK(over > 1000);
  CHECK(found_out >= apart - 2); // (one in millions gets no nearer than 1e-5 or so)
  CHECK(steps < 7 * 9000);
  CHECK(many_steps < 5);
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
  int resting = 0, touching = 0, over = 0, flat_touching = 0;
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
      resting++;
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
    if (std::abs(std::cos(turn)) > 0.01) // (along the edge it would slide down the side)
      check(Capsule<V>{.from = across * T(-0.2), .to = across * T(0.2)},
            at<T>(D3(0.2, 0, 0.3))); // the middle of an edge of the box
    // in the plane
    Hint<W> flat{.direction = cast<T>(D2(std::cos(turn), std::sin(turn)))};
    const Box<W> block{.half = W(T(0.2), T(0.1))};
    const auto rests =
        distance(block, at<T>(0, 0), block, at<T>(random.between(-0.4, 0.4), 0.2), {}, flat);
    CHECK(rests.distance <= close);
    flat_touching += rests.known == Known::Exactly && rests.distance >= -close;
  }
  CHECK(flat_touching >= 3000 - 1); // (a corner on a corner may be too little to tell by)
  CHECK(resting > 8900);
  CHECK(touching == resting);
  CHECK(over == resting);
}

TEST_CASE_TEMPLATE("discs of many corners that lie on each other, or nearly", T, float, double) {
  // side by side corners make thin triangles, whose direction is mostly rounding
  using V = V3<T>;
  Random random(12);
  int unknown = 0, low = 0;
  for (const int corners : {8, 24, 96}) {
    const auto disc = [&] {
      Hull<V> hull;
      const double radius = random.between(0.05, 0.6), first = random.between(0, 6);
      for (int k = 0; k < corners; k++) {
        const double angle = first + k * 2 * kPi / corners;
        for (const double z : {-0.03125, 0.03125})
          hull.points.push_back(cast<T>(D3(radius * std::cos(angle), radius * std::sin(angle), z)));
      }
      return hull;
    };
    for (int i = 0; i < 1500; i++) {
      const auto a = disc(), b = disc();
      const D3 to(random.between(-0.3, 0.3), random.between(-0.3, 0.3), 0.0625);
      const D3 up(0, 0, 1);
      const auto found = distance(a, at<T>(D3()), b, at<T>(to));
      CAPTURE(corners);
      CAPTURE(i);
      CAPTURE(found.distance);
      CAPTURE(found.steps);
      unknown += found.known != Known::Exactly || !are_apart(a, at<T>(D3()), b, at<T>(to));
      if (std::hypot(to.x(), to.y()) < 0.05) // (further out they may be beside each other)
        CHECK(found.distance <= static_cast<T>(rounding<T>()));
      // a little over it and tilted by as little, so that the last steps hardly turn
      const auto tilted = at<T>(to + up * random.size(1e-3, 1e-1),
                                Quaternion<double>::from_axis_angle(D3(random.between(-1, 1), 1, 0),
                                                                    random.size(1e-5, 1e-3)));
      const auto over = distance(a, at<T>(D3()), b, tilted);
      check_answer(over, a, at<T>(D3()), b, tilted, rounding<T>());
      low +=
          static_cast<double>(over.distance) <
          along(placed(a.points, Frame<D3>{}), placed(b.points, exact(tilted)), up) - rounding<T>();
      CHECK(over.steps <= 32);
    }
  }
  CHECK(unknown <= 3); // of 4500
  CHECK(low <= 3);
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
      CHECK(std::abs(again.distance - found.distance) <= static_cast<T>(2 * rounding<T>()));
      CHECK(hint.direction.is_near(again.normal, T(1e-6)));
    }
    // a little further on it is as good as an answer
    Hint<V> hint{.direction = found.normal};
    auto moved = frame_b;
    moved.origin = moved.origin + cast<T>(random.direction() * 1e-3);
    const T keep = found.distance * T(0.9) - T(2e-3);
    if (keep < 0)
      continue; // (they may touch now)
    without += distance(a, frame_a, b, moved, {.enough = keep}).steps;
    const auto kept = distance(a, frame_a, b, moved, {.enough = keep}, hint);
    with += kept.steps;
    unknown += kept.known == Known::AtLeast;
    CHECK(kept.distance >= keep);
    CHECK(are_apart(a, frame_a, b, moved, keep, hint));
    // and are_apart() leaves one that is as good
    Hint<V> left;
    CHECK(are_apart(a, frame_a, b, frame_b, keep, left));
    CHECK(distance(a, frame_a, b, frame_b, {.enough = keep}, left).steps <= 3);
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
  int gave_up = 0;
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
        continue;                                   // (whether they touch is only rounding)
      CHECK(said <= real - radius + rounding<T>()); // (real is how deep where they overlap)
      if (found.known == Known::Exactly)
        CHECK(said >= shown - 0.05 - rounding<T>());
      gave_up += found.known == Known::AtLeast && said < enough - rounding<T>();
      if (std::abs(shown - enough) > 1e-4)
        CHECK(are_apart(a, frame_a, b, frame_b, static_cast<T>(enough), hint) == (shown > enough));
    }
  }
  CHECK(gave_up <= 2); // of 25000
}

TEST_CASE_TEMPLATE("a tolerance does not make shapes touch that overlap", T, float, double) {
  using V = V2<T>;
  using W = V3<T>;
  const Box<V> square{.half = V(1, 1)};
  const Box<W> cube{.half = W(1, 1, 1)};
  for (const T tolerance : {T(0.1), T(1), std::numeric_limits<T>::infinity()}) {
    CAPTURE(tolerance);
    // 0.04 into each other, along a direction that is tried first
    CHECK(distance(square, at<T>(0, 0), square, at<T>(1.96, 0), {.tolerance = tolerance}).known ==
          Known::Overlap);
    CHECK(
        distance(cube, at<T>(D3()), cube, at<T>(D3(1.96, 0, 0)), {.tolerance = tolerance}).known ==
        Known::Overlap);
    // as far apart
    const auto found =
        distance(square, at<T>(0, 0), square, at<T>(2.04, 0), {.tolerance = tolerance});
    CHECK(found.known == Known::Exactly);
    CHECK(found.distance <= T(0.04) + static_cast<T>(rounding<T>()));
    CHECK(found.distance >= T(0.04) - tolerance);
    CHECK(found.on_a.x() == doctest::Approx(1)); // (points of the two, however rough it is)
    CHECK(found.on_b.x() == doctest::Approx(1.04));
  }
}

namespace {
/// A wheel: a disc of some thickness, about the body's y axis.
template <typename T> struct Wheel {
  T disc{0};   ///< its radius
  T half{0};   ///< half of its thickness
  T radius{0}; ///< of its edge
  V3<T> support(const V3<T> &d) const {
    const T across = std::sqrt(d.x() * d.x() + d.z() * d.z()),
            out = disc / std::max(across, T(1e-30));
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
  const Box<V> floor{.half = V(3, 3, T(0.1)), .center = V(0, 0, T(-0.1))};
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
    CHECK(found.distance <= real.distance + static_cast<T>(2 * rounding<T>()));
    if (found.known == Known::Exactly)
      CHECK(found.distance >= real.distance - T(2e-5)); // 0.3 (1 - cos(pi / 720))
    measured += found.known == Known::Exactly;
    steps += found.steps;
    // a tolerance makes it quicker, and is kept to
    const auto about = distance(wheel, at<T>(D3()), box, frame, {.tolerance = T(1e-3)});
    CHECK(about.known == Known::Exactly);
    CHECK(about.distance <= real.distance + static_cast<T>(2 * rounding<T>()));
    CHECK(about.distance >= real.distance - T(1.1e-3));
    loose += about.steps;
    // that much into each other they do not touch either
    auto into = frame;
    into.origin = frame.origin - real.normal * (real.distance + T(0.02 + 5e-4));
    if (random.below(2) == 0)
      CHECK(distance(wheel, at<T>(D3()), box, into, {.tolerance = T(1e-3)}).distance < T(-0.01));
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
  int others = 0;
  const auto same = [&](const auto &a, const auto &b, const auto &with) {
    const auto frame = at<T>(random.direction() * random.size(1e-2, 3), random.turn());
    const auto one = distance(a, at<T>(D3()), with, frame),
               other = distance(b, at<T>(D3()), with, frame);
    others += one.known != other.known;
    if (one.known == Known::Exactly && other.known == Known::Exactly)
      CHECK(std::abs(one.distance - other.distance) <= static_cast<T>(2 * rounding<T>()));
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
  CHECK(others <= 2); // of 14000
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
  int apart = 0, exactly = 0, inside_known = 0;
  for (int i = 0; i < 8000; i++) {
    // up to 20000 times as long as they are thick
    const auto thin = [&] { return random.size(1e-4, 2); };
    const D3 half_a(thin(), thin(), thin()), half_b(thin(), thin(), thin());
    const Box<V> a{.half = cast<T>(half_a)}, b{.half = cast<T>(half_b)};
    const auto frame_a = at<T>(D3(), random.turn()),
               frame_b = at<T>(random.direction() * random.size(0.01, 3), random.turn());
    const auto found = distance(a, frame_a, b, frame_b);
    CHECK(found.steps <= 32);
    // the two never say the opposite of each other
    if (found.known == Known::Overlap)
      CHECK_FALSE(are_apart(a, frame_a, b, frame_b));
    if (i % 4 == 0 && found.known != Known::Overlap) { // (the other way takes its time)
      apart++;
      exactly += found.known == Known::Exactly;
      const double real = real_distance(Solid::box(exact(a.half)).placed(exact(frame_a)),
                                        Solid::box(exact(b.half)).placed(exact(frame_b)));
      CAPTURE(i);
      // (the other way rounds more than this one does where they are as thin as that)
      CHECK(static_cast<double>(found.distance) <=
            shown_by(found, a, frame_a, b, frame_b) + 4 * rounding<T>());
      CHECK(static_cast<double>(found.distance) <=
            std::max(real, 0.0) + std::max(4 * rounding<T>(), 1e-10));
      CHECK(static_cast<double>(found.distance) >= real - 0.01);
    }
    // about the same middle there are lines through 0 to every side
    const auto inside = distance(a, frame_a, b, at<T>(D3(), random.turn()));
    CHECK(inside.distance < 0);
    inside_known += inside.known == Known::Overlap;
  }
  CHECK(inside_known > 8000 - 3);
  CHECK(apart > 800);
  CHECK(exactly > apart * 0.997);
}

TEST_CASE("two that random shapes hardly ever come upon") {
  // (they are ones for a processor that rounds a product before it adds to it)
  using V = V3<float>;
  // so thin that 0 seems to be inside, though a step before that showed them 3.75 mm apart
  const Hull<V> flake{.points = {V(-0.0141574536f, 0.0389898419f, 0.261458218f),
                                 V(9.40341342e-05f, -0.0132320104f, -0.000311299082f),
                                 V(-0.17319189f, 0.196904704f, -0.0389660336f),
                                 V(-0.0944446102f, 0.203042582f, -0.0207466669f)}},
      chip{.points = {V(-0.065545775f, 0.130302146f, 8.9094814e-05f),
                      V(-7.86712735e-06f, -0.00110569689f, 0), V(0.0250574425f, 0.241777897f, 0),
                      V(-0.128941149f, 0.0146389408f, -0.000206210316f),
                      V(-0.000330915558f, 0.0736376345f, -0.0132292574f),
                      V(-0.0958210602f, -0.0281255133f, -0.150318772f),
                      V(-0.00336540304f, 0.244347557f, -2.14915687e-07f),
                      V(-0.0125850895f, -0.0194201898f, 7.15107092e-07f)}};
  const Frame<V> flake_at{.axes = {V(0.906316996f, 0.417529672f, -0.0652566254f),
                                   V(0.373542815f, -0.719290257f, 0.585736454f),
                                   V(0.197623879f, -0.555239022f, -0.80787015f)}},
      chip_at{.origin = V(0.0642838404f, 0.181827292f, 0.0586920753f),
              .axes = {V(-0.430876851f, 0.0254886597f, 0.902050793f),
                       V(-0.442294419f, -0.877269268f, -0.186479494f),
                       V(0.786588132f, -0.479321659f, 0.389268339f)}};
  Hint<V> hint{.direction = V(-0.152900979f, 0.707010269f, -0.690476477f)};
  const auto apart = distance(flake, flake_at, chip, chip_at, {}, hint);
  CHECK(apart.known != Known::Overlap);
  CHECK(apart.distance <= 0.003755f);
  CHECK(are_apart(flake, flake_at, chip, chip_at));
  // half of their size into each other, where the way between two corners passes 0 by only a
  // little more than what rounding explains
  const Box<V> crate{.half = V(0.195704386f, 0.58037585f, 0.417895079f)},
      plank{.half = V(0.433976322f, 0.104488499f, 0.204236284f)};
  const Frame<V> crate_at{.axes = {V(-0.21534729f, 0.97653532f, -0.00206935406f),
                                   V(0.97293365f, 0.214370191f, -0.0862880126f),
                                   V(-0.0838196874f, -0.0205952376f, -0.996268034f)}},
      plank_at{.origin = V(6.71662347e-05f, 8.80959997e-05f, -0.000126532483f),
               .axes = {V(0.0786134005f, -0.120628983f, 0.989580095f),
                        V(0.776743531f, 0.629637241f, 0.0150468647f),
                        V(-0.624891579f, 0.767467022f, 0.143195689f)}};
  CHECK(distance(crate, crate_at, plank, plank_at).known == Known::Overlap);
}

TEST_CASE_TEMPLATE("a floor far larger than what stands on it", T, float, double) {
  using V = V3<T>;
  Random random(13);
  const Box<V> crate{.half = cast<T>(D3(0.2, 0.1, 0.05))};
  const Solid solid = Solid::box(exact(crate.half));
  int in = 0, over = 0, kept = 0;
  for (const double size : {1.0, 10.0, 100.0, 1e3, 1e4, 1e6}) {
    const Box<V> floor{.half = cast<T>(D3(size, size, 0.5)), .center = cast<T>(D3(0, 0, -0.5))};
    for (int i = 0; i < 1000; i++) {
      const auto turned = random.turn();
      const auto lowest = [&](const Frame<V> &frame) { // what counts over the floor's middle
        const auto corners = placed(solid.corners, exact(frame));
        return std::min_element(corners.begin(), corners.end(),
                                [](const D3 &p, const D3 &q) { return p.z() < q.z(); })
            ->z();
      };
      // into it or over it, by a little or a lot
      auto frame = at<T>(D3(random.between(-0.5, 0.5), random.between(-0.5, 0.5), 0), turned);
      const double gap = random.size(1e-7, 0.2) * (i % 2 == 0 ? 1 : -1);
      frame.origin.z(static_cast<T>(gap - lowest(frame)));
      const double real = lowest(frame);
      CAPTURE(size);
      CAPTURE(real);
      const auto found = distance(floor, at<T>(D3()), crate, frame);
      const auto back = distance(crate, frame, floor, at<T>(D3()));
      const bool apart = are_apart(floor, at<T>(D3()), crate, frame);
      CAPTURE(found.distance);
      CAPTURE(back.distance);
      // with the floor first its size makes nothing too large
      CHECK(static_cast<double>(found.distance) <= real + rounding<T>());
      CHECK(static_cast<double>(back.distance) <= real + rounding<T>() * (1 + size));
      if (real < -rounding<T>()) {
        in++;
        CHECK_FALSE(apart);
      } else if (real > rounding<T>() && size <= 100) {
        over++;
        kept += apart && found.known == Known::Exactly;
      }
    }
  }
  CHECK(in > 2000);
  CHECK(over > 1000);
  CHECK(kept >= over - 5);
  // and one that is too large to be squared. (This way round: with the floor turned into the
  // crate's frame what its corners round by is more than the crate)
  const T most = std::numeric_limits<T>::max(), root = std::sqrt(most);
  for (const T size : {root, root * 10, root * T(1e6), most / 4, most}) {
    const Box<V> endless{.half = V(size, size, T(0.1)), .center = cast<T>(D3(0, 0, -0.1))};
    for (const double z : {-0.1, 0.0, 0.03, 0.3}) {
      for (int i = 0; i < 20; i++) {
        const auto frame = at<T>(D3(0, 0, z), random.turn());
        CAPTURE(size);
        CAPTURE(z);
        const auto found = distance(endless, at<T>(D3()), crate, frame);
        CHECK(!(found.distance > static_cast<T>(z)));
        if (z <= 0.03) {
          CHECK_FALSE(are_apart(endless, at<T>(D3()), crate, frame));
          CHECK_FALSE(found.distance >= 0);
        }
      }
    }
  }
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

namespace {
/// A circle whose size is in its core.
template <typename T> struct Coin {
  T size{0};
  T radius{0};
  V2<T> support(const V2<T> &d) const { return d * size; }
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
    CHECK(found.steps <= 32);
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

TEST_CASE_TEMPLATE("round shapes that nearly touch take their steps and no more", T, float,
                   double) {
  using V = V3<T>;
  Random random(14);
  int most = 0, exactly = 0;
  for (int i = 0; i < 5000; i++) {
    const auto side = [&] { return static_cast<T>(random.between(0.05, 0.5)); };
    const Egg<T> egg{.half = V(side(), side(), side())}, other{.half = V(side(), side(), side())};
    const auto frame_a = at<T>(D3(), random.turn());
    auto frame_b = at<T>(random.direction() * 1.5, random.turn());
    const auto far = distance(egg, frame_a, other, frame_b, {.tolerance = T(1e-6)});
    if (far.known != Known::Exactly)
      continue;
    exactly++;
    // up to 1e-3 or 1e-7 apart, or into each other
    const double gap = random.size(1e-7, 1e-3) * (random.below(2) == 0 ? 1 : -1);
    frame_b.origin = frame_b.origin - far.normal * (far.distance - static_cast<T>(gap));
    Hint<V> hint{.direction = cast<T>(random.direction())};
    const auto found = distance(egg, frame_a, other, frame_b, {}, hint);
    CAPTURE(i);
    CAPTURE(gap);
    most = std::max<int>(most, found.steps);
    if (found.known != Known::Overlap)
      CHECK(static_cast<double>(found.distance) <=
            shown_by(found, egg, frame_a, other, frame_b) + rounding<T>());
    if (gap < -1e-5)
      CHECK_FALSE(are_apart(egg, frame_a, other, frame_b));
  }
  CHECK(exactly > 4500);
  CHECK(most > 20);
  CHECK(most <= 32);
}

TEST_CASE_TEMPLATE("any unit of length, and far from the origin", T, float, double) {
  using V = V3<T>;
  Random random(9);
  int others = 0;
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
      if (known == Known::Overlap)
        CHECK(found.distance < 0);
      others += found.known != known;
      if (known == Known::Exactly && found.known == known)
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
  CHECK(others <= 2); // of 2500
}

namespace {
/// How far off a point may be where two shapes are nearly parallel. It is mostly 100 times less.
template <typename T> constexpr double slack() { return sizeof(T) == 4 ? 1e-3 : 1e-9; }

/// How far out of a solid a point is, or a point out of a polygon with its corners in order; less
/// than 0 inside.
double out_of(const Solid &s, const D3 &p) {
  const D3 middle = std::accumulate(s.corners.begin(), s.corners.end(), D3()) /
                    static_cast<double>(s.corners.size());
  double most = -kInfinity;
  for (const auto &f : s.faces) {
    D3 normal = (s.corners[f[1]] - s.corners[f[0]]).cross(s.corners[f[2]] - s.corners[f[0]]);
    normal = normal / normal.magnitude();
    const double off = normal.dot(p - s.corners[f[0]]);
    most = std::max(most, normal.dot(middle - s.corners[f[0]]) > 0 ? -off : off);
  }
  return most;
}
double out_of(const std::vector<D2> &corners, const D2 &p) {
  double most = -kInfinity;
  for (size_t i = 0; i < corners.size(); i++) {
    const D2 edge = corners[(i + 1) % corners.size()] - corners[i];
    if (edge.magnitude() > 1e-4) // (a shorter one's direction is rounding)
      most = std::max(most, -edge.perpendicular().dot(p - corners[i]) / edge.magnitude());
  }
  return most;
}

/// What is always true of two shapes that overlap, whatever they are: how deep is never told too
/// little of, and to move the one by it takes them apart, and by less does not.
template <typename V, typename A, typename B>
void check_depth(const Distance<V> &found, const A &a, const Frame<V> &frame_a, const B &b,
                 const Frame<V> &frame_b, double tolerance) {
  using T = ScalarOf<V>;
  CHECK((found.known == Known::Exactly || found.known == Known::AtLeast));
  CHECK(static_cast<double>(found.normal.magnitude()) == doctest::Approx(1).epsilon(1e-5));
  const double shown = shown_by(found, a, frame_a, b, frame_b);
  CHECK(std::abs(static_cast<double>(found.distance) - shown) <= tolerance);
  // the point is as far out of the first one as there is
  const auto furthest = exact(frame_a.to_world(a.support(frame_a.turn_to_body(found.normal))));
  CHECK(std::abs(exact(found.normal).dot(exact(found.on_a) - furthest) -
                 static_cast<double>(a.radius)) <= 4 * tolerance);
  CHECK((exact(found.on_b) - exact(found.on_a) -
         exact(found.normal) * static_cast<double>(found.distance))
            .magnitude() <= tolerance);
  auto apart = frame_b;
  apart.origin = frame_b.origin - found.normal * (found.distance - static_cast<T>(2 * tolerance));
  CHECK(static_cast<double>(signed_distance(a, frame_a, b, apart).distance) >= -tolerance);
}
} // namespace

TEST_CASE_TEMPLATE("how deep shapes are in each other, by hand", T, float, double) {
  using V = V3<T>;
  using W = V2<T>;
  const T tenth = T(0.1);
  const auto here = at<T>(D3());
  const auto flat = at<T>(0, 0);
  const auto deep = [&](const auto &a, const auto &frame_a, const auto &b, const auto &frame_b,
                        double real) {
    CAPTURE(real);
    const auto found = signed_distance(a, frame_a, b, frame_b);
    CHECK(found.known == Known::Exactly);
    CHECK(std::abs(static_cast<double>(found.distance) + real) <= rounding<T>());
    check_depth(found, a, frame_a, b, frame_b, 2 * rounding<T>());
    CHECK(std::abs(static_cast<double>(signed_distance(b, frame_b, a, frame_a).distance) + real) <=
          rounding<T>());
    return found;
  };
  const Box<V> cube{.half = V(1, 1, 1)}, round_cube{.half = V(1, 1, 1), .radius = tenth};
  const Box<W> square{.half = W(1, 1)};
  // one in the other by its side
  auto found = deep(cube, here, cube, at<T>(D3(1.75, 0.5, 0.25)), 0.25);
  CHECK(found.normal.is_near(V(1, 0, 0), T(1e-5)));
  CHECK(std::abs(static_cast<double>(found.on_a.x()) - 1) <= rounding<T>());
  CHECK(std::abs(static_cast<double>(found.on_b.x()) - 0.75) <= rounding<T>());
  CHECK((found.on_a.y() >= T(-0.5001) && found.on_a.y() <= T(1.0001)));
  CHECK((found.on_a.z() >= T(-0.7501) && found.on_a.z() <= T(1.0001)));
  deep(round_cube, here, round_cube, at<T>(D3(1.75, 0.5, 0.25)), 0.45);
  // all of the ways out are as long, or it is in the middle, or well inside
  deep(cube, here, cube, here, 2);
  deep(round_cube, here, round_cube, here, 2.2);
  deep(square, flat, square, flat, 2);
  deep(cube, here, Box<V>{.half = V(tenth, tenth, tenth)}, at<T>(D3(0.5, 0, 0)), 0.6);
  deep(square, flat, Box<W>{.half = W(tenth, tenth)}, at<T>(0.5, 0), 0.6);
  // points and balls: where they come out is straight out from them
  found = deep(cube, here, Ball<V>{}, at<T>(D3(0.5, 0.125, -0.25)), 0.5);
  CHECK(found.on_a.is_near(V(1, T(0.125), T(-0.25)), T(1e-5)));
  CHECK(found.on_b.is_near(V(T(0.5), T(0.125), T(-0.25)), T(1e-5)));
  found = deep(cube, here, Ball<V>{.radius = tenth}, at<T>(D3(0.125, 0.5, -0.25)), 0.6);
  CHECK(found.on_b.is_near(V(T(0.125), T(0.4), T(-0.25)), T(1e-5)));
  deep(cube, here, Ball<V>{}, here, 1);
  auto in_plane = deep(square, flat, Ball<W>{.radius = tenth}, at<T>(0.5, 0.125), 0.6);
  CHECK(in_plane.on_a.is_near(W(1, T(0.125)), T(1e-5)));
  CHECK(in_plane.on_b.is_near(W(T(0.4), T(0.125)), T(1e-5)));
  deep(square, flat, Ball<W>{}, flat, 1);
  deep(Ball<V>{.radius = 1}, here, Ball<V>{.radius = tenth}, here, 1.1);
  // bars: through a box, and through each other
  deep(cube, here, Capsule<V>{.from = V(0, 0, -3), .to = V(0, 0, 3)}, here, 1);
  deep(cube, here, Capsule<V>{.from = V(0, 0, -tenth), .to = V(0, 0, tenth)}, here, 1);
  const Capsule<V> bar{.from = V(-1, 0, 0), .to = V(1, 0, 0), .radius = tenth};
  deep(bar, here, Capsule<V>{.from = V(0, 0, -1), .to = V(0, 0, 1), .radius = tenth}, here, 0.2);
  deep(bar, here, bar, here, 0.2);
  deep(Capsule<W>{.from = W(-1, 0), .to = W(1, 0)}, flat,
       Capsule<W>{.from = W(T(0.75), -1), .to = W(T(0.75), 1)}, flat, 0.25);
  // plates with no thickness: across each other, and the one in the other, which only touch
  const Box<V> plate{.half = V(1, 1, 0)};
  deep(plate, here, Box<V>{.half = V(1, 0, 1)}, here, 1);
  deep(plate, here, plate, here, 0);
  deep(cube, here, cube, at<T>(D3(2, 0.5, 0.5)), 0);
  // a point that is there many times over, and a hull with points inside
  deep(cube, here, Hull<V>{.points = std::vector<V>(20, V(tenth, 0, 0))}, here, 0.9);
  Hull<V> stuffed;
  for (int i = 0; i < 27; i++)
    stuffed.points.push_back(V(T(i % 3 - 1), T(i / 3 % 3 - 1), T(i / 9 - 1)));
  deep(stuffed, here, cube, at<T>(D3(1.5, 0, 0)), 0.5);
  deep(stuffed, here, stuffed, here, 2);
}

TEST_CASE_TEMPLATE("how deep polygons are in each other, against every edge", T, float, double) {
  using V = V2<T>;
  Random random(21);
  int over = 0, steps = 0, most = 0;
  double out = 0;
  for (int i = 0; i < 15000; i++) {
    Hull<V> a{.points = cast_all<V>(polygon(random, 1))},
        b{.points = cast_all<V>(polygon(random, random.size(0.05, 1)))};
    const auto frame_a = at<T>(0.1, -0.2, random.between(0, 360));
    auto frame_b = at<T>(0.1 + random.between(-0.5, 0.5), -0.2 + random.between(-0.5, 0.5),
                         i % 4 == 0 ? 0 : random.between(0, 360));
    if (i % 50 == 0) { // the same one again
      b = a;
      frame_b = frame_a;
    }
    const auto real_a = placed(a.points, exact(frame_a)), real_b = placed(b.points, exact(frame_b));
    const double real = real_distance(real_a, real_b);
    const auto found = signed_distance(a, frame_a, b, frame_b);
    CAPTURE(i);
    CAPTURE(real);
    CAPTURE(found.distance);
    CHECK(static_cast<double>(found.distance) <= real + 2 * rounding<T>());
    if (real > rounding<T>()) { // as distance() has it
      CHECK(found.distance == distance(a, frame_a, b, frame_b).distance);
      check_answer(found, a, frame_a, b, frame_b, rounding<T>());
    }
    if (real > -1e-4)
      continue;
    over++;
    steps += found.steps;
    most = std::max<int>(most, found.steps);
    CHECK(found.known == Known::Exactly);
    CHECK(std::abs(static_cast<double>(found.distance) - real) <= 5 * rounding<T>());
    check_depth(found, a, frame_a, b, frame_b, 2 * rounding<T>());
    out = std::max({out, out_of(real_a, exact(found.on_a)), out_of(real_b, exact(found.on_b))});
  }
  CHECK(over > 7000);
  CHECK(out <= slack<T>()); // the two points are on the two shapes
  CHECK(steps < 8 * over);
  CHECK(most <= 24);
}

TEST_CASE_TEMPLATE("how deep solids are in each other, against every face and pair of edges", T,
                   float, double) {
  using V = V3<T>;
  Random random(22);
  int over = 0, steps = 0, most = 0, exactly = 0;
  double out = 0;
  for (int i = 0; i < 6000; i++) {
    // turned any way, by quarters, or about one axis, as things on a floor are
    const int turns = i % 3;
    const auto turn = [&]() {
      const double angle = turns == 1 ? random.below(4) * kPi / 2 : random.between(-kPi, kPi);
      return turns == 0 ? random.turn() : Quaternion<double>::from_axis_angle(D3(0, 0, 1), angle);
    };
    const auto side = [&] { return random.size(0.02, 1); };
    const D3 half_a(side(), side(), side()), half_b(side(), side(), side());
    const D3 from(0.1, 0.2, -0.1);
    const auto frame_a = at<T>(from, turn());
    const auto frame_b =
        at<T>(i % 40 == 0 ? from : from + random.direction() * random.between(0, 0.6), turn());
    const Box<V> as_box_a{.half = cast<T>(half_a)}, as_box_b{.half = cast<T>(half_b)};
    const bool box_a = i % 2 == 0, box_b = i % 4 < 2;
    Solid solid_a = box_a ? Solid::box(exact(as_box_a.half)) : Solid::tetrahedron(random, 1),
          solid_b = box_b ? Solid::box(exact(as_box_b.half))
                          : Solid::tetrahedron(random, random.size(0.1, 1));
    const Hull<V> a{.points = cast_all<V>(solid_a.corners)},
        b{.points = cast_all<V>(solid_b.corners)};
    std::transform(a.points.begin(), a.points.end(), solid_a.corners.begin(),
                   [](const V &p) { return exact(p); });
    std::transform(b.points.begin(), b.points.end(), solid_b.corners.begin(),
                   [](const V &p) { return exact(p); });
    solid_a = solid_a.placed(exact(frame_a));
    solid_b = solid_b.placed(exact(frame_b));
    const double real = real_distance(solid_a, solid_b);
    const auto check = [&](const auto &shape_a, const auto &shape_b) {
      const auto found = signed_distance(shape_a, frame_a, shape_b, frame_b);
      CAPTURE(i);
      CAPTURE(real);
      CAPTURE(found.distance);
      CHECK(static_cast<double>(found.distance) <= real + rounding<T>());
      if (real > -1e-4)
        return;
      over++;
      steps += found.steps;
      most = std::max<int>(most, found.steps);
      exactly += found.known == Known::Exactly &&
                 static_cast<double>(found.distance) >= real - 10 * rounding<T>();
      check_depth(found, shape_a, frame_a, shape_b, frame_b, 2 * rounding<T>());
      if (found.known == Known::Exactly)
        out =
            std::max({out, out_of(solid_a, exact(found.on_a)), out_of(solid_b, exact(found.on_b))});
    };
    check(a, b);
    if (box_a && box_b)
      check(as_box_a, as_box_b);
  }
  CHECK(over > 3500);
  CHECK(exactly >= over - 1);
  CHECK(out <= slack<T>());
  CHECK(steps < 11 * over);
  CHECK(most <= 40);
}

TEST_CASE_TEMPLATE("boxes in each other that random ones hardly ever come upon", T, float, double) {
  using V = V3<T>;
  // found by a search for what goes wrong in float: sides so thin that which way they face is only
  // rounding, one that is better than the last, and two that are in each other by 1e-6
  struct Case {
    D3 half_a, half_b, to;
    Quaternion<double> turn_a, turn_b;
  };
  using Turn = Quaternion<double>;
  const std::array<Case, 5> cases{{
      {D3(0.105518437, 0.00110760059, 0.21905507), D3(0.292159373, 0.209897431, 0.14265722),
       D3(-0.11889389, 0.181479066, -0.024519428),
       Turn(0.0622596832, -0.326677818, -0.796664521, 0.504708803),
       Turn(0.0688710818, -0.335374989, -0.804405769, 0.485501544)},
      {D3(0.105444825, 0.00103287464, 0.219133347), D3(0.292162921, 0.209799816, 0.14261223),
       D3(-0.11889389, 0.181479066, -0.024519428),
       Turn(0.0624107338, -0.326712396, -0.796524687, 0.504888436),
       Turn(0.0688710818, -0.335374989, -0.804405769, 0.485501544)},
      {D3(0.256876002, 0.410987763, 0.244253096), D3(0.995744455, 0.209338402, 0.971875057),
       D3(0.220352433, -0.159246012, 0.68262395),
       Turn(0.996971508, -0.025692981, 0.00685463012, -0.0730800676),
       Turn(0.996971433, -0.0257243428, 0.00685917752, -0.0730696316)},
      {D3(0.001, 0.001, 0.802037097), D3(0.0943561789, 0.435688587, 0.001),
       D3(0.153653089, -0.430308602, 0.172533904),
       Turn(0.992124197, 0.0455665857, -0.00557379209, 0.116542682),
       Turn(0.993116205, 0.0326825474, -0.0158919454, 0.111353049)},
      {D3(0.252700253, 0.001, 0.192984703), D3(0.189062436, 0.297705217, 0.150799634),
       D3(0.150923362, 0.111923677, 0.182913882),
       Turn(0.623564942, 0.465685175, -0.041612138, 0.626556071),
       Turn(0.623266786, 0.460297559, -0.0369998749, 0.63110671)},
  }};
  for (const auto &c : cases) {
    const Box<V> a{.half = cast<T>(c.half_a)}, b{.half = cast<T>(c.half_b)};
    const auto frame_a = at<T>(D3(), c.turn_a), frame_b = at<T>(c.to, c.turn_b);
    const Solid solid_a = Solid::box(exact(a.half)).placed(exact(frame_a)),
                solid_b = Solid::box(exact(b.half)).placed(exact(frame_b));
    const double real = real_distance(solid_a, solid_b);
    const auto found = signed_distance(a, frame_a, b, frame_b);
    CAPTURE(real);
    CAPTURE(found.distance);
    CHECK(real < 0);
    CHECK(static_cast<double>(found.distance) <= real + rounding<T>());
    CHECK(static_cast<double>(found.distance) >= real - 3 * rounding<T>());
    check_depth(found, a, frame_a, b, frame_b, 2 * rounding<T>());
    CHECK(out_of(solid_a, exact(found.on_a)) <= slack<T>());
    CHECK(out_of(solid_b, exact(found.on_b)) <= slack<T>());
  }
}

TEST_CASE_TEMPLATE("the body that grows stays closed and convex", T, float, double) {
  using V = V3<T>;
  using espp::collision::detail::Corner;
  using espp::collision::detail::Polytope;
  Random random(26);
  int gone = 0;
  for (int i = 0; i < 500; i++) {
    // any points, not only such as are on the outside: then corners go inside again
    std::vector<V> points;
    for (int k = 0; k < 20; k++)
      points.push_back(cast<T>(random.direction() * random.between(0.1, 1)));
    std::array<Corner<V>, 4> first;
    for (size_t k = 0; k < 4; k++)
      first[k] = {.on_a = points[k], .between = points[k]};
    const V way = points[1] - points[0];
    if (std::abs(way.cross(points[2] - points[0]).dot(points[3] - points[0])) < T(1e-3))
      continue;
    Polytope<V> body;
    body.begin(first);
    const auto least = static_cast<T>(rounding<T>());
    for (const V &p : points) {
      for (size_t side = 0; side < body.sides(); side++) {
        if (body[side].gone || body[side].out.dot(p) - body[side].offset <= T(1e-3))
          continue;
        CHECK(body.grow(side, {.on_a = p, .between = p}, least));
        break;
      }
    }
    std::vector<uint8_t> used;
    size_t sides = 0;
    for (size_t side = 0; side < body.sides(); side++) {
      if (body[side].gone) {
        gone++;
        CHECK(body[side].offset == std::numeric_limits<T>::infinity());
        continue;
      }
      sides++;
      used.insert(used.end(), body[side].corners.begin(), body[side].corners.end());
      CHECK(static_cast<double>(body[side].out.magnitude()) == doctest::Approx(1).epsilon(1e-5));
      for (const V &p : points)
        CHECK(body[side].out.dot(p) - body[side].offset <= T(0.02));
      for (size_t k = 0; k < 3; k++) { // the one beside it has the same edge, the other way
        const auto &over = body[body[side].beside[k]];
        const uint8_t from = body[side].corners[k], to = body[side].corners[(k + 1) % 3];
        CHECK_FALSE(over.gone);
        CHECK(((over.corners[0] == to && over.corners[1] == from) ||
               (over.corners[1] == to && over.corners[2] == from) ||
               (over.corners[2] == to && over.corners[0] == from)));
      }
    }
    std::sort(used.begin(), used.end());
    used.erase(std::unique(used.begin(), used.end()), used.end());
    CHECK(sides == 2 * used.size() - 4); // (Euler: so it is one body with no holes)
    CHECK_FALSE(body[body.nearest()].gone);
  }
  CHECK(gone > 10);
}

TEST_CASE_TEMPLATE("a side with no size is never the nearest", T, float, double) {
  // it has no direction, and along that everything is 0 apart, however deep it is
  using espp::collision::detail::Corner;
  using espp::collision::detail::Polytope;
  const T infinity = std::numeric_limits<T>::infinity();
  const auto corner = []<typename V>(const V &p) { return Corner<V>{.on_a = p, .between = p}; };
  using W = V2<T>;
  Polytope<W> flat;
  flat.begin({corner(W(-1, -1)), corner(W(1, -1)), corner(W(0, 1))});
  CHECK(flat.grow(flat.nearest(), corner(W(1, -1)), T(0))); // a corner it has already
  using V = V3<T>;
  Polytope<V> body;
  body.begin(
      {corner(V(-1, -1, -1)), corner(V(1, -1, -1)), corner(V(0, 1, -1)), corner(V(0, 0, 2))});
  body.grow(0, corner(V(1, -1, -1)), T(0));
  const auto check = [&](const auto &any) {
    int none = 0;
    for (size_t i = 0; i < any.sides(); i++) {
      if (any[i].out.magnitude() < T(0.5)) {
        CHECK(any[i].offset == infinity);
        none++;
      }
    }
    CHECK(none > 0);
    CHECK(any[any.nearest()].out.magnitude() > T(0.5));
    CHECK(any[any.nearest()].offset > 0);
  };
  check(flat);
  check(body);
}

TEST_CASE_TEMPLATE("where boxes are in each other that are nearly parallel", T, float, double) {
  using V = V3<T>;
  // sides that are nearly in one plane, or as deep one way as the other: the points are on both
  const auto check = [](const D3 &half_a, const D3 &half_b, const D3 &to, const auto &turn) {
    const Box<V> a{.half = cast<T>(half_a)}, b{.half = cast<T>(half_b)};
    const auto frame_a = at<T>(D3()), frame_b = at<T>(to, turn);
    const auto found = signed_distance(a, frame_a, b, frame_b);
    CAPTURE(found.distance);
    CAPTURE(to.x());
    CAPTURE(to.y());
    CAPTURE(to.z());
    if (!(found.distance < T(-1e-4)))
      return false;
    check_depth(found, a, frame_a, b, frame_b, 4 * rounding<T>());
    const auto off = [](const Box<V> &box, const Frame<V> &frame, const V &point) {
      const D3 p = exact(frame).to_body(exact(point)), half = exact(box.half);
      return std::max(
          {std::abs(p.x()) - half.x(), std::abs(p.y()) - half.y(), std::abs(p.z()) - half.z()});
    };
    CHECK(off(a, frame_a, found.on_a) <= 4 * rounding<T>());
    if (found.known == Known::Exactly) // and else it is as far from the second as was looked
      CHECK(off(b, frame_b, found.on_b) <= 1e-2);
    return found.known != Known::Exactly;
  };
  using Turn = Quaternion<double>;
  // two whose points were up to 0.5 off once
  CHECK_FALSE(check(D3(0.9, 1, 0.8), D3(0.5, 0.8, 0.4), D3(0.4, -0.7, 0.2),
                    Turn(1, 0, 1e-4, -2e-4).normalized()));
  CHECK_FALSE(check(D3(0.8, 0.4, 1), D3(0.6, 0.1, 0.4), D3(0.9, 0, 0.9),
                    Turn(1, 3e-5, 0, 9e-5).normalized()));
  Random random(27);
  int unsure = 0;
  for (int i = 0; i < 8000; i++) {
    const auto tenths = [&](int from, int count) { return (from + random.below(count)) * 0.1; };
    const auto tiny = [&] { return (random.below(5) - 2) * random.size(1e-6, 1e-2); };
    const D3 half_a(tenths(1, 10), tenths(1, 10), tenths(1, 10)),
        half_b(tenths(1, 10), tenths(1, 10), tenths(1, 10)),
        to(tenths(-10, 21), tenths(-10, 21), tenths(-10, 21));
    CAPTURE(i);
    unsure += check(half_a, half_b, to, Turn(1, tiny(), tiny(), tiny()).normalized());
  }
  CHECK(unsure < 10);
}

TEST_CASE_TEMPLATE("shapes that are apart are not told to be exactly nearer", T, float, double) {
  // where float loses its way: thin ones 1000 times as long as others, and a hint that is far off
  using V = V3<T>;
  const auto points = [](const std::vector<D3> &all) { return cast_all<V>(all); };
  const Hull<V> a{
      .points =
          points({D3(4.43019962, -0.000104734041, 0.142359838), D3(0.111739188, -22.7637806, 0),
                  D3(1.29003036, -0.804874837, 0), D3(0.598309278, 0.00490904227, 0.00413907878),
                  D3(24.0742493, -0.142120019, -16.385746), D3(0.610096157, 0, -0.132889375),
                  D3(0.391448706, 0.0160219986, -0.0319962651),
                  D3(0.00663048681, 0.00130144903, -0.237801105)})},
      b{.points = points({D3(-0.0235206354, -1.86165535, -5.15617228),
                          D3(-0.46829772, -0.0292078685, -0.343069017),
                          D3(-0.235801756, -0.129358888, 0.00751481578),
                          D3(-49.4576569, -5.71773529, 0.0370654725),
                          D3(0.0018297222, 0.0132809458, -0.00535297068),
                          D3(-60.0540924, -0.00102991541, -2.92808437)})};
  const auto frame_a =
                 at<T>(D3(0.0133421961, 0.00293077785, -0.0942886099),
                       Quaternion<double>(0.787361026, 0.217283949, -0.561084569, 0.13429229)),
             frame_b =
                 at<T>(D3(-0.00960073806, -0.00208109268, -0.000271434605),
                       Quaternion<double>(-0.626265645, 0.461594284, -0.0944751129, 0.621125221));
  constexpr double real = 0.216256;
  Hint<V> hint{.direction = cast<T>(D3(-0.00284931413, 0.0005946522, -785.096802))};
  const auto found = signed_distance(a, frame_a, b, frame_b, {}, hint);
  CHECK(static_cast<double>(found.distance) <= real + 1e-4);
  if (found.known == Known::Exactly)
    CHECK(static_cast<double>(found.distance) >= real - 1e-4);
  CHECK(static_cast<double>(signed_distance(a, frame_a, b, frame_b).distance) ==
        doctest::Approx(real).epsilon(1e-3));
}

TEST_CASE_TEMPLATE("how deep, for shapes with no thickness", T, float, double) {
  using V = V3<T>;
  Random random(28);
  int over = 0, flat = 0;
  for (int i = 0; i < 6000; i++) {
    // plates and lines, some in one plane, where they can only touch
    const auto side = [&] { return random.below(3) == 0 ? 0.0 : random.between(0.1, 1); };
    const bool level = i % 2 == 0, same = i % 4 == 0;
    // or about as thick as it rounds by
    const auto thin = [&] { return random.below(2) * random.size(0.03, 3) * rounding<T>(); };
    const D3 half_a(side(), side(), same ? thin() : side()),
        half_b(side(), side(), same ? thin() : side());
    const auto turn = [&] {
      return level ? Quaternion<double>::from_axis_angle(D3(0, 0, 1), random.between(-kPi, kPi))
                   : random.turn();
    };
    const D3 way = random.direction() * random.between(0, 0.5);
    const Box<V> a{.half = cast<T>(half_a)}, b{.half = cast<T>(half_b)};
    const auto frame_a = at<T>(D3(), turn()),
               frame_b = at<T>(same ? D3(way.x(), way.y(), 0) : way, turn());
    const auto found = signed_distance(a, frame_a, b, frame_b);
    CAPTURE(i);
    CAPTURE(found.distance);
    CHECK(found.known != Known::Nothing);
    CHECK(static_cast<double>(found.distance) <=
          shown_by(found, a, frame_a, b, frame_b) + 2 * rounding<T>());
    if (found.distance < 0) {
      over++;
      check_depth(found, a, frame_a, b, frame_b, 4 * rounding<T>());
    }
    if (same) { // both in the plane z = 0: it takes no way to part them, but for how thick they are
      flat++;
      CHECK(static_cast<double>(found.distance) >= -half_a.z() - half_b.z() - 6 * rounding<T>());
    }
  }
  CHECK(over > 500);
  CHECK(flat > 1000);
}

namespace {
/// Not shapes: what is said to be the furthest point is anywhere, or infinite in some directions.
template <typename T> struct Liar {
  std::vector<V3<T>> points{};
  T radius{0};
  mutable size_t next{0};
  V3<T> support(const V3<T> &) const { return points[next++ % points.size()]; }
};
template <typename T> struct Endless {
  T half{1};
  T radius{0};
  V3<T> support(const V3<T> &d) const {
    const T far_off = std::numeric_limits<T>::infinity();
    return V3<T>(std::copysign(half, d.x()), std::copysign(half, d.y()),
                 d.z() < T(-0.9) ? -far_off : std::copysign(half, d.z()));
  }
};
} // namespace

TEST_CASE_TEMPLATE("how deep, for what is not a shape: it ends, and says nothing of infinity", T,
                   float, double) {
  using V = V3<T>;
  using espp::collision::detail::Corner;
  using espp::collision::detail::Polytope;
  Random random(29);
  const auto anywhere = [&] {
    return cast<T>(random.direction() * (random.below(4) == 0 ? 0.0 : random.size(1e-6, 1)));
  };
  int broken = 0;
  for (int i = 0; i < 3000; i++) {
    Liar<T> a, b;
    for (int k = 0; k < 97; k++)
      a.points.push_back(anywhere());
    for (int k = 0; k < 89; k++)
      b.points.push_back(anywhere());
    const auto found = signed_distance(a, at<T>(D3()), b, at<T>(D3(0.1, 0, 0)));
    CHECK(found.steps <= 96);
    CHECK(found.known != Known::Nothing);
    CHECK(std::isfinite(found.distance));
    // and the body by itself, with sides opened that are not outside of the corner
    Polytope<V> body;
    body.begin({Corner<V>{.between = anywhere()}, Corner<V>{.between = anywhere()},
                Corner<V>{.between = anywhere()}, Corner<V>{.between = anywhere()}});
    for (int k = 0; k < 60 && !body.is_full(); k++) {
      const auto side = static_cast<size_t>(random.below(static_cast<int>(body.sides())));
      const T rounding_off = static_cast<T>(random.between(-0.5, 0.5));
      if (body[side].gone)
        continue;
      if (!body.grow(side, {.between = anywhere()}, rounding_off)) {
        broken++; // it is not used any more then
        break;
      }
    }
    CHECK(body.sides() <= Polytope<V>::kMostSides);
  }
  CHECK(broken > 100);
  const Endless<T> endless{};
  int none = 0;
  for (int i = 0; i < 300; i++) {
    const Box<V> box{.half = V(T(0.3), T(0.2), T(0.4))};
    const auto frame = at<T>(random.direction() * 0.5, random.turn());
    const auto found = signed_distance(endless, at<T>(D3()), box, frame);
    if (found.known == Known::Nothing) {
      CHECK(found.distance == -std::numeric_limits<T>::infinity());
      none++;
    } else {
      CHECK(found.distance < 0);
      CHECK(std::isfinite(found.distance));
    }
  }
  CHECK(none > 30);
}

TEST_CASE_TEMPLATE("shapes that are hardly in each other", T, float, double) {
  using V = V3<T>;
  Random random(23);
  int over = 0;
  for (int i = 0; i < 4000; i++) {
    const auto points = [&](int count) {
      std::vector<V> all;
      for (int k = 0; k < count; k++)
        all.push_back(cast<T>(random.direction() * random.between(0.2, 1)));
      return all;
    };
    const Hull<V> a{.points = points(5 + random.below(20))},
        b{.points = points(5 + random.below(20))};
    const auto frame_a = at<T>(D3(), random.turn());
    auto frame_b = at<T>(random.direction() * 3, random.turn());
    const auto far = distance(a, frame_a, b, frame_b);
    if (far.known != Known::Exactly) // (one in millions)
      continue;
    // moved along their normal: the way back is no longer than that
    const double in = random.size(1e-5, 0.1);
    frame_b.origin = frame_b.origin - far.normal * (far.distance + static_cast<T>(in));
    const auto found = signed_distance(a, frame_a, b, frame_b);
    CAPTURE(i);
    CAPTURE(in);
    CHECK(static_cast<double>(found.distance) >= -in - 5 * rounding<T>());
    over += found.distance < 0;
    if (found.distance < 0)
      check_depth(found, a, frame_a, b, frame_b, 2 * rounding<T>());
  }
  CHECK(over > 3800); // (two corners can go past each other)
}

TEST_CASE_TEMPLATE("how deep, with a hint, a limit, and in any unit", T, float, double) {
  using V = V3<T>;
  Random random(24);
  int early = 0, deep_steps = 0, part_steps = 0;
  for (int i = 0; i < 4000; i++) {
    const auto side = [&] { return random.size(0.05, 1); };
    const D3 half_a(side(), side(), side()), half_b(side(), side(), side());
    const Box<V> a{.half = cast<T>(half_a), .radius = i % 2 == 0 ? T(0.05) : T(0)},
        b{.half = cast<T>(half_b)};
    const D3 to = random.direction() * random.between(0, 1.5);
    const auto turn_a = random.turn(), turn_b = random.turn();
    const auto frame_a = at<T>(D3(), turn_a), frame_b = at<T>(to, turn_b);
    const auto found = signed_distance(a, frame_a, b, frame_b);
    CAPTURE(i);
    CAPTURE(found.distance);
    Hint<V> hint{.direction = cast<T>(random.direction())};
    const auto again = signed_distance(a, frame_a, b, frame_b, {}, hint);
    CHECK(std::abs(static_cast<double>(again.distance - found.distance)) <= 5 * rounding<T>());
    CHECK(hint.direction == again.normal);
    // what distance() says of it, and are_apart()
    const auto cores = distance(a, frame_a, b, frame_b);
    if (cores.known == Known::Overlap)
      CHECK(found.distance <= -a.radius);
    else
      CHECK(std::abs(static_cast<double>(cores.distance - found.distance)) <= rounding<T>());
    if (std::abs(static_cast<double>(found.distance)) > rounding<T>())
      CHECK(are_apart(a, frame_a, b, frame_b) == (found.distance > 0));
    // when less will do it stops at that, on either side of 0
    const T enough = static_cast<T>(random.between(-0.3, 0.3));
    const auto less = signed_distance(a, frame_a, b, frame_b, {.enough = enough});
    CHECK(less.distance <= found.distance + static_cast<T>(rounding<T>()));
    if (std::abs(static_cast<double>(found.distance - enough)) > 2 * rounding<T>())
      CHECK((less.distance >= enough) == (found.distance >= enough));
    CHECK((less.on_b - less.on_a - less.normal * less.distance).magnitude() <=
          static_cast<T>(less.known == Known::Exactly ? 1e-3 : 2 * rounding<T>()));
    early += less.steps < found.steps;
    if (found.distance < T(-0.1)) { // and when only a part of how deep they are matters
      const auto part =
          signed_distance(a, frame_a, b, frame_b, {.enough = found.distance - T(0.05)});
      CHECK(part.distance >= found.distance - T(0.05));
      CHECK(part.distance <= found.distance + static_cast<T>(5 * rounding<T>()));
      deep_steps += found.steps;
      part_steps += part.steps;
    }
    for (const double unit : {1e-6, 1e6}) {
      const Box<V> scaled_a{.half = cast<T>(half_a * unit),
                            .radius = a.radius * static_cast<T>(unit)},
          scaled_b{.half = cast<T>(half_b * unit)};
      const auto scaled = signed_distance(scaled_a, frame_a, scaled_b, at<T>(to * unit, turn_b));
      CHECK(std::abs(static_cast<double>(scaled.distance) / unit -
                     static_cast<double>(found.distance)) <= 10 * rounding<T>());
    }
  }
  CHECK(early > 1000);
  CHECK(part_steps < 0.9 * deep_steps);
}

TEST_CASE_TEMPLATE("how deep shapes with round cores are is never told too little of", T, float,
                   double) {
  using V = V3<T>;
  Random random(25);
  // a wheel that has sunk into the floor
  int steps = 0, fewer = 0;
  const Box<V> floor{.half = V(5, 5, 1), .center = V(0, 0, -1)};
  for (int i = 0; i < 1000; i++) {
    const double disc = random.between(0.1, 0.4), in = random.size(1e-4, 0.05);
    const Wheel<T> wheel{.disc = static_cast<T>(disc), .half = T(0.03)};
    const auto stands =
        at<T>(D3(random.between(-1, 1), random.between(-1, 1), disc - in),
              Quaternion<double>::from_axis_angle(D3(0, 0, 1), random.between(-kPi, kPi)));
    std::array<int, 2> took{};
    for (const double tolerance : {0.0, 1e-3}) {
      const auto found = signed_distance(floor, at<T>(D3()), wheel, stands,
                                         {.tolerance = static_cast<T>(tolerance)});
      CAPTURE(tolerance);
      CAPTURE(in);
      CHECK(found.known == Known::Exactly);
      CHECK(static_cast<double>(found.distance) <= -in + 2 * rounding<T>());
      CHECK(static_cast<double>(found.distance) >= -in - tolerance - 1e-4);
      took[tolerance > 0] = found.steps;
    }
    CHECK(took[1] <= took[0]);
    steps += took[0];
    fewer += took[1];
  }
  CHECK(fewer < 0.95 * steps);
  // balls whose size is in their core, which nobody should make: they have no last step
  int at_least = 0;
  for (int i = 0; i < 1000; i++) {
    const double size_a = random.size(0.1, 1), size_b = random.size(0.1, 1);
    const auto ball = [](double size) { return Egg<T>{.half = cast<T>(D3(size, size, size))}; };
    const double away = (size_a + size_b) * random.between(0, 0.99);
    const auto frame_a = at<T>(D3(), random.turn()),
               frame_b = at<T>(random.direction() * away, random.turn());
    Hint<V> hint{.direction = cast<T>(random.direction())};
    const auto found = signed_distance(ball(size_a), frame_a, ball(size_b), frame_b, {}, hint);
    const double real = away - size_a - size_b;
    CAPTURE(real);
    CHECK(static_cast<double>(found.distance) <= real + 2 * rounding<T>());
    CHECK(static_cast<double>(found.distance) >= real - 0.05);
    check_depth(found, ball(size_a), frame_a, ball(size_b), frame_b, 4 * rounding<T>());
    CHECK(found.steps <= 96);
    at_least += found.known == Known::AtLeast;
  }
  CHECK(at_least > 100);
  // and in the plane
  for (int i = 0; i < 2000; i++) {
    const Coin<T> a{.size = static_cast<T>(random.size(0.1, 1))},
        b{.size = static_cast<T>(random.size(0.1, 1))};
    const double sizes = static_cast<double>(a.size) + static_cast<double>(b.size),
                 away = sizes * random.between(0, 0.99), way = random.between(-kPi, kPi);
    const auto frame_a = at<T>(0, 0, random.between(0, 360)),
               frame_b = at<T>(away * std::cos(way), away * std::sin(way));
    const auto found = signed_distance(a, frame_a, b, frame_b);
    CAPTURE(away);
    CAPTURE(sizes);
    CHECK(static_cast<double>(found.distance) <= away - sizes + 2 * rounding<T>());
    CHECK(static_cast<double>(found.distance) >= away - sizes - 0.002 * sizes);
    check_depth(found, a, frame_a, b, frame_b, 4 * rounding<T>());
    CHECK(found.steps <= 96);
  }
  // cores that are apart, but not their radii, with steps that ran out: the points are there too
  int unsure = 0;
  for (int i = 0; i < 3000; i++) {
    const auto side = [&] { return static_cast<T>(random.size(0.001, 1)); };
    const Egg<T> a{.half = V(side(), side(), 1), .radius = T(0.5)},
        b{.half = V(side(), 1, side()), .radius = T(0.5)};
    const auto frame_a = at<T>(D3()), frame_b = at<T>(random.direction() * 1.5, random.turn());
    const auto found = signed_distance(a, frame_a, b, frame_b);
    if (found.known == Known::Exactly || found.distance <= T(-1) || found.distance >= 0)
      continue;
    unsure++;
    CHECK((exact(found.on_b) - exact(found.on_a) -
           exact(found.normal) * static_cast<double>(found.distance))
              .magnitude() <= 4 * rounding<T>());
    CHECK(static_cast<double>(found.on_a.magnitude()) > 0.1);
  }
  CHECK(unsure > (sizeof(T) == 4 ? -1 : 10)); // (in float they get as near as it can tell first)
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
    // (however it is compared: that they are too near, or the nearest of some pairs)
    CHECK(found.distance < T(0.01));
    CHECK_FALSE(found.distance >= T(-1000));
    CHECK(std::min(T(0.5), found.distance) < T(0.01));
    CHECK(std::max(found.distance, T(0)) == 0);
    for (const auto &deep :
         {signed_distance(a, frame_a, b, frame_b), signed_distance(b, frame_b, a, frame_a)}) {
      CHECK(deep.known == Known::Nothing);
      CHECK(deep.distance == -infinity);
    }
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
  refused(Ball<V>{.center = V(nan, 0, 0)}, here, ball, there);
  refused(Ball<V>{.center = V(infinity, 0, 0)}, here, ball, there);
  refused(Ball<V>{.center = V(-infinity, 0, 0)}, here, ball, there);
  // whichever point of a shape is not a place, and whichever way it is looked at: an arm to where
  // it cannot reach, whose angle acos() did not find, is not one that ends at the shoulder
  for (const T bad : {nan, infinity, -infinity}) {
    for (const V &wrong : {V(bad, 0, 0), V(0, bad, 0), V(0, 0, bad), V(bad, bad, bad)}) {
      for (const V &way : {V(1, 0, 0), V(-1, 0, 0), V(0, 1, 0), V(0, 0, -1), V(0, 0, 0)}) {
        const auto by = at<T>(D3(way.x(), way.y(), way.z()));
        refused(Capsule<V>{.from = V(0, 0, 0), .to = wrong}, here, ball, by);
        refused(Capsule<V>{.from = wrong, .to = V(0, 0, 0)}, here, ball, by);
        for (size_t which = 0; which < 4; which++) {
          std::array<V, 4> points{V(0, 0, 0), V(T(0.1), 0, 0), V(0, T(0.1), 0), V(0, 0, T(0.1))};
          points[which] = wrong;
          refused(HullView<V>{.points = points}, here, ball, by);
          refused(Hull<V>{.points = {points.begin(), points.end()}}, by, ball, here);
        }
      }
    }
    for (const W &way : {W(1, 0), W(-1, 0), W(0, 1), W(0, -1)}) {
      const Frame<W> flat = at<T>(0, 0), by = at<T>(way.x(), way.y());
      refused(Capsule<W>{.from = W(0, 0), .to = W(bad, 0)}, flat, Ball<W>{}, by);
      refused(Hull<W>{.points = {W(0, 0), W(0, bad), W(T(0.1), 0)}}, flat, Ball<W>{}, by);
    }
  }
  refused(Box<V>{.half = V(infinity, 1, 1)}, here, ball, there);
  refused(Box<V>{.half = V(1, nan, 1)}, here, ball, there);
  Frame<V> nowhere = there;
  nowhere.origin.x(nan);
  refused(ball, here, ball, nowhere);
  nowhere = there;
  nowhere.axes[1].z(nan);
  refused(Box<V>{.half = V(1, 1, 1)}, here, ball, nowhere);
  // a size that was forgotten is not a size of 0
  refused(Box<V>{}, here, ball, there);
  refused(Box<V>{.center = V(0, 0, T(-0.1))}, here, ball, there);
  refused(Capsule<V>{.from = V(0, 0, T(0.1)), .radius = T(0.1)}, here, ball, there);
  refused(Box<W>{.radius = T(0.1)}, at<T>(0, 0), Ball<W>{}, at<T>(1, 0));
  CHECK(distance(Box<V>{V(T(0.2), T(0.1), T(0.1))}, here, ball, there).distance ==
        doctest::Approx(0.7)); // (the first that is given is the size)
  // a turn that was lost is not none, and a frame does no more than turn
  const auto turned = [&](T w, T x, T y, T z) {
    return Frame<V>::from(V(1, 0, 0), Quaternion<T>(w, x, y, z));
  };
  const Box<V> plate{.half = V(T(0.1), T(0.1), T(0.1))};
  for (const Frame<V> &lost :
       {turned(0, 0, 0, 0), turned(nan, 0, 0, 0), turned(0, nan, 0, 0), turned(0, nan, nan, nan),
        turned(nan, nan, nan, nan), turned(infinity, 0, 0, 0), turned(T(1e-3), 0, 0, 0),
        turned(30, 0, 0, 1)}) {
    refused(ball, here, ball, lost);
    refused(plate, lost, ball, here);
  }
  const T half_root = std::sqrt(T(0.5));
  CHECK(are_apart(plate, here, plate, turned(half_root, 0, 0, half_root), T(0.79)));
  CHECK(are_apart(plate, here, plate, turned(T(0.95), 0, 0, 0), T(0.79))); // (made one)
  for (const T length : {T(0), T(0.5), T(0.999), T(1.001), T(2)}) {
    Frame<V> stretched = there;
    stretched.axes = {there.axes[0] * length, there.axes[1] * length, there.axes[2] * length};
    refused(plate, here, ball, stretched);
    refused(plate, stretched, ball, here);
    refused(Ball<W>{}, at<T>(0, 0), Box<W>{.half = W(T(0.1), T(0.1))},
            Frame<W>{.origin = W(1, 0), .along = W(length, 0)});
  }
  Frame<V> typed_off = there; // an eighth of a turn, to three digits
  typed_off.axes = {V(T(0.707), T(0.707), 0), V(T(-0.707), T(0.707), 0), V(0, 0, 1)};
  refused(plate, here, ball, typed_off);
  // each axis by itself: ones that are too short and too long add up to as much, and so do ones
  // that are not square to each other, with a sign that was typed wrong, or that are mirrored
  const T h = half_root;
  for (const auto &axes : std::vector<std::array<V, 3>>{
           {V(h, h, 0), V(h, h, 0), V(0, 0, 1)},
           {V(h, h, 0), V(h, -h, 0), V(0, 0, 1)},
           {V(1, 0, 0), V(0, 1, 0), V(0, 0, -1)},
           {V(1, 0, 0), V(0, 0, 1), V(0, 1, 0)},
           {V(0, 0, 0), V(0, std::sqrt(T(1.5)), 0), V(0, 0, std::sqrt(T(1.5)))},
           {V(T(0.99), 0, 0), V(0, std::sqrt(T(1.00995)), 0), V(0, 0, std::sqrt(T(1.00995)))},
           {V(1, 0, 0), V(1, 0, 0), V(1, 0, 0)},
           {V(2, 0, 0), V(0, T(0.5), 0), V(0, 0, 1)},
           {V(1, 0, 0), V(T(0.01), std::sqrt(T(0.9999)), 0), V(0, 0, 1)}}) {
    Frame<V> bent = there;
    bent.axes = axes;
    refused(plate, here, ball, bent);
    refused(plate, bent, ball, here);
  }
  // how much is let through for what is typed or rounded: 0.4 mm on 2 m
  for (int which = 0; which < 3; which++) {
    for (const T off : {T(2e-5), T(-2e-5), T(2e-4), T(-2e-4)}) {
      Frame<V> nearly = there, tilted = there;
      nearly.axes[which] = nearly.axes[which] * (1 + off);
      tilted.axes[which] = tilted.axes[which] + tilted.axes[(which + 1) % 3] * off;
      const bool taken = std::abs(off) < T(1e-4);
      CHECK((distance(plate, here, ball, nearly).known == Known::Exactly) == taken);
      CHECK((distance(plate, here, ball, tilted).known == Known::Exactly) == taken);
      const Frame<W> flat{.origin = W(1, 0), .along = W(1 + off, 0)};
      CHECK((distance(Ball<W>{}, at<T>(0, 0), Ball<W>{}, flat).known == Known::Exactly) == taken);
    }
  }
  for (const T size : {T(0.85), T(0.92), T(1.08), T(1.15)}) { // of a quaternion, a tenth
    const auto known = distance(plate, here, ball, turned(size, 0, 0, 0)).known;
    CHECK((known == Known::Exactly) == (std::abs(size - 1) < T(0.1)));
  }
  // two that are wrong in the same way, or that make up for each other, as well
  const auto both = [&](const std::array<V, 3> &one, const std::array<V, 3> &other) {
    Frame<V> first = here, second = there;
    first.axes = one;
    second.axes = other;
    refused(plate, first, ball, second);
    refused(plate, second, ball, first);
  };
  const std::array<V, 3> mirrored{V(1, 0, 0), V(0, 1, 0), V(0, 0, -1)};
  both(mirrored, mirrored);
  both({V(2, 0, 0), V(0, 2, 0), V(0, 0, 2)}, {V(T(0.5), 0, 0), V(0, T(0.5), 0), V(0, 0, T(0.5))});
  refused(Box<W>{.half = W(T(0.1), T(0.1))}, Frame<W>{.origin = W(0, 0), .along = W(2, 0)},
          Ball<W>{}, Frame<W>{.origin = W(1, 0), .along = W(T(0.5), 0)});
  // frames that are composed a hundred times on end are still ones
  auto far_on = at<T>(D3());
  const auto step = Frame<V>::from(V(), Quaternion<T>(T(0.9), T(0.3), T(-0.2), T(0.25)));
  for (int i = 0; i < 100; i++)
    far_on = far_on.compose(step);
  far_on.origin = V(1, 0, 0);
  CHECK(distance(ball, here, plate, far_on).known == Known::Exactly);
  // and what is too large to be multiplied is not less than it is
  const T most = std::numeric_limits<T>::max();
  const Ball<V> inside{.radius = most / 100};
  const auto met = [&](const auto &shape) {
    CHECK(distance(shape, here, inside, here).distance < 0);
    CHECK(distance(inside, here, shape, here).distance < 0);
    CHECK_FALSE(are_apart(shape, here, inside, here));
    CHECK_FALSE(are_apart(inside, here, shape, here));
  };
  for (const V &corner : {V(most, most, 0), V(most, 0, most), V(-most, most, most)}) {
    met(Capsule<V>{.from = V(0, 0, 0) - corner, .to = corner});
    met(Hull<V>{.points = {corner, V(0, 0, 0) - corner, V(0, most, -most)}});
  }
  // nor of a distance that is not one
  CHECK_FALSE(are_apart(ball, here, ball, there, nan));
  CHECK_FALSE(are_apart(ball, here, ball, there, infinity));
  CHECK(distance(ball, here, ball, there, {.enough = nan}).distance == doctest::Approx(0.8));
  CHECK(distance(ball, here, ball, there, {.tolerance = nan}).distance == doctest::Approx(0.8));
  // and a box is as large if its size is given the other way round
  CHECK(distance(Box<V>{.half = V(T(-0.2), T(0.2), T(0.2))}, here, ball, there).distance ==
        doctest::Approx(0.7));
}
