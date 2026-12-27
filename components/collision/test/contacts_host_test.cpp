// Host tests of contacts(). Where one side lies on another, what the two have in common is worked
// out here in another way: point by point on a grid. Then what a simulation relies on, for shapes
// of all kinds: that there is a place exactly when they are near enough, that each is on both
// surfaces, that the deepest one is as deep as signed_distance() says, and that things stand on
// all of them.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>
#include <limits>
#include <new>
#include <numbers>
#include <random>
#include <vector>

#include <doctest/doctest.h>

#include "collision_contacts.hpp"

using espp::Quaternion;
using espp::Vector2d;
using espp::Vector3d;
using espp::collision::Ball;
using espp::collision::Box;
using espp::collision::Capsule;
using espp::collision::Contact;
using espp::collision::Contacts;
using espp::collision::contacts;
using espp::collision::Frame;
using espp::collision::Hint;
using espp::collision::Hull;
using espp::collision::Known;
using espp::collision::ScalarOf;
using espp::collision::signed_distance;

namespace {
size_t g_allocations = 0;
} // namespace

// count what the test allocates, to check that contacts() does not
void *operator new(std::size_t size) {
  g_allocations++;
  if (void *p = std::malloc(size > 0 ? size : 1))
    return p;
  throw std::bad_alloc();
}
void operator delete(void *p) noexcept { std::free(p); }
void operator delete(void *p, std::size_t) noexcept { std::free(p); }

namespace {
template <typename T> using V2 = Vector2d<T>;
template <typename T> using V3 = Vector3d<T>;

class Random {
public:
  explicit Random(unsigned seed)
      : rng_(seed) {}
  double operator()(double low = -1, double high = 1) {
    return low + (high - low) * (static_cast<double>(rng_()) / 4294967296.0);
  }
  int below(int n) { return static_cast<int>((*this)(0, n)); }
  template <typename T> V3<T> direction() {
    for (;;) {
      const Vector3d<double> v((*this)(), (*this)(), (*this)());
      if (v.magnitude() > 0.1 && v.magnitude() < 1)
        return V3<T>(T(v.x()), T(v.y()), T(v.z())).normalized();
    }
  }
  template <typename T> Quaternion<T> turn(double most = 3.1) {
    return Quaternion<T>::from_axis_angle(direction<T>(), T((*this)(-most, most)));
  }

private:
  std::mt19937 rng_;
};

/// Whether there is a contact at a place.
template <typename V> bool has(const Contacts<V> &found, const V &place, double tolerance) {
  return std::any_of(found.begin(), found.end(), [&](const Contact<V> &contact) {
    return static_cast<double>((contact.position - place).magnitude()) <= tolerance;
  });
}
template <typename T> Frame<V3<T>> turned(const V3<T> &at, const V3<T> &axis, double angle) {
  return Frame<V3<T>>::from(at, Quaternion<T>::from_axis_angle(axis, T(angle)));
}

/// How far a point is from the surface of a shape, < 0 inside.
template <typename V, typename S>
double from_surface(const S &shape, const Frame<V> &frame, const V &point) {
  Frame<V> at;
  at.origin = point;
  return static_cast<double>(signed_distance(shape, frame, Ball<V>{}, at).distance);
}
} // namespace

TEST_CASE_TEMPLATE("a crate on a floor touches it with its four corners", T, float, double) {
  using V = V3<T>;
  const Box<V> floor{.half = V(5, T(0.5), 5), .center = V(0, T(-0.5), 0)};
  // (its edges are rounded, so its flat side ends before)
  const Box<V> crate{.half = V(T(0.3), T(0.2), T(0.4)), .radius = T(0.01)};
  for (const double angle : {0.0, 0.3, 0.785398, 1.5, 2.9}) {
    for (const double deep : {0.0, 0.004, -0.004}) {
      const auto frame = turned(V(1, T(0.21 - deep), 2), V(0, 1, 0), angle);
      const auto found = contacts(floor, Frame<V>{}, crate, frame, T(0.005));
      CAPTURE(angle);
      CAPTURE(deep);
      REQUIRE(found.count == 4);
      CHECK(found.known != Known::Nothing);
      CHECK(found.normal.distance(V(0, 1, 0)) < T(1e-4));
      for (const double x : {-0.3, 0.3}) {
        for (const double z : {-0.4, 0.4}) {
          V corner = frame.to_world(V(T(x), 0, T(z)));
          corner.y(T(-deep / 2)); // half way between them
          CHECK(has(found, corner, 1e-4));
        }
      }
      for (const auto &contact : found)
        CHECK(static_cast<double>(contact.distance) == doctest::Approx(-deep).epsilon(1e-5));
    }
  }
  // the other way round
  const auto frame = turned(V(1, T(0.206), 2), V(0, 1, 0), 0.3);
  const auto found = contacts(crate, frame, floor, Frame<V>{}, T(0.005));
  CHECK(found.count == 4);
  CHECK(found.normal.distance(V(0, -1, 0)) < T(1e-4));
  // further away there is nothing
  CHECK(contacts(floor, Frame<V>{}, crate, turned(V(1, T(0.22), 2), V(0, 1, 0), 0.3), T(0.005))
            .count == 0);
  CHECK(contacts(floor, Frame<V>{}, crate, turned(V(1, T(0.22), 2), V(0, 1, 0), 0.3)).count == 0);
}

TEST_CASE_TEMPLATE("a crate that is a little tilted is as deep at each corner as it is there", T,
                   float, double) {
  using V = V3<T>;
  const Box<V> floor{.half = V(5, T(0.5), 5), .center = V(0, T(-0.5), 0)};
  const Box<V> crate{.half = V(T(0.5), T(0.5), T(0.5))};
  const double tilt = 0.015;
  const auto frame = turned(V(1, T(0.5), 2), V(1, 0, 0), tilt);
  for (const bool swapped : {false, true}) { // whichever of them is square to the normal
    const auto found = swapped ? contacts(crate, frame, floor, Frame<V>{}, T(0.02))
                               : contacts(floor, Frame<V>{}, crate, frame, T(0.02));
    CAPTURE(swapped);
    REQUIRE(found.count == 4);
    for (const auto &contact : found) {
      const V corner = frame.to_body(contact.position);
      const V lowest = frame.to_world(
          V(std::copysign(T(0.5), corner.x()), T(-0.5), std::copysign(T(0.5), corner.z())));
      CHECK(static_cast<double>(contact.distance) ==
            doctest::Approx(static_cast<double>(lowest.y())).epsilon(1e-3));
      CHECK(static_cast<double>(contact.position.y()) ==
            doctest::Approx(static_cast<double>(lowest.y()) / 2).epsilon(1e-3));
      CHECK(std::abs(contact.position.x() - lowest.x()) < T(1e-3));
    }
    const auto [least, most] =
        std::minmax_element(found.begin(), found.end(),
                            [](const auto &a, const auto &b) { return a.distance < b.distance; });
    CHECK(least == found.begin());
    CHECK(static_cast<double>(most->distance - least->distance) ==
          doctest::Approx(std::sin(tilt)).epsilon(1e-3));
  }
}

TEST_CASE_TEMPLATE("on an edge there are two places, and on a corner one", T, float, double) {
  using V = V3<T>;
  const Box<V> floor{.half = V(5, T(0.5), 5), .center = V(0, T(-0.5), 0)};
  const Box<V> crate{.half = V(T(0.5), T(0.5), T(0.5))};
  const auto edge =
      contacts(floor, Frame<V>{}, crate, turned(V(1, T(0.7), 2), V(1, 0, 0), std::numbers::pi / 4));
  REQUIRE(edge.count == 2);
  const double low = 0.7 - std::sqrt(0.5);
  CHECK(has(edge, V(T(0.5), T(low / 2), 2), 1e-4));
  CHECK(has(edge, V(T(1.5), T(low / 2), 2), 1e-4));
  const auto corner =
      contacts(floor, Frame<V>{}, crate,
               turned(V(1, T(0.85), 2), V(1, 0, 1).normalized(), std::acos(1 / std::sqrt(3.0))));
  REQUIRE(corner.count == 1);
  CHECK(static_cast<double>(corner.contacts[0].distance) ==
        doctest::Approx(0.85 - std::sqrt(0.75)).epsilon(1e-4));
  // bars: on the floor, beside each other, and across
  const Capsule<V> bar{.from = V(T(-0.5), 0, 0), .to = V(T(0.5), 0, 0), .radius = T(0.1)};
  const auto lies = contacts(floor, Frame<V>{}, bar, Frame<V>{.origin = V(0, T(0.09), 0)});
  CHECK(lies.count == 2);
  CHECK(has(lies, V(T(0.5), T(-0.005), 0), 1e-4));
  const auto beside = contacts(bar, Frame<V>{}, bar, Frame<V>{.origin = V(T(0.4), T(0.19), 0)});
  REQUIRE(beside.count == 2);
  CHECK(has(beside, V(T(-0.1), T(0.095), 0), 1e-4));
  CHECK(has(beside, V(T(0.5), T(0.095), 0), 1e-4));
  const auto across = contacts(bar, Frame<V>{}, bar, turned(V(T(0.2), T(0.19), 0), V(0, 1, 0), 1));
  REQUIRE(across.count == 1);
  CHECK(has(across, V(T(0.2), T(0.095), 0), 1e-4));
  // almost along each other: at two places only where they are as near at both
  for (const double angle : {0.005, 0.015, 0.03, 0.06, 0.099, 0.2}) {
    const Capsule<V> from_end{.from = V(), .to = V(1, 0, 0), .radius = T(0.01)};
    const auto frame = turned(V(0, T(0.019), 0), V(0, 1, 0), angle);
    const auto found = contacts(from_end, Frame<V>{}, from_end, frame);
    CAPTURE(angle);
    CHECK(found.count == (angle < 0.02 ? 2 : 1));
    for (const auto &contact : found)
      CHECK(std::abs(from_surface(from_end, frame, contact.position)) < 0.012);
  }
  const auto end_on = contacts(bar, Frame<V>{}, bar, Frame<V>{.origin = V(T(1.19), 0, 0)});
  CHECK(end_on.count == 1);
  // and a ball has only the one
  CHECK(contacts(floor, Frame<V>{}, Ball<V>{.radius = 1}, Frame<V>{.origin = V(0, T(0.99), 0)})
            .count == 1);
}

TEST_CASE_TEMPLATE("what touches at one place exactly does so there", T, float, double) {
  using V = V3<T>;
  const Box<V> floor{.half = V(5, T(0.5), 5), .center = V(0, T(-0.5), 0)};
  Random random(4);
  for (int n = 0; n < 400; n++) {
    // right on it, or as far from it as is asked for, or where its depth says it has to go
    const T radius = T(random.below(100) + 1) / 100, within = n % 2 ? T(0) : T(0.005);
    const V at(T(random(-4, 4)), n % 3 ? radius + within : T(0.9) * radius, T(random(-4, 4)));
    const Ball<V> ball{.radius = radius};
    Frame<V> frame{.origin = at};
    const auto first = contacts(floor, Frame<V>{}, ball, frame, within);
    if (first.count > 0)
      frame.origin = frame.origin - first.normal * first.contacts[0].distance;
    CAPTURE(n);
    for (const bool swapped : {false, true}) {
      const auto found = swapped ? contacts(ball, frame, floor, Frame<V>{}, within)
                                 : contacts(floor, Frame<V>{}, ball, frame, within);
      if (found.count > 0) // (or it is just beyond, by rounding)
        CHECK(has(found, V(at.x(), 0, at.z()), 0.01));
    }
  }
  CHECK(contacts(floor, Frame<V>{}, Ball<V>{.radius = T(0.5)}, Frame<V>{.origin = V(1, T(0.5), 2)})
            .count == 1);
  // tiles with as much between them, but far beside each other, and a direction from when they
  // were not
  for (int n = 1; n < 200; n++) {
    const Box<V> tile{.half = V(T(n) / 100, T(0.1), 1), .radius = T(n % 7) / 100};
    const T within = T(n % 11 + 1) / 1000;
    Hint<V> hint{V(1, 0, 0)};
    const Frame<V> beside{.origin = V(2 * (tile.half.x() + tile.radius) + within, 0, 10)};
    CAPTURE(n);
    CHECK(contacts(tile, Frame<V>{}, tile, beside, within, hint).count == 0);
  }
}

TEST_CASE_TEMPLATE("points that are no corners make no difference", T, float, double) {
  using V = V3<T>;
  const Box<V> floor{.half = V(5, T(0.5), 5), .center = V(0, T(-0.5), 0)};
  Random random(5);
  for (int n = 0; n < 4000; n++) {
    // a crate with points in the middle of its edges and twice at its corners, in any order, on an
    // edge or on a side, turned by a multiple of 45 degrees or almost
    Hull<V> crate;
    for (int x = -1; x <= 1; x++) {
      for (int y = -1; y <= 1; y++) {
        for (int z = -1; z <= 1; z++) {
          const int middles = (x == 0) + (y == 0) + (z == 0);
          for (int times = middles == 0 ? 2 : middles == 1 ? 1 : 0; times > 0; times--)
            crate.points.push_back(V(T(x), T(y), T(z)) * T(0.25));
        }
      }
    }
    for (size_t i = crate.points.size(); i > 1; i--)
      std::swap(crate.points[i - 1], crate.points[size_t(random.below(int(i)))]);
    const bool on_edge = random.below(3) > 0;
    const double yaw = random.below(8) * std::numbers::pi / 4 +
                       (random.below(2) ? std::pow(10.0, random(-8, -3)) : 0.0);
    const auto turn =
        Quaternion<T>::from_axis_angle(V(0, 1, 0), T(yaw)) *
        Quaternion<T>::from_axis_angle(V(1, 0, 0), on_edge ? T(std::numbers::pi / 4) : T(0));
    const T up = on_edge ? T(0.25 * std::numbers::sqrt2) : T(0.25);
    const auto frame = Frame<V>::from(V(T(random(-3, 3)), up - T(0.002), T(random(-3, 3))), turn);
    CAPTURE(n);
    for (const bool swapped : {false, true}) {
      const auto found = swapped ? contacts(crate, frame, floor, Frame<V>{}, T(0.005))
                                 : contacts(floor, Frame<V>{}, crate, frame, T(0.005));
      REQUIRE(found.count == (on_edge ? 2 : 4));
      if (on_edge) {
        for (const T x : {T(-0.25), T(0.25)})
          CHECK(has(found, frame.to_world(V(x, T(-0.25), T(0.25))) + V(0, T(0.001), 0), 1e-3));
      }
      for (const auto &contact : found) {
        CHECK(double(contact.distance) == doctest::Approx(-0.002).epsilon(0.02));
        CHECK(from_surface(crate, frame, contact.position) < 1e-3);
      }
    }
  }
}

TEST_CASE("far from the origin it is the same") {
  using V = V3<float>;
  const Box<V> floor{.half = V(5, 0.5f, 5), .center = V(0, -0.5f, 0)};
  const Box<V> crate{.half = V(0.25f, 0.25f, 0.25f)};
  for (int n = 0; n < 500; n++) {
    const V away(2000, 0, -1500);
    const Frame<V> ground{.origin = away};
    const auto upright = turned(away + V(1, 0.248f, 2), V(0, 1, 0), n);
    const auto leaning = Frame<V>::from(
        away + V(1, 0.3515f, 2),
        Quaternion<float>::from_axis_angle(V(0, 1, 0), float(n)) *
            Quaternion<float>::from_axis_angle(V(1, 0, 0), float(std::numbers::pi / 4)));
    CAPTURE(n);
    CHECK(contacts(floor, ground, crate, upright, 0.005f).count == 4);
    CHECK(contacts(crate, upright, floor, ground, 0.005f).count == 4);
    CHECK(contacts(floor, ground, crate, leaning, 0.005f).count == 2);
    CHECK(contacts(crate, leaning, floor, ground, 0.005f).count == 2);
  }
}

TEST_CASE_TEMPLATE("it lies on each corner of its side, however wide that is", T, float, double) {
  using V = V3<T>;
  const Box<V> floor{.half = V(5, T(0.5), 5), .center = V(0, T(-0.5), 0)};
  // a gable, 2 wide and hardly any high, that lies on its side; and drums
  for (const double angle : {15.0, 20.0, 30.0}) {
    const T high = T(std::tan(angle * std::numbers::pi / 180));
    Hull<V> gable;
    for (const T y : {T(0), T(0.5)})
      for (const V &corner : {V(-1, y, 0), V(1, y, 0), V(0, y, high)})
        gable.points.push_back(corner);
    for (int n = 0; n < 720; n++) {
      const auto frame = turned(V(0, T(-0.001), 0), V(0, 1, 0), n * std::numbers::pi / 360);
      CAPTURE(angle);
      CAPTURE(n);
      for (const bool swapped : {false, true}) {
        const auto found = swapped ? contacts(gable, frame, floor, Frame<V>{})
                                   : contacts(floor, Frame<V>{}, gable, frame);
        REQUIRE(found.count == 3);
        CHECK(has(found, frame.to_world(V(0, T(0.0005), high)), 1e-3));
      }
    }
  }
  for (const int corners : {5, 8, 12, 24}) {
    Hull<V> drum;
    const double step = 2 * std::numbers::pi / corners;
    for (int i = 0; i < corners; i++)
      for (const T y : {T(-0.3), T(0.3)})
        drum.points.push_back(V(T(0.4 * std::cos(i * step)), y, T(0.4 * std::sin(i * step))));
    for (int n = 0; n < 200; n++) {
      const double lean = (n % corners + 0.5) * step; // over one of its lower edges
      const auto turn =
          Quaternion<T>::from_axis_angle(V(0, 1, 0), T(n)) *
          Quaternion<T>::from_axis_angle(V(T(std::sin(lean)), 0, T(-std::cos(lean))), T(0.3));
      const V p = V(T(0.4 * std::cos((n % corners) * step)), T(-0.3),
                    T(0.4 * std::sin((n % corners) * step))),
              q = V(T(0.4 * std::cos((n % corners + 1) * step)), T(-0.3),
                    T(0.4 * std::sin((n % corners + 1) * step)));
      auto leaning = Frame<V>::from(V(), turn), upright = turned(V(), V(0, 1, 0), n);
      leaning.origin.y(-leaning.to_world(p).y() - T(0.001));
      upright.origin.y(T(0.299));
      CAPTURE(corners);
      CAPTURE(n);
      for (const bool swapped : {false, true}) {
        const auto edge = swapped ? contacts(drum, leaning, floor, Frame<V>{})
                                  : contacts(floor, Frame<V>{}, drum, leaning);
        REQUIRE(edge.count == 2);
        CHECK(has(edge, leaning.to_world(p), 2e-3));
        CHECK(has(edge, leaning.to_world(q), 2e-3));
        const auto side = swapped ? contacts(drum, upright, floor, Frame<V>{})
                                  : contacts(floor, Frame<V>{}, drum, upright);
        CHECK(side.count == 4);
      }
    }
  }
}

TEST_CASE_TEMPLATE("the deepest place is there on a side that is not quite flat", T, float,
                   double) {
  using V = V3<T>;
  const Box<V> floor{.half = V(5, T(0.5), 5), .center = V(0, T(-0.5), 0)};
  for (const double lower : {0.004, 0.01, 0.019}) {
    Hull<V> crate{.points = {V(0, T(-lower), 0)}}; // its bottom comes to a point
    for (int i = 0; i < 8; i++)
      crate.points.push_back(
          V(i & 1 ? T(0.5) : T(-0.5), i & 2 ? T(1) : T(0), i & 4 ? T(0.5) : T(-0.5)));
    for (const double deep : {0.001, 0.003, 0.015, 0.025}) {
      const Frame<V> frame{.origin = V(1, T(lower - deep), 2)};
      const auto found = contacts(floor, Frame<V>{}, crate, frame, T(0.005));
      CAPTURE(lower);
      CAPTURE(deep);
      REQUIRE(found.count > 0);
      CHECK(double(found.contacts[0].distance) == doctest::Approx(-deep).epsilon(1e-3));
      CHECK(found.contacts[0].position.distance(V(1, T(-deep / 2), 2)) < T(1e-3));
    }
  }
}

TEST_CASE_TEMPLATE("in the plane there are up to two", T, float, double) {
  using V = V2<T>;
  const Box<V> ground{.half = V(5, T(0.5)), .center = V(0, T(-0.5))},
      box{.half = V(T(0.5), T(0.5))};
  const auto flat = contacts(ground, Frame<V>{}, box, Frame<V>{.origin = V(T(4.8), T(0.49))});
  REQUIRE(flat.count == 2);
  CHECK(has(flat, V(T(4.3), T(-0.005)), 1e-4));
  CHECK(has(flat, V(5, T(-0.005)), 1e-4)); // over the rim there is nothing to stand on
  const T half = T(std::sqrt(0.5));
  const auto corner =
      contacts(ground, Frame<V>{}, box, Frame<V>{.origin = V(1, T(0.7)), .along = V(half, half)});
  CHECK(corner.count == 1);
  const auto tilted = contacts(
      ground, Frame<V>{}, box,
      Frame<V>{.origin = V(1, T(0.5)), .along = V(T(std::cos(0.01)), T(std::sin(0.01)))}, T(0.02));
  const auto ball =
      contacts(ground, Frame<V>{}, Ball<V>{.radius = T(0.5)}, Frame<V>{.origin = V(1, T(0.5))});
  REQUIRE(ball.count == 1);
  CHECK(has(ball, V(1, 0), 1e-4));
  REQUIRE(tilted.count == 2);
  CHECK(static_cast<double>(tilted.contacts[1].distance - tilted.contacts[0].distance) ==
        doctest::Approx(std::sin(0.01)).epsilon(1e-3));
}

TEST_CASE("a side on a side: the places hold as much as all that the two have in common") {
  using V = V3<float>;
  Random random(1);
  int least = 4, off_center = 0;
  double worst = 1;
  for (int n = 0; n < 3000; n++) {
    const V half_a(float(random(0.1, 1)), 0.1f, float(random(0.1, 1)));
    const V half_b(float(random(0.1, 1)), 0.2f, float(random(0.1, 1)));
    const Box<V> a{.half = half_a}, b{.half = half_b};
    const auto frame_b = turned(V(float(random(-0.9, 0.9)), 0.299f, float(random(-0.9, 0.9))),
                                V(0, 1, 0), random(-3, 3));
    // the middle and the size of what they have in common, from a grid on a
    double count = 0, x = 0, z = 0;
    constexpr int kGrid = 60;
    std::vector<std::array<double, 2>> common;
    for (int i = 0; i < kGrid; i++) {
      for (int j = 0; j < kGrid; j++) {
        const V at((2 * (float(i) + 0.5f) / kGrid - 1) * half_a.x(), 0.1f,
                   (2 * (float(j) + 0.5f) / kGrid - 1) * half_a.z());
        const V in_b = frame_b.to_body(at);
        if (std::abs(in_b.x()) > half_b.x() || std::abs(in_b.z()) > half_b.z())
          continue;
        count++;
        x += double(at.x());
        z += double(at.z());
        common.push_back({double(at.x()), double(at.z())});
      }
    }
    if (count < 40)
      continue; // hardly any
    x /= count;
    z /= count;
    // how wide it is for its length: on a narrow strip two places are enough
    const auto away_from = [](const std::array<double, 2> &from) {
      return [from](const auto &p, const auto &q) {
        return std::hypot(p[0] - from[0], p[1] - from[1]) <
               std::hypot(q[0] - from[0], q[1] - from[1]);
      };
    };
    const auto one_end = *std::max_element(common.begin(), common.end(), away_from(common[0]));
    const auto other_end = *std::max_element(common.begin(), common.end(), away_from(one_end));
    const double length = std::hypot(other_end[0] - one_end[0], other_end[1] - one_end[1]);
    const double cell_x = double(half_a.x()) * 2 / kGrid, cell_z = double(half_a.z()) * 2 / kGrid;
    const bool narrow = count * cell_x * cell_z < 0.03 * length * length;
    // (all of it is turned into the frame of both, where they are)
    const auto world = random.turn<float>();
    const V move = random.direction<float>() * 3.f;
    const auto put = [&](const Frame<V> &f) {
      Frame<V> g = Frame<V>::from(move, world).compose(f);
      return g;
    };
    const auto found = contacts(a, put({}), b, put(frame_b));
    CAPTURE(n);
    REQUIRE(found.count >= (narrow ? 2 : 3));
    if (narrow)
      continue;
    least = std::min(least, int(found.count));
    const auto back = Frame<V>::from(move, world);
    std::vector<std::array<double, 2>> corners;
    for (const auto &contact : found) {
      const V at = back.to_body(contact.position);
      corners.push_back({double(at.x()), double(at.z())});
      CHECK(double(at.y()) == doctest::Approx(0.0995).epsilon(1e-3));
      CHECK(double(contact.distance) == doctest::Approx(-0.001).epsilon(1e-4));
      CHECK(std::abs(at.x()) <= half_a.x() + 1e-4f);
      CHECK(std::abs(at.z()) <= half_a.z() + 1e-4f);
      const V in_b = frame_b.to_body(at);
      CHECK(std::abs(in_b.x()) <= half_b.x() + 1e-4f);
      CHECK(std::abs(in_b.z()) <= half_b.z() + 1e-4f);
    }
    // sort them round their middle, and see how much of the common area they enclose
    double cx = 0, cz = 0;
    for (const auto &c : corners) {
      cx += c[0] / double(corners.size());
      cz += c[1] / double(corners.size());
    }
    std::sort(corners.begin(), corners.end(), [&](const auto &p, const auto &q) {
      return std::atan2(p[1] - cz, p[0] - cx) < std::atan2(q[1] - cz, q[0] - cx);
    });
    const auto encloses = [&](double px, double pz, double off) {
      bool in = true;
      for (size_t i = 0; i < corners.size(); i++) {
        const auto &p = corners[i], &q = corners[(i + 1) % corners.size()];
        in = in && (q[0] - p[0]) * (pz - p[1]) - (q[1] - p[1]) * (px - p[0]) >=
                       -off * std::hypot(q[0] - p[0], q[1] - p[1]);
      }
      return in;
    };
    const auto inside = std::count_if(common.begin(), common.end(),
                                      [&](const auto &c) { return encloses(c[0], c[1], 1e-6); });
    const double share = double(inside) / count;
    CHECK(share > 0.45);
    worst = std::min(worst, share);
    // where a thing's weight would be, as well as the grid tells
    off_center += !encloses(x, z, std::max(cell_x, cell_z) / 10);
  }
  CHECK(off_center == 0);
  CHECK(least >= 3);
  CHECK(worst < 0.95); // (it is an octagon at times, of which four corners are not all)
}

TEST_CASE_TEMPLATE("whatever touches: each place is on both of them", T, float, double) {
  using V = V3<T>;
  Random random(2);
  int touching = 0, more = 0;
  double worst_deep = 0, worst_beside = 0;
  for (int n = 0; n < 20000; n++) {
    const auto shape = [&] {
      const T radius = random.below(2) ? T(random(0, 0.1)) : T(0);
      Hull<V> hull{.radius = radius};
      switch (random.below(4)) {
      case 0:
        hull.points = {V()};
        hull.radius = T(random(0.1, 1));
        break;
      case 1:
        hull.points = {random.direction<T>() * T(0.5), random.direction<T>() * T(0.5)};
        hull.radius = T(random(0.05, 0.3));
        break;
      case 2: {
        const V half(T(random(0.1, 1)), T(random(0.1, 1)), T(random(0.1, 1)));
        for (int i = 0; i < 8; i++)
          hull.points.push_back(V(i & 1 ? half.x() : -half.x(), i & 2 ? half.y() : -half.y(),
                                  i & 4 ? half.z() : -half.z()));
        break;
      }
      default:
        for (int i = 0; i < 12; i++)
          hull.points.push_back(random.direction<T>());
      }
      return hull;
    };
    const auto a = shape(), b = shape();
    const bool square = random.below(2) == 0; // so that sides lie on sides at times
    const auto turn = [&] {
      if (!square)
        return random.turn<T>();
      const V axes[] = {V(1, 0, 0), V(0, 1, 0), V(0, 0, 1)};
      return (Quaternion<T>::from_axis_angle(axes[random.below(3)],
                                             T(std::numbers::pi / 2 * random.below(4))) *
              random.turn<T>(0.01));
    };
    const auto frame_a = Frame<V>::from(random.direction<T>(), turn());
    auto frame_b = Frame<V>::from(random.direction<T>(), turn());
    // to where they are a little in each other, or a little apart
    const auto far = signed_distance(a, frame_a, b, frame_b);
    if (far.known == Known::Nothing)
      continue;
    frame_b.origin = frame_b.origin - far.normal * (far.distance + T(random(-0.02, 0.05)));
    const T within = random.below(2) ? T(0) : T(0.03);
    const auto nearest = signed_distance(a, frame_a, b, frame_b);
    Hint<V> hint{far.normal};
    const size_t allocated = g_allocations;
    const auto found = contacts(a, frame_a, b, frame_b, within, hint);
    CHECK(g_allocations == allocated);
    CAPTURE(n);
    const double rounding = sizeof(T) == 4 ? 1e-5 : 1e-12;
    if (std::abs(double(nearest.distance) - double(within)) > rounding)
      CHECK((found.count > 0) == (nearest.distance <= within));
    if (found.count == 0)
      continue;
    touching++;
    more += found.count > 1;
    CHECK(double(found.normal.magnitude()) == doctest::Approx(1).epsilon(1e-5));
    CHECK(hint.direction.distance(found.normal) < T(1e-5));
    double deepest = 1;
    for (const auto &contact : found) {
      CHECK(contact.distance <= within);
      // no deeper than the deepest, but for what a shape is off a plane 2 degrees round
      deepest = std::min(deepest, double(contact.distance));
      CHECK(contact.distance >= found.contacts[0].distance);
      const V on_a = contact.position - found.normal * (contact.distance / 2),
              on_b = contact.position + found.normal * (contact.distance / 2);
      worst_beside = std::max({worst_beside, std::abs(from_surface(a, frame_a, on_a)),
                               std::abs(from_surface(b, frame_b, on_b))});
      for (const auto &other : found)
        CHECK((&other == &contact || other.position.distance(contact.position) > T(rounding)));
    }
    if (nearest.known == Known::Exactly)
      worst_deep = std::max(worst_deep, std::abs(deepest - double(nearest.distance)));
  }
  CHECK(touching > 8000);
  CHECK(more > 1000);
  MESSAGE("beside a surface by up to " << worst_beside << ", deepest off by up to " << worst_deep);
  CHECK(worst_beside < 0.03);
  CHECK(worst_deep < 0.05);
}

TEST_CASE("what is not known touches nothing") {
  using V = V3<float>;
  constexpr float kNan = std::numeric_limits<float>::quiet_NaN();
  const Box<V> box{.half = V(1, 1, 1)};
  const Frame<V> beside{.origin = V(1.99f, 0, 0)};
  CHECK(contacts(box, Frame<V>{}, box, beside).count == 4);
  CHECK(contacts(Box<V>{}, Frame<V>{}, box, beside).count == 0);
  CHECK(contacts(box, Frame<V>{.origin = V(kNan, 0, 0)}, box, beside).count == 0);
  CHECK(contacts(box, Frame<V>{}, box, beside, kNan).count == 0);
  CHECK(contacts(Hull<V>{}, Frame<V>{}, box, beside).count == 0);
  CHECK(contacts(Box<V>{.half = V(1, 1, 1), .radius = -1}, Frame<V>{}, box, beside).count == 0);
  // right in each other there is one at least
  CHECK(contacts(box, Frame<V>{}, box, Frame<V>{}).count >= 1);
  CHECK(contacts(Ball<V>{}, Frame<V>{}, Ball<V>{}, Frame<V>{}).count == 1);
}
