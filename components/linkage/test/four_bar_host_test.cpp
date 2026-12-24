// Host tests of the four-bar kinematics (components/linkage: FourBar): the
// golden poses of a real machine, the closed-form inverse against a search and
// against brute force, the Jacobian against finite differences, dead points,
// the travel, and float.

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <numbers>
#include <optional>
#include <random>
#include <vector>

#include <doctest/doctest.h>

#include "four_bar.hpp"
#include "golden_four_bar.hpp"

using espp::FourBar;
using espp::linkage::AngleRange;
using espp::linkage::Link;
using espp::linkage::Side;
using golden_four_bar::deg;

namespace {
constexpr double kPi = std::numbers::pi;
using V = espp::Vector2d<double>;
using F = espp::Vector2d<float>;
using Four = FourBar<double>;

bool near(double a, double b, double tol) { return std::abs(a - b) <= tol; }
bool near(const V &a, const V &b, double tol) { return a.distance(b) <= tol; }
bool near_angle(double a, double b, double tol) {
  return std::abs(espp::angle_difference(a, b)) <= tol;
}
const V kUp(0, 1);

struct Random {
  uint64_t state{0x9e3779b97f4a7c15ull};
  double operator()(double lo, double hi) {
    state = state * 6364136223846793005ull + 1442695040888963407ull;
    return lo + (hi - lo) * static_cast<double>(state >> 11) / static_cast<double>(1ull << 53);
  }
};

/// A random linkage that closes somewhere, in either assembly.
Four::Config random_config(Random &random, Link link) {
  while (true) {
    const Four::Config c{.pivot_a = V(random(-1, 1), random(-1, 1)),
                         .pivot_b = V(random(-1, 1), random(-1, 1)),
                         .crank = random(0.2, 1),
                         .coupler = random(0.2, 1),
                         .rocker = random(0.2, 1),
                         .closure = random(0, 1) < 0.5 ? Side::Left : Side::Right,
                         .tool_link = link,
                         .tool = V(random(-0.8, 0.8), random(-0.8, 0.8)),
                         .parallel_offset = V(random(-0.3, 0.3), random(-0.3, 0.3))};
    if (Four(c).is_valid())
      return c;
  }
}

/// FourBar with its search open, to check a rocker tool both ways.
struct Searching : Four {
  using Four::Four;
  Solutions by_search(const V &axis, double value) const {
    Solutions out;
    search(axis.normalized(), value, out);
    std::sort(out.poses.begin(), out.poses.begin() + out.count,
              [](const Pose &a, const Pose &b) { return a.q < b.q; });
    return out;
  }
};
} // namespace

TEST_CASE("golden poses: forward and inverse kinematics of the base's corner") {
  const auto l = golden_four_bar::corner();
  const Four four(l.config);
  REQUIRE(four.is_valid());
  const FourBar<float> small(l.config.cast<float>());
  for (const auto &g : l.poses) {
    CAPTURE(g.name);
    const auto pose = four.forward(g.q);
    REQUIRE(pose);
    CHECK(near(pose->tool, g.tool, l.length_tolerance));
    CHECK(near(pose->crank_pin, g.crank_pin, l.length_tolerance));
    CHECK(near(pose->joint, g.joint, l.length_tolerance));
    CHECK(four.within_travel(*pose));
    const auto back = four.inverse(kUp, g.tool.y());
    REQUIRE(back);
    CHECK(near_angle(back->q, g.q, l.angle_tolerance));
    CHECK(near(back->tool.x(), g.tool.x(), l.length_tolerance));
    // a float solver, as on a microcontroller
    const auto f = small.inverse(F(0, 1), static_cast<float>(g.tool.y()));
    REQUIRE(f);
    CHECK(near(f->q, back->q, 2e-5));
    CHECK(near(f->tool.y(), g.tool.y(), 1e-6));
  }
}

TEST_CASE("a linkage read off its CAD pose is the firmware's") {
  const auto p = golden_four_bar::corner_points();
  const auto c = Four::Config::from_points(p);
  // Geometry.md section 2: crank 90.04, coupler 99.94, rocker 170.01 mm
  CHECK(near(c.crank, 0.09004, 1e-5));
  CHECK(near(c.coupler, 0.09994, 1e-5));
  CHECK(near(c.rocker, 0.17001, 1e-5));
  const auto cad = p.crank_pin - p.pivot_a;
  const auto pose = Four(c).forward(std::atan2(cad.y(), cad.x()));
  REQUIRE(pose);
  CHECK(near(pose->joint, p.joint, 1e-12));
  CHECK(near(pose->tool, *p.tool, 1e-12));
  // section 5's gauges at the calibrated pose, s = +30.53 deg: the crank's pin
  // 88.3 mm above the motor, the wheel 11.9 mm below it
  const auto calibrated = Four(c).forward(std::atan2(cad.y(), cad.x()) - deg(30.53));
  REQUIRE(calibrated);
  CHECK(near(calibrated->crank_pin.y() - p.pivot_a.y(), 0.0883, 1e-4));
  CHECK(near(calibrated->tool.y() - p.pivot_a.y(), -0.0119, 1e-4));
}

TEST_CASE("from_points() reproduces a linkage from any of its poses") {
  Random random;
  int checked = 0;
  for (int i = 0; i < 2000; i++) {
    CAPTURE(i);
    const auto c = random_config(random, random(0, 1) < 0.5 ? Link::Rocker : Link::Coupler);
    const Four four(c);
    const auto pose = four.forward(random(-kPi, kPi));
    if (!pose || four.singularity(*pose).transmission < 1e-3)
      continue;
    const auto r = Four::Config::from_points({.pivot_a = c.pivot_a,
                                              .pivot_b = c.pivot_b,
                                              .crank_pin = pose->crank_pin,
                                              .joint = pose->joint,
                                              .tool_pin = pose->tool - c.parallel_offset,
                                              .tool_link = c.tool_link,
                                              .tool = pose->tool});
    CHECK(near(r.crank, c.crank, 1e-12));
    CHECK(near(r.coupler, c.coupler, 1e-12));
    CHECK(near(r.rocker, c.rocker, 1e-12));
    CHECK(r.closure == c.closure);
    CHECK(near(r.tool, c.tool, 1e-11));
    CHECK(near(r.parallel_offset, c.parallel_offset, 1e-12));
    checked++;
  }
  CHECK(checked > 500);
}

TEST_CASE("forward() keeps every link's length and the joint on its side") {
  Random random;
  int checked = 0;
  for (int i = 0; i < 3000; i++) {
    CAPTURE(i);
    const auto c = random_config(random, i % 2 ? Link::Rocker : Link::Coupler);
    const double q = random(-10, 10);
    const auto p = Four(c).forward(q);
    if (!p)
      continue;
    checked++;
    CHECK(p->q == q);
    CHECK(near(p->crank_pin.distance(c.pivot_a), c.crank, 1e-12));
    CHECK(near(p->joint.distance(p->crank_pin), c.coupler, 1e-9));
    CHECK(near(p->joint.distance(c.pivot_b), c.rocker, 1e-9));
    const double side = (c.pivot_b - p->crank_pin).cross(p->joint - p->crank_pin);
    CHECK((std::abs(side) < 1e-9 || (side > 0) == (c.closure == Side::Left)));
    const V end = c.tool_link == Link::Rocker ? c.pivot_b : p->crank_pin;
    const double angle = c.tool_link == Link::Rocker ? p->rocker_angle : p->coupler_angle;
    CHECK(near(p->joint - end, V(std::cos(angle), std::sin(angle)) * p->joint.distance(end), 1e-9));
    CHECK(near(p->tool, p->joint + c.tool.rotated(angle) + c.parallel_offset, 1e-9));
  }
  CHECK(checked > 1000);
}

TEST_CASE("the Jacobian and the crank torque match finite differences") {
  Random random;
  int checked = 0;
  for (int i = 0; i < 3000; i++) {
    CAPTURE(i);
    const Four four(random_config(random, i % 2 ? Link::Rocker : Link::Coupler));
    const double q = random(-kPi, kPi), h = 1e-6;
    const auto pose = four.forward(q);
    const auto a = four.forward(q - h), b = four.forward(q + h);
    if (!pose || !a || !b || four.singularity(*pose).transmission < 0.05)
      continue;
    checked++;
    const auto j = four.jacobian(*pose);
    REQUIRE(j);
    CHECK(near(*j, (b->tool - a->tool) / (2 * h), 1e-5));
    CHECK(*four.jacobian(q) == *j);
    const V force(random(-100, 100), random(-100, 100));
    const auto torque = four.joint_torque(*pose, force);
    REQUIRE(torque);
    CHECK(near(*torque, j->dot(force), 1e-9));
    CHECK(*four.joint_torque(q, force) == *torque);
  }
  CHECK(checked > 1000);
}

TEST_CASE("a rocker tool's inverse agrees with a search, and finds what forward() passes") {
  Random random;
  int found = 0;
  for (int i = 0; i < 1500; i++) {
    CAPTURE(i);
    auto c = random_config(random, Link::Rocker);
    if (i % 3 == 0) {
      const double from = random(-kPi, kPi);
      c.travel = AngleRange<double>{from, from + random(0.2, 2 * kPi)};
    }
    const Searching four(c);
    const V axis(random(-1, 1), random(-1, 1));
    // a height some pose has
    const auto pose = four.forward(random(-kPi, kPi));
    if (!pose)
      continue;
    const double value = axis.normalized().dot(pose->tool);
    const auto closed = four.inverse_all(axis, value);
    const auto searched = four.by_search(axis, value);
    // the search can miss two crossings in one step, never the other way
    CHECK(closed.size() >= searched.size());
    for (const auto &s : searched) {
      CHECK(std::any_of(closed.begin(), closed.end(),
                        [&](const auto &p) { return near_angle(p.q, s.q, 1e-6); }));
    }
    for (const auto &p : closed) {
      found++;
      CHECK(near(axis.normalized().dot(p.tool), value, 1e-7));
      CHECK(four.within_travel(p));
      if (c.travel)
        CHECK((p.q >= c.travel->min - 1e-9 && p.q <= c.travel->max + 1e-9));
    }
    if (four.within_travel(*pose))
      CHECK(std::any_of(closed.begin(), closed.end(),
                        [&](const auto &p) { return near_angle(p.q, pose->q, 1e-6); }));
    // inverse() answers only when there is one
    CHECK(four.inverse(axis, value).has_value() == (closed.size() == 1));
  }
  CHECK(found > 1000);
}

TEST_CASE("a coupler tool's inverse finds every crossing a fine sweep does") {
  Random random;
  int found = 0;
  for (int i = 0; i < 300; i++) {
    CAPTURE(i);
    const Four four(random_config(random, Link::Coupler));
    const auto pose = four.forward(random(-kPi, kPi));
    if (!pose)
      continue;
    const double value = pose->tool.y();
    const auto all = four.inverse_all(kUp, value);
    for (const auto &p : all)
      CHECK(near(p.tool.y(), value, 1e-7));
    CHECK(std::any_of(all.begin(), all.end(),
                      [&](const auto &p) { return near_angle(p.q, pose->q, 1e-6); }));
    int crossings = 0;
    auto last = four.forward(-kPi);
    const int steps = 20000;
    for (int k = 1; k <= steps; k++) {
      const auto next = four.forward(-kPi + 2 * kPi * k / steps);
      if (last && next && (last->tool.y() - value) * (next->tool.y() - value) < 0)
        crossings++;
      last = next;
    }
    CHECK(static_cast<int>(all.size()) >= crossings);
    found += crossings;
  }
  CHECK(found > 200);
}

TEST_CASE("a coupler point of Hoeken's linkage draws its straight line") {
  // crank 1, base 2, coupler and rocker 2.5, the tool as far again along the
  // coupler: it runs level at height 4 for half the crank's turn
  const Four four({.pivot_a = V(0, 0),
                   .pivot_b = V(2, 0),
                   .crank = 1,
                   .coupler = 2.5,
                   .rocker = 2.5,
                   .closure = Side::Right,
                   .tool_link = Link::Coupler,
                   .tool = V(2.5, 0)});
  REQUIRE(four.is_valid());
  for (double q = deg(100); q <= deg(260); q += deg(5)) {
    CAPTURE(q);
    const auto pose = four.forward(q);
    REQUIRE(pose);
    CHECK(near(std::abs(pose->tool.y()), 4.0, 0.02));
  }
}

TEST_CASE(
    "float: a nearly straight path still gives each crossing once, and the pose asked about") {
  // along Hoeken's line the tool stays within half a millimetre, so many crank
  // angles are within the solver's rounding of one height
  const Four::Config level{.pivot_a = V(0, 0),
                           .pivot_b = V(0.1, 0),
                           .crank = 0.05,
                           .coupler = 0.125,
                           .rocker = 0.125,
                           .closure = Side::Left,
                           .tool_link = Link::Coupler,
                           .tool = V(0.125, 0)};
  auto stopped = level;
  stopped.travel = AngleRange<double>{deg(90), deg(270)};
  for (const auto &config : {level, stopped}) {
    CAPTURE(config.travel.has_value());
    const Four exact(config);
    const FourBar<float> four(config.cast<float>());
    int more = 0;
    for (int a = 90; a <= 270; a++) {
      CAPTURE(a);
      const auto pose = four.forward(static_cast<float>(deg(a)));
      REQUIRE(pose);
      const auto all = four.inverse_all(F(0, 1), pose->tool.y());
      // a coupler's curve crosses a line six times at the most
      CHECK(all.size() <= 6);
      // where it is as good as level float may cross it a few times more than there are
      more += all.size() > exact.inverse_all(kUp, pose->tool.y()).size() + 2;
      CHECK(std::any_of(all.begin(), all.end(),
                        [&](const auto &p) { return near_angle(p.q, pose->q, 0.02); }));
      for (const auto &p : all)
        CHECK(near(p.tool.y(), pose->tool.y(), 1e-6));
    }
    CHECK(more < 10); // which angles do depends on how the processor rounds
    // just past the top of its whole path, by the solver's tolerance or less, it is the top
    if (!config.travel) {
      const float top = four.forward(0)->tool.y();
      const auto pose = four.inverse(F(0, 1), top + 5e-6f);
      REQUIRE(pose);
      CHECK(near(pose->q, 0, 0.01));
      CHECK_FALSE(four.inverse(F(0, 1), top + 5e-5f));
    }
    // across the line there is one angle for each position, between the stops
    if (config.travel) {
      for (int x = 1; x < 200; x++) {
        CAPTURE(x);
        const auto pose = four.inverse(F(1, 0), static_cast<float>(x) * 1e-3f);
        REQUIRE(pose);
        CHECK(near(pose->tool.x(), x * 1e-3, 1e-6));
        CHECK(near(pose->tool.y(), 0.20025, 0.00026)); // the straight line
      }
    }
  }
}

TEST_CASE("a tool that passes a height twice has no single inverse, unless the travel says which") {
  // a parallelogram: the rocker follows the crank all the way round
  Four::Config c{.pivot_a = V(0, 0),
                 .pivot_b = V(0.2, 0),
                 .crank = 0.1,
                 .coupler = 0.2,
                 .rocker = 0.1,
                 .closure = Side::Left};
  c.travel = AngleRange<double>{deg(5), deg(175)};
  const Four both(c);
  REQUIRE(both.forward(deg(60)));
  CHECK(near(both.forward(deg(60))->rocker_angle, deg(60), 1e-9));
  const double height = 0.1 * std::sin(deg(60));
  CHECK_FALSE(both.inverse(kUp, height));
  const auto all = both.inverse_all(kUp, height);
  REQUIRE(all.size() == 2);
  CHECK(near(all.poses[0].q, deg(60), 1e-9));
  CHECK(near(all.poses[1].q, deg(120), 1e-9));
  // the very top is one pose
  REQUIRE(both.inverse(kUp, 0.1));
  CHECK(near(both.inverse(kUp, 0.1)->q, deg(90), 1e-6));
  CHECK_FALSE(both.inverse(kUp, 0.11));
  c.travel = AngleRange<double>{deg(5), deg(90)};
  const auto one = Four(c).inverse(kUp, height);
  REQUIRE(one);
  CHECK(near(one->q, deg(60), 1e-9));
}

TEST_CASE("the travel: inverse() keeps to it, across +-pi, and forward() reports past it") {
  auto c = golden_four_bar::corner().config;
  const Four free(c);
  const auto low = free.forward(deg(230));
  REQUIRE(low);
  c.travel = AngleRange<double>{deg(65), deg(220)};
  const Four limited(c);
  CHECK_FALSE(limited.inverse(kUp, low->tool.y()));
  const auto past = limited.forward(deg(230));
  REQUIRE(past);
  CHECK_FALSE(limited.within_travel(*past));
  CHECK(limited.within_travel(*past, deg(11)));
  // the angle comes back between the travel's ends, not wrapped to +-180
  const auto inside = limited.forward(deg(210));
  const auto back = limited.inverse(kUp, inside->tool.y());
  REQUIRE(back);
  CHECK(near(back->q, deg(210), 1e-9));
  // and the ends themselves are inside, in float too
  const FourBar<float> small(c.cast<float>());
  for (const float end : {small.config().travel->min, small.config().travel->max}) {
    const auto pose = small.forward(end);
    REQUIRE(pose);
    CHECK(small.within_travel(*pose));
  }
}

TEST_CASE("dead points and toggles") {
  const Four four(golden_four_bar::corner().config);
  // the crank's travel ends where the coupler and the rocker line up
  double closes = deg(109), open = deg(0);
  REQUIRE(four.forward(closes));
  REQUIRE_FALSE(four.forward(open));
  for (int i = 0; i < 60; i++)
    (four.forward((closes + open) / 2) ? closes : open) = (closes + open) / 2;
  const auto dead = four.forward(closes);
  REQUIRE(dead);
  CHECK(four.singularity(*dead).transmission < 1e-5);
  CHECK(four.singularity(*dead).is_singular(1e-3));
  CHECK_FALSE(four.jacobian(*dead));
  CHECK_FALSE(four.joint_torque(*dead, V(0, 1)));
  const auto cad = four.singularity(deg(109.26));
  REQUIRE(cad);
  CHECK_FALSE(cad->is_singular(0.5));
  // in toggle, crank and coupler in line: the rocker stops, and a load needs no torque
  const Four press(Four::Config::from_points({.pivot_a = V(0, 0),
                                              .pivot_b = V(1.2, 1),
                                              .crank_pin = V(0.4, 0),
                                              .joint = V(1.2, 0),
                                              .tool_pin = V(1.2, 0)}));
  const auto toggle = press.forward(0);
  REQUIRE(toggle);
  CHECK(near(toggle->joint, V(1.2, 0), 1e-9));
  CHECK(press.singularity(*toggle).toggle < 1e-9);
  REQUIRE(press.jacobian(*toggle));
  CHECK(near(*press.jacobian(*toggle), V(0, 0), 1e-9));
  CHECK(near(*press.joint_torque(*toggle, V(1000, 0)), 0, 1e-6));
}

TEST_CASE("a parallelogram stays one all the way round, also where its links line up") {
  for (int base = 0; base < 360; base += 45) {
    for (const Link link : {Link::Coupler, Link::Rocker}) {
      CAPTURE(base);
      CAPTURE(link == Link::Coupler);
      const V a(0.3, -0.2), b = a + V(0.1, 0).rotated(deg(base));
      const auto c = Four::Config::parallelogram(a, b, 0.2, V(0.03, -0.05), link);
      CHECK(c.opposite_links_equal());
      const Four four(c);
      const FourBar<float> small(c.cast<float>());
      REQUIRE(four.is_valid());
      const V first = four.forward(0)->joint - four.forward(0)->crank_pin;
      for (int i = -720; i <= 720; i++) {
        const double q = deg(i / 2.0);
        CAPTURE(i);
        const auto p = four.forward(q);
        REQUIRE(p);
        CHECK(near(p->joint - p->crank_pin, b - a, 1e-15));
        CHECK(near(p->joint - p->crank_pin, first, 1e-15));
        CHECK(near_angle(p->rocker_angle, q, 1e-12));
        CHECK(near_angle(p->coupler_angle, deg(base), 1e-12));
        // the tool goes round with the crank: d(tool)/dq is its arm turned a quarter
        const auto j = four.jacobian(*p);
        REQUIRE(j);
        const double h = 1e-6;
        CHECK(near(*j, (four.forward(q + h)->tool - four.forward(q - h)->tool) / (2 * h), 1e-8));
        CHECK(near(four.singularity(*p).transmission, std::abs(std::sin(q - deg(base))), 1e-12));
        // float loses nothing where the links line up
        const auto f = small.forward(static_cast<float>(q));
        REQUIRE(f);
        CHECK(near(V(f->tool.x(), f->tool.y()), p->tool, 3e-7));
        CHECK(small.jacobian(*f));
      }
    }
  }
}

TEST_CASE("a parallelogram leg lifts its wheel by the sine of the crank") {
  // pivots one above the other, the wheel on the coupler
  const double arm = 0.15;
  const Four leg(Four::Config::parallelogram(V(0, 0.1), V(0, 0), arm, V(0.02, 0.06)));
  const double level = leg.forward(0)->tool.y();
  for (int a = -80; a <= 80; a += 5) {
    CAPTURE(a);
    CHECK(near(leg.forward(deg(a))->tool.y() - level, arm * std::sin(deg(a)), 1e-12));
    const auto all = leg.inverse_all(kUp, level + arm * std::sin(deg(a)));
    REQUIRE(all.size() == 2); // the crank forward or back
    CHECK(std::any_of(all.begin(), all.end(),
                      [&](const auto &p) { return near(p.q, deg(a), 1e-9); }));
  }
  auto c = leg.config();
  c.travel = AngleRange<double>{deg(-85), deg(85)};
  const auto pose = Four(c).inverse(kUp, level + 0.05);
  REQUIRE(pose);
  CHECK(near(pose->q, std::asin(0.05 / arm), 1e-12));
}

TEST_CASE("a parallelogram's inverse agrees with a search, and with forward()") {
  Random random;
  for (int i = 0; i < 1000; i++) {
    CAPTURE(i);
    const V a(random(-1, 1), random(-1, 1)), b(random(-1, 1), random(-1, 1));
    auto c = Four::Config::parallelogram(a, b, random(0.1, 1), V(random(-1, 1), random(-1, 1)),
                                         i % 2 ? Link::Rocker : Link::Coupler);
    c.parallel_offset = V(random(-0.3, 0.3), random(-0.3, 0.3));
    const Searching four(c);
    const double q = random(-kPi, kPi);
    const V axis(random(-1, 1), random(-1, 1));
    const double value = axis.normalized().dot(four.forward(q)->tool);
    const auto closed = four.inverse_all(axis, value), searched = four.by_search(axis, value);
    CHECK(closed.size() >= searched.size());
    CHECK(closed.size() <= 2);
    CHECK(std::any_of(closed.begin(), closed.end(),
                      [&](const auto &p) { return near_angle(p.q, q, 1e-6); }));
    for (const auto &p : closed)
      CHECK(near(axis.normalized().dot(p.tool), value, 1e-9));
    for (const auto &s : searched)
      CHECK(std::any_of(closed.begin(), closed.end(),
                        [&](const auto &p) { return near_angle(p.q, s.q, 1e-6); }));
  }
}

TEST_CASE("the crossed form of a parallelogram stays crossed") {
  Random random;
  for (int i = 0; i < 40; i++) {
    CAPTURE(i);
    const V a(random(-1, 1), random(-1, 1)), b(random(-1, 1), random(-1, 1));
    auto c = Four::Config::parallelogram(a, b, a.distance(b) * random(0.3, 0.8), V(0.1, 0.05),
                                         i % 2 ? Link::Rocker : Link::Coupler);
    c.closure = Side::Right;
    const Searching four(c);
    std::optional<Four::Pose> last;
    for (int k = 0; k <= 3600; k++) {
      const double q = 2 * kPi * k / 3600 - kPi;
      const auto p = four.forward(q);
      REQUIRE(p);
      CHECK(near(p->joint.distance(p->crank_pin), c.coupler, 1e-12));
      CHECK(near(p->joint.distance(b), c.rocker, 1e-12));
      if (last) // it never jumps to the other form
        CHECK(p->joint.distance(last->joint) < 0.1 * c.rocker);
      last = p;
      if (k % 60 == 0) {
        const auto all = four.inverse_all(kUp, p->tool.y());
        CHECK(std::any_of(all.begin(), all.end(),
                          [&](const auto &s) { return near_angle(s.q, q, 1e-5); }));
        for (const auto &s : all)
          CHECK(near(s.tool.y(), p->tool.y(), 1e-7));
      }
    }
  }
}

TEST_CASE("from_points() tells a parallelogram from its crossed form in any pose") {
  Random random;
  for (int i = 0; i < 1000; i++) {
    CAPTURE(i);
    auto c = Four::Config::parallelogram(V(0, 0), V(0.3, 0.1), 0.2);
    if (i % 2)
      c.closure = Side::Right;
    const auto pose = Four(c).forward(random(-kPi, kPi));
    REQUIRE(pose);
    const auto r = Four::Config::from_points({.pivot_a = c.pivot_a,
                                              .pivot_b = c.pivot_b,
                                              .crank_pin = pose->crank_pin,
                                              .joint = pose->joint,
                                              .tool_pin = pose->tool,
                                              .tool_link = Link::Coupler});
    CHECK(r.opposite_links_equal());
    CHECK(r.closure == c.closure);
  }
  // drawn with every link in line, it is taken for the parallelogram
  const auto flat = Four::Config::from_points({.pivot_a = V(0, 0),
                                               .pivot_b = V(0.1, 0),
                                               .crank_pin = V(0.2, 0),
                                               .joint = V(0.3, 0),
                                               .tool_pin = V(0.3, 0)});
  CHECK(flat.closure == Side::Left);
  CHECK(near(Four(flat).forward(deg(-40))->rocker_angle, deg(-40), 1e-12));
  // a tenth of a millimetre out is not a parallelogram: its rigid links would fold
  auto rough = Four::Config::parallelogram(V(0, 0), V(0.1, 0), 0.2);
  rough.rocker += 1e-4;
  CHECK_FALSE(rough.opposite_links_equal());
}

TEST_CASE("a mirrored linkage moves as the mirror image") {
  const auto l = golden_four_bar::corner();
  auto p = golden_four_bar::corner_points();
  for (V *v : {&p.pivot_a, &p.pivot_b, &p.crank_pin, &p.joint, &p.tool_pin, &*p.tool})
    *v = V(-v->x(), v->y());
  const Four four(l.config), mirror(Four::Config::from_points(p));
  for (const auto &g : l.poses) {
    CAPTURE(g.name);
    const auto a = four.forward(g.q), b = mirror.forward(kPi - g.q);
    REQUIRE(a);
    REQUIRE(b);
    CHECK(near(b->tool, V(-a->tool.x(), a->tool.y()), 1e-6));
  }
}

TEST_CASE("float: inverse() holds the tool's height over the whole travel") {
  const auto config = golden_four_bar::corner().config;
  const Four exact(config);
  const FourBar<float> four(config.cast<float>());
  const double top = exact.forward(config.travel->min)->tool.y();
  const double bottom = exact.forward(config.travel->max)->tool.y();
  std::optional<float> last;
  for (int i = 1; i < 2000; i++) {
    CAPTURE(i);
    const double height = bottom + (top - bottom) * i / 2000;
    const auto pose = four.inverse(F(0, 1), static_cast<float>(height));
    REQUIRE(pose);
    CHECK(near(exact.forward(pose->q)->tool.y(), height, 1e-6)); // 1 um
    if (last)
      CHECK(pose->q < *last); // the wheel rises as the crank turns clockwise
    last = pose->q;
  }
}

TEST_CASE("input that is not finite, or a bad config, gives nothing") {
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  const auto good = golden_four_bar::corner().config;
  const Four four(good);
  CHECK_FALSE(four.forward(nan));
  CHECK_FALSE(four.forward(inf));
  CHECK_FALSE(four.inverse(kUp, nan));
  CHECK_FALSE(four.inverse(V(0, 0), 0.1));
  CHECK_FALSE(four.inverse(V(nan, 1), 0.1));
  CHECK_FALSE(four.jacobian(nan));
  CHECK_FALSE(four.joint_torque(deg(109), V(inf, 0)));
  CHECK_FALSE(four.singularity(nan));
  CHECK_FALSE(Four(Four::Config{}).is_valid());
  using Change = void (*)(Four::Config &);
  const Change changes[] = {
      [](Four::Config &c) { c.crank = 0; },
      [](Four::Config &c) { c.coupler = -1; },
      [](Four::Config &c) { c.rocker = std::numeric_limits<double>::quiet_NaN(); },
      [](Four::Config &c) { c.pivot_b = c.pivot_a; },
      [](Four::Config &c) { c.pivot_b = V(5, 0); }, // too far apart to close
      [](Four::Config &c) { c.rocker = 1; },        // too long to close
      [](Four::Config &c) { c.parallel_offset = V(0, std::numeric_limits<double>::infinity()); },
      [](Four::Config &c) {
        c.travel = AngleRange<double>{1, 0};
      },
  };
  for (const auto change : changes) {
    auto c = good;
    change(c);
    const Four bad(c);
    CHECK_FALSE(bad.is_valid());
    CHECK_FALSE(bad.forward(deg(109)));
    CHECK(bad.inverse_all(kUp, 0.1).empty());
  }
}

TEST_CASE("matches: the poses of the machine as it is built, and no others") {
  Random random;
  int own = 0, others = 0;
  const auto about = [](const V &centre, const V &point, double angle) {
    const V d = point - centre;
    return centre + V(d.x() * std::cos(angle) - d.y() * std::sin(angle),
                      d.x() * std::sin(angle) + d.y() * std::cos(angle));
  };
  for (int i = 0; i < 400; i++) {
    auto config = random_config(random, i % 2 ? Link::Rocker : Link::Coupler);
    if (i % 5 == 0) { // the two ways a parallelogram goes round
      const double base = random(0.3, 1), crank = random(0.2, 1);
      config = Four::Config{.pivot_b = V(base, 0),
                            .crank = crank,
                            .coupler = base,
                            .rocker = crank,
                            .closure = i % 10 ? Side::Left : Side::Right,
                            .tool_link = config.tool_link,
                            .tool = config.tool};
    }
    const Four four(config);
    REQUIRE(four.is_valid());
    auto mirrored = config;
    mirrored.closure = config.closure == Side::Left ? Side::Right : Side::Left;
    const Four other(mirrored);
    for (int k = 0; k < 20; k++) {
      const double q = random(-kPi, kPi);
      const auto pose = four.forward(q), beside = other.forward(q);
      if (!pose || four.singularity(*pose).transmission < 0.02)
        continue;
      CAPTURE(i);
      CHECK(four.matches(*pose));
      const FourBar<float> small(config.cast<float>());
      const auto rounded = small.forward(static_cast<float>(q));
      REQUIRE(rounded);
      CHECK(small.matches(*rounded));
      own++;
      if (beside && beside->joint.distance(pose->joint) > 0.05) {
        CHECK_FALSE(four.matches(*beside));
        others++;
      }
      // one thing wrong at a time
      auto wrong = *pose;
      wrong.q += deg(3);
      CHECK_FALSE(four.matches(wrong));
      wrong = *pose; // the joint about pivot B, or about the pin: a link too long or short
      wrong.joint = about(config.pivot_b, pose->joint, deg(3));
      const double coupler_off = std::abs(wrong.joint.distance(pose->crank_pin) - config.coupler);
      if (coupler_off > 0.02)
        CHECK_FALSE(four.matches(wrong));
      wrong = *pose;
      wrong.tool += V(0.03, 0.03);
      CHECK_FALSE(four.matches(wrong));
    }
  }
  CHECK(own > 1000);
  CHECK(others > 500);
}

TEST_CASE_TEMPLATE(
    "with a pin nearer pivot B than the links differ they are no longer than they are", T, float,
    double) {
  using Vec = espp::Vector2d<T>;
  std::mt19937 random(5);
  std::uniform_real_distribution<double> u(0, 1);
  const double epsilon = std::numeric_limits<T>::epsilon();
  int inside = 0;
  for (int n = 0; n < 20000; n++) {
    // a kite, or all but, about as far from one as the tolerance allows for
    const T base = T(0.1 + 0.4 * u(random)), coupler = T(0.05 + 0.4 * u(random));
    const T rocker = T(coupler + (2 * u(random) - 1) * 300 * epsilon);
    const FourBar<T> four({.pivot_a = Vec(0, 0),
                           .pivot_b = Vec(base, 0),
                           .crank = base,
                           .coupler = coupler,
                           .rocker = rocker,
                           .closure = n % 2 == 0 ? Side::Left : Side::Right});
    const auto pose = four.forward(T((2 * u(random) - 1) * 1000 * epsilon));
    if (!pose)
      continue;
    inside += pose->crank_pin.distance(Vec(base, 0)) < std::abs(coupler - rocker);
    CAPTURE(n);
    CHECK(pose->joint.distance(pose->crank_pin) == doctest::Approx(coupler).epsilon(1e4 * epsilon));
    CHECK(pose->joint.distance(Vec(base, 0)) == doctest::Approx(rocker).epsilon(1e4 * epsilon));
    CHECK(four.matches(*pose));
  }
  CHECK(inside > 1000);
}

TEST_CASE("float: a crank's pin all but on pivot B gives a pose or none, never NaN") {
  // a kite, whose joint may be anywhere round pivot B with the pin right on it
  const FourBar<float> kite({.pivot_a = espp::Vector2d<float>(-1, 0),
                             .pivot_b = espp::Vector2d<float>(0, 0),
                             .crank = 1,
                             .coupler = 0.5f,
                             .rocker = 0.5f});
  // and a rhombus crossed, folded on itself there
  const FourBar<float> crossed({.pivot_a = espp::Vector2d<float>(-1, 0),
                                .pivot_b = espp::Vector2d<float>(0, 0),
                                .crank = 1,
                                .coupler = 1,
                                .rocker = 1,
                                .closure = Side::Right});
  int poses = 0;
  for (const auto &four : {kite, crossed}) {
    REQUIRE(four.is_valid());
    CHECK_FALSE(four.forward(0));
    for (float q = 1e-37f; q < 0.1f; q *= 1.7f) {
      for (const float angle : {q, -q}) {
        const auto pose = four.forward(angle);
        if (!pose)
          continue;
        poses++;
        CHECK(std::isfinite(pose->joint.x() + pose->joint.y() + pose->tool.x() + pose->tool.y()));
        CHECK(pose->joint.magnitude() == doctest::Approx(four.config().rocker));
      }
    }
  }
  CHECK(poses > 200);
}

TEST_CASE_TEMPLATE("a kite's joint flips over, which is not a pose at the height it jumps past", T,
                   float, double) {
  // crank and base of one length, coupler and rocker of another
  using Vec = espp::Vector2d<T>;
  int asked = 0, solutions = 0, missed = 0;
  for (int k = 0; k < 60; k++) {
    const T base = T(0.1) + T(0.006) * T(k), arm = T(0.45) - T(0.005) * T(k);
    const FourBar<T> four({.pivot_a = Vec(0, 0),
                           .pivot_b = Vec(base, 0),
                           .crank = base,
                           .coupler = arm,
                           .rocker = arm,
                           .closure = k % 2 ? Side::Left : Side::Right,
                           .tool_link = k % 3 ? Link::Rocker : Link::Coupler,
                           .tool = Vec(T(0.1) - T(0.003) * T(k), T(0.05))});
    if (!four.is_valid())
      continue;
    for (T q = -3; q < T(3.1); q += T(0.31)) {
      const auto pose = four.forward(q);
      if (!pose)
        continue;
      asked++;
      CAPTURE(k);
      CAPTURE(q);
      const auto all = four.inverse_all(Vec(0, 1), pose->tool.y());
      for (const auto &s : all) {
        solutions++;
        CHECK(std::abs(s.tool.y() - pose->tool.y()) < T(2e-3));
      }
      const bool there = std::any_of(all.begin(), all.end(),
                                     [&](const auto &s) { return near_angle(s.q, q, 0.02); });
      if (four.config().tool_link == Link::Rocker)
        CHECK(there);
      else // the search may miss two in one of its steps
        missed += !there;
    }
    // and nothing for a height it never has
    CHECK(four.inverse_all(Vec(0, 1), T(5)).empty());
  }
  CHECK(asked > 800);
  CHECK(solutions > 1200);
  CHECK(missed < 4);
}
