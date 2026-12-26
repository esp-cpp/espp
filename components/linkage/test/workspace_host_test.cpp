// Host tests of Workspace, its limits and the parts they compare. The STEM seat's
// limits are checked against its firmware's own rule, written out here a second
// time, on a grid over everything the linkage can reach; its pin clearances
// against the table in its Geometry.md; the gap between parts against a brute
// force one; moves, getting back in, the joint error and everything that must be
// refused.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdlib>
#include <iterator>
#include <limits>
#include <new>
#include <numbers>
#include <optional>
#include <random>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include <doctest/doctest.h>

#include "golden_five_bar.hpp"
#include "golden_four_bar.hpp"
#include "workspace.hpp"

using espp::FiveBar;
using espp::FourBar;
using espp::Workspace;
using espp::linkage::AngleRange;
using espp::linkage::Body;
using espp::linkage::Bounds;
using espp::linkage::Clearance;
using espp::linkage::Conditioning;
using espp::linkage::Frame;
using espp::linkage::HoldingTorque;
using espp::linkage::JointRange;
using espp::linkage::JointRegion;
using espp::linkage::Part;
using espp::linkage::Point;
using espp::linkage::PointRegion;
using espp::linkage::PointSide;
using espp::linkage::Side;

namespace {
size_t g_allocations = 0;
} // namespace

// count what the test allocates, to check that asking a workspace does not
void *operator new(std::size_t size) {
  g_allocations++;
  if (void *p = std::malloc(size > 0 ? size : 1))
    return p;
  throw std::bad_alloc();
}
void operator delete(void *p) noexcept { std::free(p); }
void operator delete(void *p, std::size_t) noexcept { std::free(p); }

namespace {
using V = espp::Vector2d<double>;
using Five = FiveBar<double>;
using Four = FourBar<double>;
using SeatSpace = Workspace<Five>;
using CornerSpace = Workspace<Four>;
using SeatReason = SeatSpace::Reason;
using CornerReason = CornerSpace::Reason;
using golden_five_bar::deg;
namespace stem_range = golden_five_bar::stem_range;

constexpr double kInfinity = std::numeric_limits<double>::infinity();
constexpr double kNan = std::numeric_limits<double>::quiet_NaN();

Five stem() { return Five(golden_five_bar::stem_seat().config); }

/// The cranks stay crossed: each one's end pin stays on its side of the other
/// (Geometry.md section 6: cross(J2 - M1, J1 - M1) > 0 and cross(J1 - M2, J2 - M2) < 0,
/// with J2 knee A and J1 knee B).
std::vector<SeatSpace::Limit> pin_limits() {
  return {{.name = "knee B's pin on crank A",
           .rule = PointSide<double>{.start = Point::PivotA,
                                     .end = Point::KneeA,
                                     .point = Point::KneeB,
                                     .side = Side::Left}},
          {.name = "knee A's pin on crank B",
           .rule = PointSide<double>{.start = Point::PivotB,
                                     .end = Point::KneeB,
                                     .point = Point::KneeA,
                                     .side = Side::Right}}};
}

/// The STEM seat as its firmware limits it.
SeatSpace::Config stem_config() {
  SeatSpace::Config c{.limits = pin_limits()};
  c.limits.push_back(
      {.name = "bench study", .rule = JointRegion<double>{stem_range::joint_outline()}});
  c.limits.push_back({.name = "clearance region",
                      .rule = PointRegion<double>{.outline = stem_range::tool_outline()}});
  return c;
}

/// Whether the firmware's outline encloses the tool, in mm (window_contains()).
bool firmware_window(double x, double y) {
  bool in = false;
  const auto &r = stem_range::kRegion;
  for (size_t i = 0, j = r.size() - 1; i < r.size(); j = i++) {
    if ((r[i][1] > y) != (r[j][1] > y) &&
        x < (r[j][0] - r[i][0]) * (y - r[i][1]) / (r[j][1] - r[i][1]) + r[i][0])
      in = !in;
  }
  return in;
}

std::vector<V> rectangle(double x_min, double y_min, double x_max, double y_max) {
  return {V(x_min, y_min), V(x_max, y_min), V(x_max, y_max), V(x_min, y_max)};
}

double gap_of(const Part<double> &a, const Frame<double> &at_a, const Part<double> &b,
              const Frame<double> &at_b, double enough = kInfinity) {
  return espp::linkage::gap(a, at_a, Bounds<double>::of(a), b, at_b, Bounds<double>::of(b), enough);
}
Frame<double> placed(double x, double y, double degrees = 0) {
  return {.origin = V(x, y), .along = V(std::cos(deg(degrees)), std::sin(deg(degrees)))};
}

template <typename Space> std::string why(const Space &space, const typename Space::Check &check) {
  return std::string(space.describe(check));
}
} // namespace

// --- the gap between parts ---------------------------------------------------

TEST_CASE("gap: pins, bars and outlines apart") {
  const Part<double> pin{.outline = {V(0, 0)}, .radius = 0.01};
  const Part<double> bar{.outline = {V(0, 0), V(0.3, 0)}, .radius = 0.02};
  const Part<double> block{.outline = rectangle(-0.1, -0.05, 0.1, 0.05)};
  CHECK(gap_of(pin, placed(0, 0), pin, placed(0.3, 0.4)) == doctest::Approx(0.48));
  CHECK(gap_of(pin, placed(0.15, 0.1), bar, placed(0, 0)) == doctest::Approx(0.07));
  // past its end the distance is to the end, not to the line
  CHECK(gap_of(pin, placed(0.33, 0.04), bar, placed(0, 0)) == doctest::Approx(0.02));
  CHECK(gap_of(bar, placed(0, 0), bar, placed(0, 0.1, 90)) == doctest::Approx(0.06));
  CHECK(gap_of(block, placed(0, 0), block, placed(0.5, 0)) == doctest::Approx(0.3));
  // a corner of a turned block faces the other's side
  CHECK(gap_of(block, placed(0, 0), block, placed(0, 0.3, 90)) == doctest::Approx(0.15));
  CHECK(gap_of(block, placed(0, 0), block, placed(0, 0.3, 45)) ==
        doctest::Approx(0.25 - 0.15 * std::sqrt(0.5)));
  // the same either way round
  CHECK(gap_of(bar, placed(0.2, 0.3, 30), block, placed(0, 0)) ==
        doctest::Approx(gap_of(block, placed(0, 0), bar, placed(0.2, 0.3, 30))));
}

TEST_CASE_TEMPLATE("gap: nothing is told of a part or a place that is not one", T, float, double) {
  // asked for directly, without a Workspace to look at the parts first
  using espp::Vector2d;
  using P = Vector2d<T>;
  const T nan = std::numeric_limits<T>::quiet_NaN(), infinity = std::numeric_limits<T>::infinity();
  const Part<T> pin{.outline = {P(0, 0)}, .radius = T(0.1)};
  const Frame<T> here{}, there{.origin = P(1, 0)};
  const auto lost = [&](const Part<T> &part, const Frame<T> &at) {
    CHECK(gap(part, at, pin, there) == -infinity);
    CHECK(gap(pin, there, part, at) == -infinity);
    // and with bounds that were worked out before, however near is enough
    const auto of_part = Bounds<T>::of(part), of_pin = Bounds<T>::of(pin);
    for (const T enough : {T(0), T(0.01), T(10), infinity}) {
      CHECK(gap(part, at, of_part, pin, there, of_pin, enough) == -infinity);
      CHECK(gap(pin, there, of_pin, part, at, of_part, enough) == -infinity);
    }
  };
  const std::vector<P> triangle{P(0, 0), P(T(0.2), 0), P(0, T(0.1))};
  CHECK(static_cast<double>(gap(Part<T>{.outline = triangle}, here, pin, there)) ==
        doctest::Approx(0.7)); // (which it is when they are)
  for (const T bad : {nan, infinity, -infinity}) {
    for (size_t which = 0; which < triangle.size(); which++) {
      for (const P &wrong : {P(bad, 0), P(0, bad), P(bad, bad)}) {
        auto corners = triangle;
        corners[which] = wrong;
        lost({.outline = corners}, here);
        lost({.outline = {corners[which]}}, here);
        lost({.outline = {P(0, 0), wrong}, .radius = T(0.05)}, here);
      }
    }
    lost({.outline = triangle, .radius = bad}, here);
    lost({.outline = triangle}, {.origin = P(bad, 0)});
    lost({.outline = triangle}, {.along = P(bad, 0)});
  }
  lost({.outline = triangle, .radius = T(-0.01)}, here);
  lost({}, here);
  // bounds that were not worked out say nothing of a part: here one is right in the other
  const Part<T> plate{
      .outline = {P(T(-0.3), T(-0.1)), P(T(0.3), T(-0.1)), P(T(0.3), T(0.1)), P(T(-0.3), T(0.1))}},
      dot{.outline = {P(T(0.25), 0)}, .radius = T(0.02)};
  const auto of_plate = Bounds<T>::of(plate), of_dot = Bounds<T>::of(dot);
  CHECK(gap(plate, here, of_plate, dot, here, of_dot, T(0.01)) < T(-0.05));
  for (const T enough : {T(0), T(0.01), infinity}) {
    CHECK(gap(plate, here, {}, dot, here, {}, enough) == -infinity);
    CHECK(gap(plate, here, of_plate, dot, here, {}, enough) == -infinity);
    CHECK(gap(plate, here, {}, dot, here, of_dot, enough) == -infinity);
  }
  // nor is what is too large to be multiplied apart, or too small, when it is not: two wheels
  // that are half into each other, and a plate and a wheel
  constexpr int most = std::numeric_limits<T>::max_exponent10 - 2;
  for (int tens = -most; tens < most; tens += sizeof(T) == 4 ? 1 : 7) {
    const T much = std::pow(T(10), T(tens));
    CAPTURE(tens);
    for (int i = 0; i < 40; i++) {
      const T turn = T(i) / 6;
      const Part<T> wheel{.outline = {P(much * T(0.3), 0)}, .radius = much},
          sheet{.outline = {P(-much, -much), P(much, -much), P(much, much), P(-much, much)}};
      const Frame<T> at{.origin = P(much * std::cos(turn) * T(0.5), much * std::sin(turn) * T(0.5)),
                        .along = P(std::cos(turn), std::sin(turn))};
      const auto into = [&](const Part<T> &a, const Part<T> &b) {
        for (const T enough : {T(0), much / 100, infinity})
          CHECK(gap(a, here, Bounds<T>::of(a), b, at, Bounds<T>::of(b), enough) < 0);
      };
      into(wheel, wheel);
      into(wheel, sheet);
      into(sheet, wheel);
      into(sheet, sheet);
    }
  }
  // a link's frame rounds where its machine is far from the origin of the plane
  CHECK(std::isfinite(gap(plate, {.along = P(T(1.0002), 0)}, pin, there)));
  CHECK(gap(plate, {.along = P(T(1.001), 0)}, pin, there) == -infinity);
  // which side of it is in cannot be told of one that crosses itself
  lost({.outline = {P(0, 0), P(2, 1), P(2, 0), P(0, 1)}}, here);
  // nor how large a part is in a frame that does more than turn
  for (const T length : {T(0), T(0.5), T(0.999), T(2)})
    lost({.outline = triangle}, {.along = P(length, 0)});
  const T half_root = std::sqrt(T(0.5));
  CHECK(std::isfinite(
      gap(Part<T>{.outline = triangle}, {.along = P(half_root, half_root)}, pin, there)));
}

TEST_CASE("gap: overlapping parts give how deep, or that it cannot be told") {
  const Part<double> pin{.outline = {V(0, 0)}, .radius = 0.01};
  const Part<double> bar{.outline = {V(-0.3, 0), V(0.3, 0)}, .radius = 0.02};
  const Part<double> block{.outline = rectangle(-0.1, -0.05, 0.1, 0.05)};
  // a wall thinner than rounding, on the side of a block: across it
  const Part<double> flag{
      .outline = {V(0, 0), V(0.1, 0), V(0.1, 0.1), V(1e-15, 0.1), V(1e-15, 0.4), V(0, 0.4)}};
  REQUIRE(flag.is_valid());
  CHECK(gap_of(flag, placed(0, 0), pin, placed(0.05, 0.15)) == doctest::Approx(0.04));
  CHECK(gap_of(flag, placed(0, 0), bar, placed(0.05, 0.3)) == -kInfinity);
  // edges of the bars' round ends overlap, their centre lines do not
  CHECK(gap_of(bar, placed(0, 0), bar, placed(0, 0.03)) == doctest::Approx(-0.01));
  CHECK(gap_of(pin, placed(0, 0.03), block, placed(0, 0)) == doctest::Approx(-0.02 - 0.01));
  // a block's corner 1 mm into another's side
  CHECK(gap_of(block, placed(0, 0), block, placed(0.05, 0.099)) == doctest::Approx(-0.001));
  // a bar of no length is a pin
  const Part<double> dot{.outline = {V(0, 0), V(0, 0)}, .radius = 0.02};
  CHECK(gap_of(dot, placed(0, 0), pin, placed(0, 0)) == doctest::Approx(-0.03));
  CHECK(gap_of(dot, placed(0, 0), dot, placed(0, 0)) == doctest::Approx(-0.04));
  // two bars crossed: out past the nearer end, 0.3 away
  CHECK(gap_of(bar, placed(0, 0), bar, placed(0, 0, 90)) == doctest::Approx(-0.3 - 0.04));
  CHECK(gap_of(bar, placed(0, 0), bar, placed(0, 0.1, 90)) == doctest::Approx(-0.2 - 0.04));
  // a cross and an L that is not convex, with no corner of either in the other: which
  // way is out?
  const Part<double> ell{.outline = {V(-0.2, 0), V(0.2, 0), V(0.2, 0.02), V(-0.18, 0.02),
                                     V(-0.18, 0.2), V(-0.2, 0.2)}};
  CHECK(gap_of(ell, placed(0, 0), block, placed(0.05, 0.03)) == -kInfinity);
  CHECK(gap_of(ell, placed(0, 0), bar, placed(0.05, 0.1, 80)) == -kInfinity);
  // the far side of nothing: one inside the other
  const Part<double> ring{.outline = rectangle(-1, -1, 1, 1)};
  CHECK(gap_of(ring, placed(0, 0), block, placed(0, 0)) < -0.8);
  CHECK(gap_of(block, placed(0, 0), ring, placed(0, 0)) < -0.8);
}

TEST_CASE("gap: a block as wide as the one it sinks into") {
  // every corner of one is on an edge of the other, and no edge crosses one
  const auto wide = rectangle(-0.1, -0.05, 0.1, 0.05);
  for (size_t first = 0; first < wide.size(); first++) { // whichever corner is listed first
    auto turned = wide;
    std::rotate(turned.begin(), turned.begin() + static_cast<std::ptrdiff_t>(first), turned.end());
    const Part<double> a{.outline = wide}, b{.outline = turned};
    CAPTURE(first);
    CHECK(gap_of(a, placed(0, 0), b, placed(0, 0.101)) == doctest::Approx(0.001));
    for (const double depth : {0.0005, 0.002, 0.01, 0.04})
      CHECK(gap_of(a, placed(0, 0), b, placed(0, 0.1 - depth)) == doctest::Approx(-depth));
    // the same place, or slid along it: its height is the shorter way out
    CHECK(gap_of(a, placed(0, 0), b, placed(0, 0)) == doctest::Approx(-0.1));
    CHECK(gap_of(a, placed(0, 0), b, placed(0.05, 0)) == doctest::Approx(-0.1));
    CHECK(gap_of(a, placed(0, 0), b, placed(0.15, 0)) == doctest::Approx(-0.05));
    // resting on it
    CHECK(gap_of(a, placed(0, 0), b, placed(0, 0.1)) == doctest::Approx(0));
    CHECK(gap_of(a, placed(0, 0), b, placed(0.03, 0.1)) == doctest::Approx(0));
  }
  // the same with a notch in its far side, so not convex: the sides that run along
  // each other still have no corner inside, and how far in it is cannot be told
  const Part<double> block{.outline = wide};
  const Part<double> notched{.outline = {V(-0.1, -0.05), V(0.1, -0.05), V(0.1, 0.05), V(0.02, 0.05),
                                         V(0, 0.03), V(-0.02, 0.05), V(-0.1, 0.05)}};
  CHECK(gap_of(block, placed(0, 0), notched, placed(0, 0.101)) == doctest::Approx(0.001));
  CHECK(gap_of(block, placed(0, 0), notched, placed(0, 0.1)) == doctest::Approx(0));
  for (const double depth : {0.0005, 0.002, 0.01})
    CHECK(gap_of(block, placed(0, 0), notched, placed(0, 0.1 - depth)) == -kInfinity);
  // a shape that is not convex in its own place, and resting in its own notch
  CHECK(gap_of(notched, placed(0, 0), notched, placed(0, 0)) == -kInfinity);
  const Part<double> wedge{.outline = {V(0, 0), V(0.02, 0.02), V(0, 0.2), V(-0.02, 0.02)}};
  CHECK(gap_of(notched, placed(0, 0), wedge, placed(0, 0.03)) == doctest::Approx(0));
  CHECK(gap_of(notched, placed(0, 0), wedge, placed(0, 0.031)) > 0);
  CHECK(gap_of(notched, placed(0, 0), wedge, placed(0, 0.028)) == -kInfinity);
  // with something round both, resting is just another depth
  const Part<double> padded{.outline = wide, .radius = 0.01};
  for (double y = 0.09; y <= 0.13; y += 0.001)
    CHECK(gap_of(padded, placed(0, 0), padded, placed(0, y)) == doctest::Approx(y - 0.1 - 0.02));
}

TEST_CASE("gap: overlapping convex parts, against every direction out") {
  // the least the two overlap by, looking along any direction, is the shortest way apart
  std::mt19937 rng(11);
  std::uniform_real_distribution<double> where(-0.12, 0.12), turn(0, 360), size(0.02, 0.15);
  std::uniform_int_distribution<int> corners(1, 7);
  const auto shape = [&] {
    Part<double> part{.radius = size(rng) / 10};
    const int n = corners(rng);
    const double wide = size(rng), high = size(rng), start = deg(turn(rng));
    for (int i = 0; i < n; i++) { // round an ellipse
      const double a = start + 2 * std::numbers::pi * i / n;
      part.outline.emplace_back(wide * std::cos(a), high * std::sin(a));
    }
    if (rng() % 2 != 0) // clockwise as well
      std::reverse(part.outline.begin(), part.outline.end());
    return part;
  };
  int overlapping = 0;
  for (int i = 0; i < 600; i++) {
    const auto a = shape(), b = shape();
    const auto at_a = placed(where(rng), where(rng), turn(rng)),
               at_b = placed(where(rng), where(rng), turn(rng));
    const double gap = gap_of(a, at_a, b, at_b);
    double least = kInfinity;
    for (int degrees = 0; degrees < 360; degrees++) {
      const V n(std::cos(deg(degrees)), std::sin(deg(degrees)));
      const auto reach = [](const Part<double> &part, const Frame<double> &at, const V &way) {
        std::vector<double> out(part.outline.size());
        std::transform(part.outline.begin(), part.outline.end(), out.begin(),
                       [&](const V &p) { return way.dot(at.to_plane(p)); });
        return *std::max_element(out.begin(), out.end());
      };
      least = std::min(least, reach(a, at_a, n) + reach(b, at_b, n * -1.0));
    }
    CAPTURE(i);
    // apart, the same measure is minus the distance
    const double expected = -least - a.radius - b.radius;
    CHECK(gap >= expected - 1e-12);
    CHECK(gap <= expected + 0.004); // a degree of the most a corner is out
    overlapping += least > 0;
  }
  CHECK(overlapping > 200);
}

TEST_CASE("gap: it changes no faster than the parts move, touching or not") {
  // so a move that gets a part out by 1 mm is seen to, with no hole on the way
  const Part<double> bar{.outline = {V(-0.2, 0), V(0.2, 0)}, .radius = 0.01};
  const Part<double> block{.outline = rectangle(-0.1, -0.05, 0.1, 0.05), .radius = 0.002};
  for (const double degrees : {0.0, 30.0, 90.0}) {
    for (const auto &part : {bar, block}) {
      double last = gap_of(block, placed(0, 0), part, placed(-0.4, 0.02, degrees));
      for (double x = -0.4; x <= 0.4; x += 0.001) {
        const double gap = gap_of(block, placed(0, 0), part, placed(x, 0.02, degrees));
        CAPTURE(x);
        CHECK(std::abs(gap - last) <= 0.001 + 1e-9);
        last = gap;
      }
    }
  }
}

TEST_CASE("gap: `enough` only skips work, never reports a gap that is not there") {
  std::mt19937 rng(7);
  std::uniform_real_distribution<double> where(-0.4, 0.4), turn(0, 360);
  const Part<double> a{
      .outline = {V(0, 0), V(0.2, 0), V(0.2, 0.05), V(0.05, 0.05), V(0.05, 0.2), V(0, 0.2)},
      .radius = 0.004}; // an L: not convex
  const Part<double> b{.outline = rectangle(-0.06, -0.02, 0.06, 0.02)};
  int far = 0;
  for (int i = 0; i < 2000; i++) {
    const auto at_a = placed(where(rng), where(rng), turn(rng)),
               at_b = placed(where(rng), where(rng), turn(rng));
    const double exact = gap_of(a, at_a, b, at_b), quick = gap_of(a, at_a, b, at_b, 0.05);
    CAPTURE(i);
    if (exact < 0.05) {
      CHECK(quick == exact);
    } else {
      CHECK(quick >= 0.05);
      CHECK(quick <= exact + 1e-12);
      far++;
    }
  }
  CHECK(far > 500);
}

TEST_CASE("gap: against the nearest of many points along both edges") {
  const auto along = [](const Part<double> &part, const Frame<double> &at) {
    std::vector<V> points;
    const size_t n = part.outline.size();
    for (size_t i = 0; i < n; i++) {
      const V from = part.outline[i], to = part.outline[(i + 1) % n];
      for (int k = 0; k < 60; k++)
        points.push_back(at.to_plane(from + (to - from) * (k / 60.0)));
    }
    return points;
  };
  std::mt19937 rng(11);
  std::uniform_real_distribution<double> where(-0.3, 0.3), turn(0, 360);
  const Part<double> a{
      .outline = {V(0, 0), V(0.2, 0), V(0.2, 0.05), V(0.05, 0.05), V(0.05, 0.2), V(0, 0.2)}};
  const Part<double> b{.outline = {V(-0.08, -0.03), V(0.09, -0.02), V(0.03, 0.05)}};
  int apart = 0, overlapping = 0;
  for (int i = 0; i < 300; i++) {
    const auto at_a = placed(where(rng), where(rng), turn(rng)),
               at_b = placed(where(rng), where(rng), turn(rng));
    const auto points_a = along(a, at_a), points_b = along(b, at_b);
    double nearest = kInfinity;
    for (const auto &p : points_a) {
      const auto closest =
          std::min_element(points_b.begin(), points_b.end(),
                           [&](const V &q, const V &r) { return p.distance(q) < p.distance(r); });
      nearest = std::min(nearest, p.distance(*closest));
    }
    using espp::linkage::detail::encloses;
    const bool inside =
        std::any_of(points_b.begin(), points_b.end(),
                    [&](const V &q) { return encloses(a.outline, at_a.to_body(q)); }) ||
        std::any_of(points_a.begin(), points_a.end(),
                    [&](const V &p) { return encloses(b.outline, at_b.to_body(p)); });
    const double found = gap_of(a, at_a, b, at_b);
    CAPTURE(i);
    if (inside) {
      CHECK(found < 0);
      overlapping++;
    } else if (nearest > 0.005) { // the samples are up to 3.4 mm apart
      CHECK(found <= nearest + 1e-12);
      CHECK(found >= nearest - 0.0035);
      apart++;
    }
  }
  CHECK(apart > 100);
  CHECK(overlapping > 30);
}

TEST_CASE("Part::from_drawing puts a drawn outline on its link") {
  const auto five = stem();
  const SeatSpace space(five, {});
  const auto home = five.inverse(V(0.066, 0.2085));
  REQUIRE(home);
  // drawn at home, as in the CAD, then carried by the link
  const std::vector<V> drawn{home->knee_a, home->joint, home->tool};
  for (const Body body : {Body::DistalA, Body::ProximalA, Body::Tool, Body::Ground}) {
    const auto part = Part<double>::from_drawing(body, space.frame(*home, body), drawn, 0.01);
    CHECK(part.body == body);
    for (size_t i = 0; i < drawn.size(); i++)
      CHECK(space.frame(*home, body).to_plane(part.outline[i]).distance(drawn[i]) < 1e-12);
  }
  const auto part =
      Part<double>::from_drawing(Body::DistalA, space.frame(*home, Body::DistalA), drawn);
  const auto up = five.inverse(V(0.1, 0.45));
  REQUIRE(up);
  const auto frame = space.frame(*up, Body::DistalA);
  CHECK(frame.to_plane(part.outline[0]).distance(up->knee_a) < 1e-9);
  CHECK(frame.to_plane(part.outline[1]).distance(up->joint) < 1e-9);
  CHECK(frame.to_plane(part.outline[2]).distance(up->tool) < 1e-9);
}

// --- a real machine: the STEM seat -------------------------------------------

TEST_CASE("STEM seat: the pins' clearances are the ones in its Geometry.md") {
  // section 7: from each crank's end pin to the other crank, mm
  const std::array<std::array<double, 2>, 5> published{
      {{108.3, 150.8}, {100.3, 140.9}, {56.4, 122.7}, {242.0, 146.7}, {100.2, 211.6}}};
  const auto golden = golden_five_bar::stem_seat();
  const Five five(golden.config);
  const Part<double> crank_a{.body = Body::ProximalA, .outline = {V(0, 0), V(0.310, 0)}};
  const Part<double> crank_b{.body = Body::ProximalB, .outline = {V(0, 0), V(0.270, 0)}};
  const Part<double> pin_a{.body = Body::ProximalA, .outline = {V(0.310, 0)}};
  const Part<double> pin_b{.body = Body::ProximalB, .outline = {V(0.270, 0)}};
  const SeatSpace space(
      five,
      {.limits = {{.name = "pin B", .rule = Clearance<double>{pin_b, crank_a}, .keep = 0.050},
                  {.name = "pin A", .rule = Clearance<double>{pin_a, crank_b}, .keep = 0.050}}});
  REQUIRE(space.is_valid());
  for (size_t i = 0; i < published.size(); i++) {
    CAPTURE(golden.poses[i].name);
    const auto pose = five.inverse(golden.poses[i].tool);
    REQUIRE(pose);
    CHECK(std::abs(space.margin(0, *pose) * 1000 + 50 - published[i][0]) < 0.06);
    CHECK(std::abs(space.margin(1, *pose) * 1000 + 50 - published[i][1]) < 0.06);
  }
}

TEST_CASE("STEM seat: the pins set its floor, which the solver does not know") {
  const auto five = stem();
  const SeatSpace space(five, {.limits = pin_limits()});
  const SeatSpace bare(five, {});
  const auto home = five.inverse(V(0.066, 0.2085));
  REQUIRE(home);
  CHECK(space.check(*home).ok());
  // straight down from home it stops 125 mm up, as measured on the machine's CAD
  const auto down = space.check_line(*home, V(0.066, 0.100));
  CHECK_FALSE(down.ok());
  CHECK(down.check.reason == SeatReason::Limit);
  CHECK(why(space, down.check) == "knee B's pin on crank A");
  CHECK(std::abs(down.pose.tool.y() - 0.125) < 0.001);
  // the linkage alone would go on
  const auto further = bare.check_line(*home, V(0.066, 0.100));
  CHECK(further.pose.tool.y() < down.pose.tool.y() - 0.005);
  // up, its reach ends 576 mm up
  const auto up = space.check_line(*home, V(0.066, 0.600));
  CHECK_FALSE(up.ok());
  CHECK(up.check.reason == SeatReason::NoPose);
  CHECK(std::abs(up.pose.tool.y() - 0.576) < 0.001);
}

TEST_CASE("STEM seat: the pin limits are its Geometry.md's rule, everywhere it closes") {
  const auto five = stem();
  const SeatSpace space(five, {.limits = pin_limits()});
  int allowed = 0, refused = 0;
  for (double a = -60; a <= 120; a += 1.7) {
    for (double b = 60; b <= 240; b += 1.7) {
      const auto pose = five.forward(V(deg(a), deg(b)));
      if (!pose)
        continue;
      const V m2 = five.config().pivot_b;
      const double pin_b = pose->knee_a.cross(pose->knee_b);
      const double pin_a = (pose->knee_b - m2).cross(pose->knee_a - m2);
      if (std::abs(pin_a) < 1e-9 || std::abs(pin_b) < 1e-9)
        continue;
      const bool crossed = pin_b > 0 && pin_a < 0;
      (crossed ? allowed : refused)++;
      CHECK(space.check(*pose).ok() == crossed);
    }
  }
  CHECK(allowed > 1000);
  CHECK(refused > 10);
}

TEST_CASE("STEM seat: the workspace is the firmware's operable range") {
  // OperableRange::base_contains() and window_contains(), at every half degree of
  // both encoders the linkage closes at
  const auto five = stem();
  const SeatSpace space(five, stem_config());
  REQUIRE(space.is_valid());
  int reachable = 0, allowed = 0, by_study = 0, by_region = 0;
  for (double a = -90.13; a <= 180; a += 0.5) {
    for (double b = -120.07; b <= 100; b += 0.5) {
      const auto pose = five.forward(V(deg(a + stem_range::kZeroA), deg(b + stem_range::kZeroB)));
      if (!pose)
        continue;
      reachable++;
      const double x = pose->tool.x() * 1000, y = pose->tool.y() * 1000;
      const bool study = stem_range::joints_allowed(a, b), window = firmware_window(x, y);
      const auto check = space.check(*pose);
      if (check.ok() != (study && window)) {
        CAPTURE(a);
        CAPTURE(b);
        CHECK(check.ok() == (study && window));
      }
      allowed += check.ok();
      if (check.reason == SeatReason::Limit) {
        by_study += check.limit == 2;
        by_region += check.limit == 3;
      }
    }
  }
  // what a machine may use is far less than what its linkage reaches
  CHECK(reachable > 50000);
  CHECK(allowed > 5000);
  CHECK(allowed < reachable / 4);
  CHECK(by_study > 0);
  CHECK(by_region > 0);
  // the poses the firmware's own test names
  const auto at = [&](double x, double y) { return space.inverse(V(x / 1000, y / 1000)); };
  CHECK(at(120, 290));       // home
  CHECK_FALSE(at(170, 230)); // the old home: too near the deck's wires
  CHECK(at(280, 350));
  CHECK(at(-30, 400));
  CHECK(at(100, 560));
  CHECK_FALSE(at(120, 226)); // too near the mid-wheel motors
  CHECK_FALSE(at(60, 240));  // the bump over them
  CHECK_FALSE(at(300, 300));
}

TEST_CASE("STEM seat: two poses inside, and none on the straight line between") {
  const auto five = stem();
  const SeatSpace space(five, stem_config());
  // either side of the bump over the mid-wheel motors
  const auto rear = space.inverse(V(0.010, 0.240)), front = space.inverse(V(0.136, 0.236));
  REQUIRE(rear);
  REQUIRE(front);
  const auto across = space.check_line(*rear, front->tool);
  CHECK_FALSE(across.ok());
  CHECK(why(space, across.check) == "clearance region");
  CHECK(across.check.margin < 0);
  CHECK(across.fraction > 0);
  CHECK(across.fraction < 1);
  CHECK(space.check(across.pose).ok()); // it may go this far
  CHECK(across.inside);
  // over it is allowed
  const auto up = space.check_line(*rear, V(0.075, 0.270));
  REQUIRE(up.ok());
  const auto over = space.check_line(up.pose, front->tool);
  CHECK(over.ok());
  CHECK(over.inside);
  CHECK(over.fraction == 1);
  CHECK(over.pose.tool.distance(front->tool) < 1e-9);
}

TEST_CASE("a travel across +-180 degrees is one travel") {
  // the STEM's crank B passes 180 degrees on the way to max rearward
  const auto golden = golden_five_bar::stem_seat();
  const Five five(golden.config);
  const auto home = five.inverse(golden.poses[0].tool), rear = five.inverse(golden.poses[4].tool);
  REQUIRE(home);
  REQUIRE(rear);
  REQUIRE(home->q.y() > 0);
  REQUIRE(rear->q.y() < 0);
  const JointRange<double> crank_b{.joint = 1, .range = {deg(100), deg(200)}};
  const auto travel = [&](SeatSpace::Config config) {
    const SeatSpace space(five, std::move(config));
    REQUIRE(space.is_valid());
    const auto joints = space.check_move(*home, *rear), line = space.check_line(*home, rear->tool);
    CHECK(joints.ok());
    CHECK(line.ok());
    // the motor turned on past 180, not back round
    CHECK(joints.pose.q.y() == doctest::Approx(deg(360 - 178.46)).epsilon(1e-3));
    CHECK(line.pose.q.y() == doctest::Approx(deg(360 - 178.46)).epsilon(1e-3));
  };
  travel({.limits = {{.name = "crank B", .rule = crank_b}}}); // its middle, from the limit
  travel({.center = V(0, deg(150))});                         // given
  travel({});                                                 // the shorter way round
  // centred on 0 its motor would have to go back a whole turn
  const SeatSpace wrong(five, {.center = V(0, 0)});
  CHECK_FALSE(wrong.check_move(*home, *rear).ok());
  const auto line = wrong.check_line(*home, rear->tool);
  CHECK_FALSE(line.ok());
  CHECK(line.check.reason == SeatReason::NoPose);
  CHECK(std::abs(line.pose.q.y() - deg(180)) < deg(0.3)); // stopped at the jump
}

TEST_CASE("a move is checked right up to its end") {
  const auto five = stem();
  const auto from = five.inverse(V(0.120, 0.290));
  REQUIRE(from);
  for (const double turn : {0.1, 0.24, 0.26, 0.6, 7.3}) { // deg, about the 0.25 between checks
    const auto to = five.forward(from->q + V(deg(turn), -deg(turn / 3)));
    REQUIRE(to);
    CAPTURE(turn);
    // a stop just short of the end
    const double stop = to->q.x() - deg(0.01);
    const SeatSpace space(
        five,
        {.limits = {{.name = "stop", .rule = JointRange<double>{.range = {stop - 1, stop}}}}});
    CHECK(space.check(*from).ok());
    CHECK_FALSE(space.check(*to).ok());
    CHECK_FALSE(space.check_move(*from, *to).ok());
    CHECK_FALSE(space.check_line(*from, to->tool).ok());
    // and none
    const SeatSpace open(five, {});
    const auto joints = open.check_move(*from, *to), line = open.check_line(*from, to->tool);
    CHECK(joints.ok());
    CHECK(line.ok());
    CHECK(joints.fraction == 1);
    CHECK(line.fraction == 1);
    CHECK(joints.pose.tool.distance(to->tool) < 1e-12);
    CHECK(line.pose.tool.distance(to->tool) < 1e-9);
  }
}

TEST_CASE("the linkage's own knee stops count, either knee's") {
  const auto five = stem();
  const auto from = five.inverse(V(0.100, 0.300)), to = five.inverse(V(0.100, 0.500));
  REQUIRE(from);
  REQUIRE(to);
  const auto between = [](double a, double b) {
    return AngleRange<double>{std::min(a, b) - 1, (a + b) / 2};
  };
  for (const bool knee_a : {true, false}) {
    CAPTURE(knee_a);
    auto config = five.config();
    // the knee's angle halfway is where its stop is, on the far side of `from`
    const double start = knee_a ? from->knee_angle_a : from->knee_angle_b;
    const double finish = knee_a ? to->knee_angle_a : to->knee_angle_b;
    auto stop = between(start, finish);
    if (start > finish)
      stop = {(start + finish) / 2, start + 1};
    (knee_a ? config.knee_a : config.knee_b) = stop;
    const SeatSpace space(Five(config), {});
    REQUIRE(space.is_valid());
    CHECK(space.check(*from).ok());
    const auto refused = space.check(*to);
    CHECK(refused.reason == SeatReason::Stops);
    CHECK(refused.margin == doctest::Approx(-std::abs(finish - start) / 2));
    const auto line = space.check_line(*from, to->tool);
    CHECK(line.check.reason == SeatReason::Stops);
    CHECK(line.fraction > 0.1);
    // pressed past it, it may come back
    CHECK(space.check_line(*to, from->tool).ok());
    CHECK(space.check_move(*to, *from).ok());
  }
}

// --- getting back in ---------------------------------------------------------

TEST_CASE("found outside: it may come back in, and never go further out") {
  const auto five = stem();
  const SeatSpace space(five, stem_config());
  const auto outside = five.inverse(V(0.120, 0.226)); // 10 mm under the region
  const auto home = five.inverse(V(0.120, 0.290));
  REQUIRE(outside);
  REQUIRE(home);
  const auto check = space.check(*outside);
  CHECK(why(space, check) == "clearance region");
  CHECK(check.margin < -0.005);

  const auto hold = space.check_move(*outside, *outside);
  CHECK(hold.ok());
  CHECK_FALSE(hold.inside);

  const auto back = space.check_line(*outside, home->tool);
  CHECK(back.ok());
  CHECK_FALSE(back.inside); // it was not all inside
  CHECK(space.check(back.pose).ok());

  // part of the way back is better than nothing
  const auto nearer = space.check_line(*outside, V(0.120, 0.230));
  CHECK(nearer.ok());
  const auto there = space.check(nearer.pose);
  CHECK_FALSE(there.ok());
  // and it says so: it is not inside, and of what
  CHECK(nearer.check.reason == SeatReason::Returning);
  CHECK(nearer.check.limit == there.limit);
  CHECK(nearer.check.margin == there.margin);
  CHECK(why(space, nearer.check) == "still outside, on its way back in");
  CHECK(space.check_move(*outside, nearer.pose).check.reason == SeatReason::Returning);
  CHECK(back.check.reason == SeatReason::Inside);

  const auto deeper = space.check_line(*outside, V(0.120, 0.220));
  CHECK_FALSE(deeper.ok());
  CHECK(why(space, deeper.check) == "clearance region");
  CHECK(deeper.pose.tool.distance(outside->tool) < 0.002);

  // in and out again on one move: refused where it leaves
  const auto through = space.check_line(*outside, V(0.120, 0.600));
  CHECK_FALSE(through.ok());
  CHECK(space.check(through.pose).ok());
  CHECK(through.fraction > 0.5);
}

TEST_CASE("a move is stopped by a region of the joints, at its edge") {
  const auto five = stem();
  const auto from = five.inverse(V(0.120, 0.290)), to = five.inverse(V(0.120, 0.450));
  REQUIRE(from);
  REQUIRE(to);
  const V middle = (from->q + to->q) / 2.0;
  const double lo = std::min(from->q.x(), to->q.x()) - 1, hi = std::max(from->q.x(), to->q.x()) + 1;
  // up to where the first joint is halfway
  const bool rises = to->q.x() > from->q.x();
  const SeatSpace space(five, {.limits = {{.name = "joints",
                                           .rule = JointRegion<double>{rectangle(
                                               rises ? lo : middle.x(), middle.y() - 2,
                                               rises ? middle.x() : hi, middle.y() + 2)}}}});
  REQUIRE(space.is_valid());
  CHECK(space.check(*from).ok());
  for (const auto &move : {space.check_move(*from, *to), space.check_line(*from, to->tool)}) {
    CHECK(why(space, move.check) == "joints");
    CHECK(std::abs(move.pose.q.x() - middle.x()) < deg(0.26));
  }
}

TEST_CASE("found outside one limit: the others hold as usual") {
  const auto five = stem();
  // a stop just tightened past where the seat stands, and a ceiling
  const auto here = five.inverse(V(0.120, 0.290));
  REQUIRE(here);
  const SeatSpace space(
      five,
      {.limits = {
           {.name = "crank A",
            .rule = JointRange<double>{.range = {here->q.x() + deg(2), here->q.x() + deg(40)}}},
           {.name = "ceiling",
            .rule = PointRegion<double>{.outline = rectangle(-1, 0.32, 1, 1), .keep_out = true}}}});
  CHECK(why(space, space.check(*here)) == "crank A");
  CHECK(space.check(*here).margin == doctest::Approx(-deg(2)));
  const auto turned = [&](double a, double b) {
    const auto pose = five.forward(here->q + V(deg(a), deg(b)));
    REQUIRE(pose);
    return space.check_move(*here, *pose);
  };
  CHECK_FALSE(turned(-1, 0).ok());
  CHECK(turned(1, 0).ok());   // toward the stop, not there yet
  CHECK(turned(0, 1.5).ok()); // the other joint is free
  const auto up = turned(12, -12);
  CHECK_FALSE(up.ok());
  CHECK(why(space, up.check) == "ceiling");
}

TEST_CASE("parts that cross in the model: out while it can be told, else no move at all") {
  const auto five = stem();
  const auto home = five.inverse(V(0.066, 0.2085));
  REQUIRE(home);
  // the two cranks are drawn in one layer, and they are crossed
  const Part<double> crank_a{.body = Body::ProximalA, .outline = {V(0, 0), V(0.310, 0)}};
  const Part<double> crank_b{.body = Body::ProximalB, .outline = {V(0, 0), V(0.270, 0)}};
  const SeatSpace space(
      five, {.limits = {{.name = "cranks", .rule = Clearance<double>{crank_a, crank_b}}}});
  CHECK(why(space, space.check(*home)) == "cranks");
  CHECK(space.check(*home).margin < -0.01);
  // it can be told how far they cross, so it may uncross them and not cross them more
  const auto hold = space.check_move(*home, *home);
  CHECK(hold.check.reason == SeatReason::Returning);
  CHECK_FALSE(hold.inside);
  int out = 0, further_in = 0;
  for (const double a : {-6, -3, 0, 3, 6}) {
    for (const double b : {-6, -3, 0, 3, 6}) {
      const auto pose = five.forward(home->q + V(deg(a), deg(b)));
      REQUIRE(pose);
      const bool ok = space.check_move(*home, *pose).ok();
      const bool less = space.margin(0, *pose) >= space.margin(0, *home) - 1e-12;
      CHECK((less || !ok)); // crossed more: refused
      out += ok;
      further_in += !less;
    }
  }
  CHECK(out > 3);
  CHECK(further_in > 3);
  // a part that is not convex, crossed with no corner of either in the other
  const Part<double> hook{.body = Body::ProximalA,
                          .outline = {V(0, -0.005), V(0.310, -0.005), V(0.310, 0.1), V(0.300, 0.1),
                                      V(0.300, 0.005), V(0, 0.005)}};
  const SeatSpace hooked(
      five, {.limits = {{.name = "cranks", .rule = Clearance<double>{hook, crank_b}}}});
  REQUIRE(hooked.margin(0, *home) == -kInfinity);
  const auto stay = hooked.check_move(*home, *home);
  CHECK_FALSE(stay.ok());
  CHECK_FALSE(stay.inside);
  CHECK(why(hooked, stay.check) == "cranks");
  CHECK(stay.check.margin == 0); // not known
  CHECK(hooked.check(*home).margin == 0);
  CHECK_FALSE(hooked.check_line(*home, V(0.1, 0.3)).ok());
}

// --- the other limits --------------------------------------------------------

TEST_CASE("clearance: the seat's bar against something on the frame") {
  const auto five = stem();
  // a bracket under the bar's far end, and 25 mm to leave
  const Part<double> bar{.body = Body::DistalA, .outline = {V(0, 0), V(0.270, 0)}, .radius = 0.015};
  const Part<double> bracket{.outline = rectangle(0.02, 0.10, 0.10, 0.14)};
  SeatSpace::Config config{
      .limits = {
          {.name = "bar to bracket", .rule = Clearance<double>{bar, bracket}, .keep = 0.025}}};
  const SeatSpace space(five, config);
  REQUIRE(space.is_valid());
  const auto home = five.inverse(V(0.066, 0.300));
  REQUIRE(home);
  const auto down = space.check_line(*home, V(0.066, 0.130));
  CHECK_FALSE(down.ok());
  CHECK(why(space, down.check) == "bar to bracket");
  // it stops within a step of the gap it was told to leave
  const double left = space.margin(0, down.pose);
  CHECK(left >= 0);
  CHECK(left < 0.002);
  // the exact gap, whatever check() needed
  const SeatSpace touching(five,
                           {.limits = {{.name = "bar", .rule = Clearance<double>{bar, bracket}}}});
  CHECK(touching.margin(0, *home) == doctest::Approx(space.margin(0, *home) + 0.025));
}

TEST_CASE("keep: how far inside to stay, whatever the limit") {
  const auto five = stem();
  const Part<double> pin{.body = Body::Tool, .outline = {V(0, 0)}, .radius = 0.01};
  const Part<double> post{.outline = {V(0.2, 0.3)}};
  // each with something kept, and the same with nothing
  std::vector<SeatSpace::Limit> limits{
      {.name = "range", .rule = JointRange<double>{.range = {deg(0), deg(60)}}, .keep = deg(5)},
      {.name = "joints",
       .rule = JointRegion<double>{rectangle(deg(0), deg(120), deg(60), deg(180))},
       .keep = deg(5)},
      {.name = "box",
       .rule = PointRegion<double>{.outline = rectangle(0, 0.2, 0.2, 0.5)},
       .keep = 0.02},
      {.name = "zone",
       .rule = PointRegion<double>{.outline = rectangle(0.05, 0.3, 0.1, 0.4), .keep_out = true},
       .keep = 0.02},
      {.name = "side", .rule = PointSide<double>{}, .keep = 0.1},
      {.name = "post", .rule = Clearance<double>{pin, post}, .keep = 0.05},
      {.name = "sines", .rule = Conditioning<double>{.holding = 0.6}, .keep = 0.1},
      {.name = "torque", .rule = HoldingTorque<double>{V(0, 900), V(300, 300)}, .keep = 50},
      {.name = "own",
       .rule = SeatSpace::Custom([](const Five::Pose &p) { return p.tool.x(); }),
       .keep = 0.02}};
  for (const auto &limit : limits) {
    CAPTURE(limit.name);
    auto none = limit;
    none.keep = 0;
    const SeatSpace kept(five, {.limits = {limit}}), plain(five, {.limits = {none}});
    REQUIRE(kept.is_valid());
    int inside = 0, only_plain = 0, outside = 0;
    for (double x = -0.1; x < 0.3; x += 0.0071) {
      for (double y = 0.15; y < 0.55; y += 0.0071) {
        const auto pose = five.inverse(V(x, y));
        if (!pose)
          continue;
        const double margin = plain.margin(0, *pose);
        CHECK(kept.margin(0, *pose) == doctest::Approx(margin - limit.keep));
        CHECK(plain.check(*pose).ok() == (margin >= 0));
        CHECK(kept.check(*pose).ok() == (margin >= limit.keep));
        (margin >= limit.keep ? inside : margin >= 0 ? only_plain : outside)++;
      }
    }
    CHECK(inside > 20);
    CHECK(only_plain > 5);
    // (few of these poses have the pin in the post, which is small, or a knee on the wrong side)
    CHECK((outside > 20 || limit.name == "post" || limit.name == "side"));
    CHECK((outside > 0 || limit.name == "side"));
  }
}

TEST_CASE("conditioning and holding torque keep off the singular poses") {
  const auto five = stem();
  const V weight(0, 9.81 * 100);
  const V drives(330, 330); // what each pair of drives holds, N m
  const SeatSpace space(
      five, {.limits = {{.name = "too near singular",
                         .rule = Conditioning<double>{.holding = 0.3, .moving = 0.2}},
                        {.name = "too heavy here",
                         .rule = HoldingTorque<double>{.force = weight, .max = drives}}}});
  REQUIRE(space.is_valid());
  int singular = 0, heavy = 0, fine = 0;
  for (double x = -0.4; x <= 0.55; x += 0.011) {
    for (double y = 0.1; y <= 0.58; y += 0.011) {
      const auto pose = five.inverse(V(x, y));
      if (!pose)
        continue;
      const auto s = five.singularity(*pose);
      const auto tau = five.joint_torques(*pose, weight);
      REQUIRE(tau);
      const bool good = s.parallel >= 0.3 && s.serial_a >= 0.2 && s.serial_b >= 0.2;
      const bool held = std::abs(tau->x()) <= drives.x() && std::abs(tau->y()) <= drives.y();
      const auto check = space.check(*pose);
      CHECK(check.ok() == (good && held));
      if (!good)
        CHECK(why(space, check) == "too near singular");
      singular += !good;
      heavy += good && !held;
      fine += good && held;
      CHECK(space.margin(1, *pose) == doctest::Approx(std::min(drives.x() - std::abs(tau->x()),
                                                               drives.y() - std::abs(tau->y()))));
    }
  }
  CHECK(singular > 50);
  CHECK(heavy > 50);
  CHECK(fine > 50);
}

TEST_CASE("a limit of your own: the base's middle leg over centre") {
  // its firmware's rules: the axle no more than 5 mm above the lower knee, and the
  // wheel's lowest point no higher than the base's underside
  const auto golden = golden_five_bar::base_middle();
  const Five leg(golden.config);
  const Part<double> wheel{.body = Body::Tool, .outline = {V(0, 0)}, .radius = 0.12075};
  SeatSpace::Config config;
  config.limits.push_back(
      {.name = "over centre", .rule = SeatSpace::Custom([](const Five::Pose &p) {
                                return std::min(p.knee_a.y(), p.knee_b.y()) + 0.005 - p.tool.y();
                              })});
  config.limits.push_back(
      {.name = "wheel to curb",
       .rule = Clearance<double>{wheel, {.outline = {V(0.15, -0.1), V(0.15, 0.03)}}}});
  const SeatSpace space(leg, config);
  REQUIRE(space.is_valid());
  const auto cad = leg.inverse(golden.poses[0].tool);
  REQUIRE(cad);
  CHECK(space.check(*cad).ok());
  const auto back = space.check_line(*cad, V(-0.2, 0.1188));
  CHECK(why(space, back.check) == "over centre");
  CHECK(back.pose.tool.y() <= std::min(back.pose.knee_a.y(), back.pose.knee_b.y()) + 0.005);
  const auto forward = space.check_line(*cad, V(0.15, 0.1188));
  CHECK(why(space, forward.check) == "wheel to curb");
  CHECK(space.margin(1, forward.pose) >= 0);
  // one that cannot tell refuses
  config.limits[0].rule = SeatSpace::Custom([](const Five::Pose &) { return kNan; });
  const SeatSpace broken(leg, config);
  CHECK_FALSE(broken.check(*cad).ok());
  CHECK_FALSE(broken.check_move(*cad, *cad).ok());
}

TEST_CASE("the joint error: a pose has to be allowed with the calibration out") {
  const auto five = stem();
  auto config = stem_config();
  config.joint_error = V(deg(1.5), deg(1.5));
  const SeatSpace exact(five, stem_config()), careful(five, config);
  REQUIRE(careful.is_valid());
  int lost = 0, kept = 0;
  for (double x = -0.05; x <= 0.3; x += 0.004) {
    for (double y = 0.22; y <= 0.58; y += 0.004) {
      const auto pose = five.inverse(V(x, y));
      if (!pose)
        continue;
      bool all = true, closes = true;
      std::vector<double> worst(config.limits.size(), kInfinity);
      for (const double a : {-1.5, 0.0, 1.5}) {
        for (const double b : {-1.5, 0.0, 1.5}) {
          const auto off = five.forward(pose->q + V(deg(a), deg(b)));
          closes = closes && off;
          all = all && off && exact.check(*off).ok();
          for (size_t i = 0; off && i < worst.size(); i++)
            worst[i] = std::min(worst[i], exact.margin(i, *off));
        }
      }
      const auto check = careful.check(*pose);
      CHECK(check.ok() == all);
      kept += all;
      lost += exact.check(*pose).ok() && !all;
      size_t first = worst.size();
      for (size_t i = worst.size(); i-- > 0;) {
        CHECK(careful.margin(i, *pose) == doctest::Approx(worst[i]));
        if (worst[i] < 0)
          first = i;
      }
      // the first limit any of them is outside, by the most any of them is
      if (first < worst.size()) {
        CHECK(check.reason == SeatReason::Limit);
        CHECK(check.limit == first);
        CHECK(check.margin == doctest::Approx(worst[first]));
      } else if (!closes) {
        CHECK(check.reason == SeatReason::NoPose);
      }
    }
  }
  CHECK(kept > 1000);
  CHECK(lost > 100);
  // where an error would leave the links unable to close, it is refused too
  const SeatSpace bare(five, {.joint_error = V(deg(1.5), 0)});
  const auto edge = SeatSpace(five, {}).check_line(*five.inverse(V(0.066, 0.4)), V(0.066, 0.6));
  CHECK(edge.pose.tool.y() > 0.57);
  CHECK(bare.check(edge.pose).reason == SeatReason::NoPose);
  CHECK(bare.check(edge.pose).margin == 0); // no telling how far
  CHECK(why(bare, bare.check(edge.pose)) == "the links cannot get there, or not be followed there");
  // and a machine standing there can still come away
  const auto away = bare.check_line(edge.pose, V(0.066, 0.4));
  CHECK(away.ok());
  CHECK_FALSE(away.inside);
  CHECK(bare.check(away.pose).ok());
}

// --- a four-bar --------------------------------------------------------------

TEST_CASE("four-bar: its travel, its parts, and which of two crank angles is meant") {
  const auto golden = golden_four_bar::corner();
  const Four corner(golden.config);
  const CornerSpace plain(corner, {});
  REQUIRE(plain.is_valid());
  const auto cad = corner.forward(golden.poses[0].q);
  REQUIRE(cad);
  CHECK(plain.check(*cad).ok());
  // past its travel, which the configuration holds
  const auto past = corner.forward(golden.config.travel->min - deg(1));
  REQUIRE(past);
  CHECK(plain.check(*past).reason == CornerReason::Stops);
  CHECK(plain.check(*past).margin == doctest::Approx(-deg(1)));
  const auto end = plain.check_move(*cad, *past);
  CHECK_FALSE(end.ok());
  CHECK(std::abs(end.pose.q - golden.config.travel->min) < deg(0.26));
  // and back from there
  CHECK(plain.check_move(*past, *cad).ok());
  // from one end to the other is more than half a turn: through the travel, not
  // the shorter way round
  const auto top = corner.forward(golden.config.travel->min),
             bottom = corner.forward(golden.config.travel->max);
  REQUIRE(top);
  REQUIRE(bottom);
  REQUIRE(golden.config.travel->max - golden.config.travel->min > std::numbers::pi);
  CHECK(plain.check_move(*top, *bottom).ok());
  CHECK(plain.check_move(*bottom, *top).ok());

  // the wheel's fore-aft position has two crank angles; a wall leaves one
  const V fore(1, 0);
  const double x = -0.47;
  REQUIRE(corner.inverse_all(fore, x).size() == 2);
  CHECK_FALSE(corner.inverse(fore, x));
  CHECK_FALSE(plain.inverse(fore, x));
  const CornerSpace floor(
      corner, {.limits = {{.name = "ground",
                           .rule = Clearance<double>{
                               {.body = Body::Tool, .outline = {V(0, 0)}, .radius = 0.108},
                               {.outline = {V(-1, -0.02), V(0, -0.02)}}}}}});
  REQUIRE(floor.is_valid());
  const auto meant = floor.inverse(fore, x);
  REQUIRE(meant);
  CHECK(meant->tool.y() > 0.088);

  // the crank's torque under a load; a four-bar has no second joint, whatever is
  // written there
  const V load(0, 400);
  for (const double unused : {0.0, 1e12, kNan}) {
    const CornerSpace held(
        corner, {.limits = {{.name = "torque",
                             .rule = HoldingTorque<double>{.force = load, .max = V(20, unused)}}}});
    REQUIRE(held.is_valid());
    int heavy = 0;
    for (double q = golden.config.travel->min; q < golden.config.travel->max; q += 0.03) {
      const auto pose = corner.forward(q);
      REQUIRE(pose);
      const auto torque = corner.joint_torque(*pose, load);
      REQUIRE(torque);
      CHECK(held.check(*pose).ok() == (std::abs(*torque) <= 20));
      heavy += std::abs(*torque) > 20;
    }
    CHECK(heavy > 5);
  }

  // conditioning, off the four-bar's own measures
  const CornerSpace strict(corner, {.limits = {{.name = "transmission",
                                                .rule = Conditioning<double>{.holding = 0.64}}}});
  for (double q = golden.config.travel->min; q < golden.config.travel->max; q += 0.03) {
    const auto pose = corner.forward(q);
    REQUIRE(pose);
    CHECK(strict.check(*pose).ok() == (corner.singularity(*pose).transmission >= 0.64));
  }
}

// --- refusing ----------------------------------------------------------------

TEST_CASE("limits that make no sense: the workspace refuses everything") {
  const auto five = stem();
  const auto home = five.inverse(V(0.066, 0.2085));
  REQUIRE(home);
  const auto refuses = [&](const SeatSpace::Config &config) {
    const SeatSpace space(five, config);
    CHECK_FALSE(space.is_valid());
    CHECK(space.check(*home).reason == SeatReason::Invalid);
    CHECK_FALSE(space.check_move(*home, *home).ok());
    CHECK_FALSE(space.check_line(*home, home->tool).ok());
    CHECK_FALSE(space.inverse(home->tool));
    CHECK(std::isnan(space.margin(0, *home)));
    CHECK(why(space, space.check(*home)) == "the workspace is not valid");
    return space.problem();
  };
  const auto rule = [&](SeatSpace::Rule r) {
    CHECK(refuses({.limits = {{.name = "?", .rule = std::move(r)}}}) == "?");
  };
  // (with a radius: a point against a bar would not be usable whatever else is wrong)
  const Part<double> pin{.body = Body::ProximalA, .outline = {V(0.3, 0)}, .radius = 0.01};
  // one that limits nothing is one that was not set, or not in rad
  rule({});
  rule(JointRange<double>{});
  rule(JointRange<double>{.joint = 1});
  rule(JointRange<double>{.range = {100, 175}});
  rule(JointRegion<double>{rectangle(-60, 60, 30, 120)});
  rule(JointRegion<double>{rectangle(-0.5, 60, 0.5, 120)});
  rule(JointRegion<double>{rectangle(60, -0.5, 120, 0.5)});
  // out of order: half of what it is drawn round is outside it
  rule(PointRegion<double>{.outline = {V(0, 0), V(2, 0), V(0, 1), V(1, 1)}, .keep_out = true});
  rule(JointRange<double>{.joint = 2, .range = {0, 1}});
  rule(JointRange<double>{.range = {1, 0}});
  rule(JointRegion<double>{});
  rule(JointRegion<double>{{V(0, 0), V(1, 1)}});
  rule(PointRegion<double>{.outline = {V(0, 0), V(1, 1), V(2, 2)}}); // no area
  rule(PointRegion<double>{.outline = {V(0, 0), V(1, 0), V(0, kNan)}});
  rule(PointRegion<double>{.point = Point::CrankPin,
                           .outline = rectangle(-1, -1, 1, 1)}); // a four-bar's
  rule(PointSide<double>{.start = Point::PivotA, .end = Point::PivotA});
  rule(PointSide<double>{.point = Point::CrankPin});
  rule(PointSide<double>{.point = Point::KneeA}); // one of the line's
  // all on one link, so on one side whatever the pose
  rule(PointSide<double>{.start = Point::KneeA, .end = Point::Joint, .point = Point::Tool});
  rule(PointSide<double>{.start = Point::Tool, .end = Point::KneeA, .point = Point::Joint});
  rule(Clearance<double>{pin, pin}); // on one body
  rule(Clearance<double>{pin, {}});
  rule(Clearance<double>{pin, {.outline = rectangle(0, 0, 1, 1), .radius = -1}});
  rule(Clearance<double>{pin, {.outline = rectangle(0, 0, 1, 1), .radius = 1000}});
  rule(Clearance<double>{pin, {.body = Body::Rocker, .outline = {V(0, 0)}}});
  rule(Conditioning<double>{});
  rule(Conditioning<double>{.holding = 1});
  rule(HoldingTorque<double>{.force = V(0, 1)});
  rule(HoldingTorque<double>{.max = V(1, 1)});
  rule(SeatSpace::Custom{});
  CHECK(refuses({.joint_error = V(-0.1, 0)}) == "joint_error");
  CHECK(refuses({.joint_error = V(0, kNan)}) == "joint_error");
  CHECK(refuses({.joint_error = V(5, 0)}) == "joint_error"); // degrees
  CHECK(refuses({.center = V(0, kInfinity)}) == "center");
  CHECK(refuses({.max_step = 0}) == "max_step");
  CHECK(refuses({.max_step = kNan}) == "max_step");
  CHECK(refuses({.max_step = 0.25}) == "max_step"); // degrees
  auto config = SeatSpace::Config{.limits = pin_limits()};
  // (less than 0 would loosen it, and further than anything is may as well be the wrong unit)
  for (const double keep : {kNan, kInfinity, -0.001, 1000.0, 1e30}) {
    config.limits[1].keep = keep;
    CHECK(refuses(config) == pin_limits()[1].name);
  }
  // but as much as could be meant is fine, and torques and angles are in units of their own
  config.limits[1].keep = 50 * 1.12;
  CHECK(SeatSpace(five, config).is_valid());
  CHECK(SeatSpace(five, {.joint_error = V(3.1, 3.1)}).is_valid());
  CHECK(SeatSpace(five, {.limits = {{.name = "Nmm",
                                     .rule = HoldingTorque<double>{V(0, 1), V(1e6, 1e6)},
                                     .keep = 1e5}}})
            .is_valid());
  config.limits[1].keep = -0.001;
  config.limits[1].name.clear();
  CHECK_FALSE(refuses(config).empty());
  config.limits.assign(SeatSpace::kMaxLimits + 1, pin_limits()[0]);
  CHECK(refuses(config) == "too many limits");
  config.limits.pop_back();
  CHECK(SeatSpace(five, config).is_valid());
  CHECK(SeatSpace(five, config).problem().empty());
  // a linkage that is no linkage
  const SeatSpace none(Five(Five::Config{}), {});
  CHECK_FALSE(none.is_valid());
  CHECK(none.problem() == "the linkage");
  CHECK_FALSE(none.check(*home).ok());
  // a joint region needs two joints
  const CornerSpace corner(
      Four(golden_four_bar::corner().config),
      {.limits = {{.name = "?", .rule = JointRegion<double>{stem_range::joint_outline()}}}});
  CHECK_FALSE(corner.is_valid());
}

TEST_CASE_TEMPLATE("a way to turn that cannot be told is not one of none", T, float, double) {
  // angles so large that what is between them is not a number, or rounds to nothing
  const FourBar<T> four({.pivot_b = espp::Vector2d<T>(T(0.3), 0),
                         .crank = T(0.1),
                         .coupler = T(0.28),
                         .rocker = T(0.16),
                         .closure = Side::Left,
                         .tool = espp::Vector2d<T>(T(0.05), T(0.08))});
  const auto five = FiveBar<T>(stem().config().template cast<T>());
  const Workspace<FourBar<T>> legs(four, {});
  const Workspace<FiveBar<T>> seat(five, {});
  const T most = std::numeric_limits<T>::max();
  int asked = 0, same = 0;
  for (const T large : {most, most / 2, T(1e9), T(1e17), T(1e30)}) {
    for (int i = 0; i < 400; i++) {
      const T q = large * (1 - T(i) / 1000), away = i % 2 == 0 ? -q : q + 100;
      const auto from = four.forward(q), to = four.forward(away);
      if (from && to && legs.check(*from).ok()) {
        const auto move = legs.check_move(*from, *to);
        // (it is where it is, or it was shown that it gets there)
        CHECK((!move.ok() || move.pose.tool.distance(to->tool) < T(0.02)));
        asked++;
        same += move.ok();
      }
      const auto here = five.forward(espp::Vector2d<T>(q, q)),
                 there = five.forward(espp::Vector2d<T>(away, q));
      if (here && there && seat.check(*here).ok()) {
        const auto move = seat.check_move(*here, *there);
        CHECK((!move.ok() || move.pose.tool.distance(there->tool) < T(0.02)));
        asked++;
      }
    }
  }
  CHECK(asked > 200);
  CHECK(same < asked);
  // nor is a line from there, along which the joints would seem not to turn at all
  int lines = 0;
  const auto near = five.inverse(espp::Vector2d<T>(T(0.066), T(0.3)));
  REQUIRE(near);
  for (const T large : {T(1e8), T(1e17), T(1e30)}) {
    for (int i = 0; i < 300; i++) {
      const auto here = five.forward(espp::Vector2d<T>(large * (1 - T(i) / 1000), large));
      if (!here || (sizeof(T) == 8 && large < T(1e10)))
        continue;
      CHECK_FALSE(seat.check_line(*here, near->tool).ok());
      CHECK_FALSE(seat.check_move(*near, *here).ok()); // (which way there is not told either)
      lines++;
    }
  }
  CHECK(lines > 30);
  // while a few turns, and a few hundred in double, are ordinary; a step is what decides
  const T turns = 2 * std::numbers::pi_v<T>;
  for (const T round : {T(0), turns, 10 * turns, 100 * turns}) {
    auto from = five.forward(near->q + espp::Vector2d<T>(round, -round));
    REQUIRE(from);
    const auto down = seat.check_line(*from, espp::Vector2d<T>(T(0.066), T(0.25)));
    CHECK(down.ok());
    CHECK(seat.check_move(*from, *near).ok());
  }
  const T most_q = T(0.0043633231) / (2 * std::numeric_limits<T>::epsilon());
  for (const T times : {T(0.5), T(2)}) {
    const auto from = five.forward(espp::Vector2d<T>(most_q * times, 0)),
               on = five.forward(espp::Vector2d<T>(most_q * times + T(0.25), 0));
    const auto there = four.forward(most_q * times);
    if (from && on) {
      CHECK((seat.check_move(*from, *on).check.reason == espp::linkage::Reason::NoPose) ==
            (times > 1));
    }
    if (there) {
      CHECK(legs.check_move(*there, *there).ok() == (times < 1));
    }
  }
  // and a pose is in the place where it is
  const auto pose = five.inverse(espp::Vector2d<T>(T(0.066), T(0.3)));
  REQUIRE(pose);
  CHECK(seat.check_move(*pose, *pose).ok());
}

TEST_CASE("poses and targets that are not finite are refused") {
  const auto five = stem();
  const SeatSpace space(five, stem_config());
  const auto home = five.inverse(V(0.120, 0.290));
  REQUIRE(home);
  auto bad = *home;
  bad.tool = V(kNan, 0.29);
  CHECK_FALSE(space.check(bad).ok());
  bad = *home;
  bad.q = V(kNan, home->q.y());
  CHECK_FALSE(space.check(bad).ok());
  CHECK_FALSE(space.check_move(bad, *home).ok());
  auto stops = five.config();
  stops.knee_a = AngleRange<double>{0, 3};
  const SeatSpace knees(Five(stops), {});
  CHECK(knees.check(*home).ok());
  auto lost = *home;
  lost.knee_angle_a = kNan;
  CHECK_FALSE(knees.check(lost).ok());
  // with no limit to catch it, on its own
  const SeatSpace bare(five, {});
  for (auto lost_at :
       {&Five::Pose::q, &Five::Pose::tool, &Five::Pose::knee_a, &Five::Pose::joint}) {
    bad = *home;
    bad.*lost_at = V(kNan, 0.1);
    CHECK_FALSE(bare.check(bad).ok());
    CHECK_FALSE(bare.check_move(bad, *home).ok());
    CHECK_FALSE(bare.check_line(bad, home->tool).ok());
    CHECK_FALSE(bare.check_move(*home, bad).ok());
  }
  CHECK_FALSE(space.check_move(*home, bad).ok());
  for (const double v : {kNan, kInfinity}) {
    CHECK_FALSE(space.check_line(*home, V(v, 0.29)).ok());
    CHECK_FALSE(space.check_line(*home, V(0.1, v)).ok());
    CHECK_FALSE(space.inverse(V(v, 0.29)));
  }
  CHECK_FALSE(space.check_line(*home, V(1e300, 0)).ok());
  CHECK_FALSE(space.check_line(*home, V(1e160, 1e160)).ok()); // its length overflows
  // a zone to keep out of, and parts to keep apart, are not cleared by a NaN either
  const Part<double> pin{.body = Body::Tool, .outline = {V(0, 0)}};
  const SeatSpace zones(
      five,
      {.limits = {
           {.name = "zone",
            .rule = PointRegion<double>{.outline = rectangle(-1, -1, 0, 0), .keep_out = true}},
           {.name = "parts",
            .rule = Clearance<double>{pin, {.outline = {V(-1, -1)}, .radius = 0.01}}}}});
  REQUIRE(zones.is_valid());
  for (const auto &v : {V(kNan, 0.29), V(0.1, kNan), V(kInfinity, 0.29), V(0.1, -kInfinity)}) {
    bad = *home;
    bad.tool = v;
    CHECK_FALSE(zones.check(bad).ok());
    CHECK_FALSE(zones.check_move(bad, bad).ok());
    CHECK_FALSE(zones.check_move(*home, bad).ok());
    CHECK(std::isnan(zones.margin(0, bad)));
    CHECK(std::isnan(zones.margin(1, bad)));
  }
  CHECK(gap_of(pin, {.origin = V(kNan, 0)}, pin, placed(0, 0), 0.01) == -kInfinity);
  CHECK_FALSE(space.check_line(*home, V(5, 5)).ok());
  // a part with no shape has no gap, either way round
  CHECK(gap_of(pin, placed(0, 0), {}, placed(1, 0)) == -kInfinity);
  CHECK(gap_of({}, placed(0, 0), pin, placed(1, 0)) == -kInfinity);
}

TEST_CASE("a pose exactly on a limit is inside, in double and in float") {
  const auto five = stem();
  const FiveBar<float> small(five.config().cast<float>());
  using Small = Workspace<FiveBar<float>>;
  for (double y = 0.2; y < 0.5; y += 0.0137) {
    const auto pose = five.inverse(V(0.1, y));
    REQUIRE(pose);
    // stops and walls put exactly where it stands
    const SeatSpace::Config config{
        .limits = {
            {.name = "a", .rule = JointRange<double>{0, {pose->q.x() - 1, pose->q.x()}}},
            {.name = "b", .rule = JointRange<double>{1, {pose->q.y(), pose->q.y() + 1}}},
            {.name = "wall", .rule = PointRegion<double>{.outline = rectangle(-1, -1, 0.1, y)}}}};
    CAPTURE(y);
    CHECK(SeatSpace(five, config).check(*pose).ok());
    const Small space(small, config.cast<FiveBar<float>>());
    REQUIRE(space.is_valid());
    const auto again = small.inverse(espp::Vector2d<float>(0.1f, static_cast<float>(y)));
    REQUIRE(again);
    // its angles come out of acos and atan2, so allow what they round by
    for (size_t i = 0; i < config.limits.size(); i++)
      CHECK(space.margin(i, *again) > -2e-6f);
  }
}

TEST_CASE("float gives double's answers, but for poses on the line") {
  const auto five = stem();
  auto config = stem_config();
  const Part<double> bar{.body = Body::DistalA, .outline = {V(0, 0), V(0.270, 0)}, .radius = 0.015};
  config.limits.push_back(
      {.name = "bar",
       .rule = Clearance<double>{bar, {.outline = rectangle(0.05, 0.1, 0.1, 0.16)}},
       .keep = 0.02});
  config.limits.push_back({.name = "conditioning", .rule = Conditioning<double>{0.3, 0.2}});
  config.limits.push_back(
      {.name = "torque", .rule = HoldingTorque<double>{.force = V(0, 900), .max = V(300, 300)}});
  config.joint_error = V(deg(0.5), deg(0.5));
  const SeatSpace space(five, config);
  const FiveBar<float> small(five.config().cast<float>());
  const Workspace<FiveBar<float>> small_space(small, config.cast<FiveBar<float>>());
  REQUIRE(space.is_valid());
  REQUIRE(small_space.is_valid());
  int inside = 0;
  for (double x = -0.1; x <= 0.35; x += 0.0071) {
    for (double y = 0.15; y <= 0.58; y += 0.0071) {
      const auto pose = five.inverse(V(x, y));
      const auto again =
          small.inverse(espp::Vector2d<float>(static_cast<float>(x), static_cast<float>(y)));
      if (!pose || !again)
        continue;
      bool close = false;
      for (size_t i = 0; i < config.limits.size(); i++)
        close = close || std::abs(space.margin(i, *pose)) < (i == 6 ? 0.05 : 1e-4);
      if (close)
        continue;
      CAPTURE(x);
      CAPTURE(y);
      CHECK(space.check(*pose).ok() == small_space.check(*again).ok());
      inside += space.check(*pose).ok();
    }
  }
  CHECK(inside > 200);
  // a function does not convert: until it is set again, everything is refused
  config.limits.push_back(
      {.name = "own", .rule = SeatSpace::Custom([](const Five::Pose &) { return 1.0; })});
  auto converted = config.cast<FiveBar<float>>();
  CHECK_FALSE(Workspace<FiveBar<float>>(small, converted).is_valid());
  converted.limits.back().rule =
      Workspace<FiveBar<float>>::Custom([](const FiveBar<float>::Pose &) { return 1.0f; });
  CHECK(Workspace<FiveBar<float>>(small, converted).is_valid());
}

TEST_CASE("random moves: every pose of one that is allowed is in the workspace") {
  const auto five = stem();
  const SeatSpace space(five, stem_config());
  std::mt19937 rng(3);
  // every other pair low down, either side of the bump over the mid-wheel motors
  std::uniform_real_distribution<double> x(-0.041, 0.291), y(0.232, 0.571), low(0.232, 0.255);
  int allowed = 0, refused = 0;
  while (allowed + refused < 200) {
    const bool bottom = (allowed + refused) % 2 != 0;
    const auto somewhere = [&] { return V(x(rng), bottom ? low(rng) : y(rng)); };
    const auto from = space.inverse(somewhere()), to = space.inverse(somewhere());
    if (!from || !to)
      continue;
    const auto line = space.check_line(*from, to->tool), joints = space.check_move(*from, *to);
    (line.ok() ? allowed : refused)++;
    // much finer than the moves were checked, so allow what lies between two of
    // their poses: half a step of the tool
    const double between = 0.0015, turned = deg(0.13); // of the joints, for their limit
    const auto inside = [&](const std::optional<Five::Pose> &pose) {
      REQUIRE(pose);
      for (size_t limit = 0; limit < space.config().limits.size(); limit++) {
        CAPTURE(limit);
        CHECK(space.margin(limit, *pose) > (limit == 2 ? -turned : -between));
      }
    };
    for (int i = 0; i <= 300; i++) {
      const double s = i / 300.0;
      if (s <= line.fraction)
        inside(five.inverse(from->tool + (to->tool - from->tool) * s));
      if (s <= joints.fraction)
        inside(five.forward(from->q + (to->q - from->q) * s));
    }
  }
  CHECK(allowed > 60);
  CHECK(refused > 8);
}

TEST_CASE("asking a workspace allocates nothing") {
  const auto five = stem();
  auto config = stem_config();
  const Part<double> bar{.body = Body::DistalA, .outline = {V(0, 0), V(0.270, 0)}, .radius = 0.015};
  config.limits.push_back(
      {.name = "a clearance whose name does not fit in a short string",
       .rule = Clearance<double>{bar, {.outline = rectangle(-0.3, 0, -0.2, 0.1)}}});
  config.joint_error = V(deg(0.2), deg(0.2));
  const SeatSpace space(five, config);
  const auto home = space.inverse(V(0.120, 0.290));
  REQUIRE(home);
  const size_t before = g_allocations;
  const auto check = space.check(*home);
  const auto line = space.check_line(*home, V(0.1, 0.5));
  const auto move = space.check_move(*home, line.pose);
  const double margin = space.margin(4, *home);
  const auto name = space.describe(check);
  const size_t after = g_allocations;
  CHECK(after == before);
  CHECK(check.ok());
  CHECK(line.ok());
  CHECK(move.ok());
  CHECK(margin > 0);
  CHECK(!name.empty());
}

// --- what a review of it found -------------------------------------------------

TEST_CASE("a pose that is not this linkage's is refused") {
  const auto five = stem();
  // whatever the limits: these two are on their right side in a pose of all zeros
  const SeatSpace space(five, {.limits = pin_limits()});
  const auto home = five.inverse(V(0.066, 0.2085));
  REQUIRE(home);
  CHECK(space.check(*home).ok());
  const auto refused = [&](const Five::Pose &pose) {
    CHECK(space.check(pose).reason == SeatReason::NoPose);
    CHECK(std::isnan(space.margin(0, pose)));
    CHECK(space.check_move(pose, *home).check.reason == SeatReason::NoPose);
    CHECK(space.check_move(*home, pose).check.reason == SeatReason::NoPose);
    CHECK(space.check_line(pose, home->tool).check.reason == SeatReason::NoPose);
  };
  refused({});
  // a longer arm's
  auto other = five.config();
  other.distal_a += 0.01;
  const auto longer = Five(other).inverse(V(0.066, 0.2085));
  REQUIRE(longer);
  refused(*longer);
  // each point out of its place
  for (V Five::Pose::*point :
       {&Five::Pose::knee_a, &Five::Pose::knee_b, &Five::Pose::joint, &Five::Pose::tool}) {
    auto pose = *home;
    pose.*point += V(0.01, 0.01);
    refused(pose);
  }
  // one in float is close enough
  const auto rounded =
      FiveBar<float>(five.config().cast<float>()).inverse(espp::Vector2d<float>(0.066f, 0.2085f));
  REQUIRE(rounded);
  const auto wide = [](const espp::Vector2d<float> &v) { return V(v.x(), v.y()); };
  auto pose = *home;
  pose.q = wide(rounded->q);
  pose.knee_a = wide(rounded->knee_a);
  pose.knee_b = wide(rounded->knee_b);
  pose.joint = wide(rounded->joint);
  pose.tool = wide(rounded->tool);
  CHECK(space.check(pose).ok());
  CHECK(space.check_move(pose, pose).ok());
  // angles that are not the points': the move would start or end somewhere else
  pose = *home;
  pose.q += V(deg(5), 0);
  CHECK(space.check_move(pose, *home).check.reason == SeatReason::NoPose);
  CHECK(space.check_move(*home, pose).check.reason == SeatReason::NoPose);
  // however little: less than a step of the move
  for (const double off : {deg(0.4), -deg(0.4)}) {
    pose.q = home->q + V(off, off);
    const auto there = five.forward(pose.q);
    REQUIRE(there);
    REQUIRE(there->tool.distance(home->tool) > 0.0015);
    refused(pose);
  }
  // nor may its knee's angle be made up, where that has a stop
  auto stopped = five.config();
  stopped.knee_a = AngleRange<double>{home->knee_angle_a - 1, home->knee_angle_a + 1};
  const SeatSpace knees(Five(stopped), {});
  CHECK(knees.check(*home).ok());
  pose = *home;
  pose.knee_angle_a += 0.3;
  CHECK(knees.check(pose).reason == SeatReason::NoPose);
  // the same tool in an assembly the machine is not built in
  int others = 0;
  for (double x = -0.2; x < 0.35; x += 0.05) {
    for (const auto &solution : five.inverse_all(V(x, 0.3))) {
      CHECK(five.matches(solution.pose) == solution.configured);
      CHECK(space.check(solution.pose).reason ==
            (solution.configured ? space.check(*five.forward(solution.pose.q)).reason
                                 : SeatReason::NoPose));
      others += !solution.configured;
    }
  }
  CHECK(others > 10);
  // a whole turn on is the same angle
  pose.q = home->q + V(0, 2 * std::numbers::pi);
  CHECK(space.check_move(*home, pose).ok());

  const Four corner(golden_four_bar::corner().config);
  const CornerSpace leg(corner, {});
  const auto cad = corner.forward(golden_four_bar::corner().poses[0].q);
  REQUIRE(cad);
  CHECK(leg.check(*cad).ok());
  CHECK(leg.check({}).reason == CornerReason::NoPose);
  for (V Four::Pose::*point : {&Four::Pose::crank_pin, &Four::Pose::joint, &Four::Pose::tool}) {
    auto moved = *cad;
    moved.*point += V(0.01, 0.01);
    CHECK(leg.check(moved).reason == CornerReason::NoPose);
  }
}

TEST_CASE("every body and point of both linkages is where it should be") {
  // a dot fixed to a body, against where the pose's own points put it
  const auto fixed = [](const V &from, const V &to, double along, double across) {
    const V x = (to - from).normalized();
    return from + x * along + V(-x.y(), x.x()) * across;
  };
  const auto same = [](const V &a, const V &b) { return a.distance(b) < 1e-12; };
  const V dot(0.05, 0.02);
  std::mt19937 rng(5);
  const auto five = stem();
  const auto &c = five.config();
  const SeatSpace space(five, {});
  std::uniform_real_distribution<double> x(-0.2, 0.3), y(0.1, 0.55);
  // a point is where its margin says: from the corner of a region it is well inside
  const auto measured = [&](const auto &linkage, const auto &pose, Point point, const V &expected) {
    using Space = Workspace<std::decay_t<decltype(linkage)>>;
    // square to a wall in u, then to one in v
    const Space u(linkage,
                  {.limits = {{.name = "u",
                               .rule = PointRegion<double>{.point = point,
                                                           .outline = rectangle(-2, -9, 9, 9)}}}}),
        v(linkage, {.limits = {{.name = "v",
                                .rule = PointRegion<double>{.point = point,
                                                            .outline = rectangle(-9, -2, 9, 9)}}}});
    REQUIRE(u.is_valid());
    CHECK(u.margin(0, pose) - 2 == doctest::Approx(expected.x()).epsilon(1e-9));
    CHECK(v.margin(0, pose) - 2 == doctest::Approx(expected.y()).epsilon(1e-9));
  };
  // a fixed one, which no region is for, by how far from a line through it another is
  const auto line_from = [&](const auto &linkage, const auto &pose, const PointSide<double> &rule,
                             const V &from, const V &to, const V &other) {
    using Space = Workspace<std::decay_t<decltype(linkage)>>;
    const Space side(linkage, {.limits = {{.name = "side", .rule = rule}}});
    REQUIRE(side.is_valid());
    CHECK(side.margin(0, pose) ==
          doctest::Approx((to - from).cross(other - from) / to.distance(from)).epsilon(1e-9));
  };
  int poses = 0;
  while (poses < 50) {
    const auto pose = five.inverse(V(x(rng), y(rng)));
    if (!pose)
      continue;
    poses++;
    const auto at = [&](Body body) { return space.frame(*pose, body).to_plane(dot); };
    CHECK(same(at(Body::Ground), dot));
    CHECK(same(at(Body::Tool), pose->tool + dot)); // it does not turn
    CHECK(same(at(Body::ProximalA), fixed(c.pivot_a, pose->knee_a, 0.05, 0.02)));
    CHECK(same(at(Body::DistalA), fixed(pose->knee_a, pose->joint, 0.05, 0.02)));
    CHECK(same(at(Body::ProximalB), fixed(c.pivot_b, pose->knee_b, 0.05, 0.02)));
    CHECK(same(at(Body::DistalB), fixed(pose->knee_b, pose->joint, 0.05, 0.02)));
    for (const Body body : {Body::Crank, Body::Coupler, Body::Rocker})
      CHECK(std::isnan(space.frame(*pose, body).origin.x()));
    measured(five, *pose, Point::Tool, pose->tool);
    measured(five, *pose, Point::Joint, pose->joint);
    line_from(five, *pose, {Point::PivotA, Point::KneeB, Point::KneeA}, c.pivot_a, pose->knee_b,
              pose->knee_a);
    line_from(five, *pose, {Point::PivotB, Point::KneeA, Point::KneeB}, c.pivot_b, pose->knee_a,
              pose->knee_b);
    measured(five, *pose, Point::KneeA, pose->knee_a);
    measured(five, *pose, Point::KneeB, pose->knee_b);
  }

  // the corner leg's tool is off its rocker; one on the coupler as well
  auto config = golden_four_bar::corner().config;
  for (const bool on_coupler : {false, true}) {
    if (on_coupler)
      config.tool_link = espp::linkage::Link::Coupler;
    const Four four(config);
    const CornerSpace leg(four, {});
    for (double q = config.travel->min; q < config.travel->max; q += 0.1) {
      const auto pose = four.forward(q);
      REQUIRE(pose);
      CHECK(leg.check(*pose).ok());
      const auto at = [&](Body body) { return leg.frame(*pose, body).to_plane(dot); };
      CHECK(same(at(Body::Ground), dot));
      CHECK(same(at(Body::Tool), pose->tool + dot));
      CHECK(same(at(Body::Crank), fixed(config.pivot_a, pose->crank_pin, 0.05, 0.02)));
      CHECK(same(at(Body::Coupler), fixed(pose->crank_pin, pose->joint, 0.05, 0.02)));
      CHECK(same(at(Body::Rocker), fixed(config.pivot_b, pose->joint, 0.05, 0.02)));
      for (const Body body : {Body::ProximalA, Body::DistalA, Body::ProximalB, Body::DistalB})
        CHECK(std::isnan(leg.frame(*pose, body).along.x()));
      measured(four, *pose, Point::Tool, pose->tool);
      measured(four, *pose, Point::Joint, pose->joint);
      line_from(four, *pose, {Point::PivotA, Point::Joint, Point::CrankPin}, config.pivot_a,
                pose->joint, pose->crank_pin);
      line_from(four, *pose, {Point::PivotB, Point::CrankPin, Point::Joint}, config.pivot_b,
                pose->crank_pin, pose->joint);
      measured(four, *pose, Point::CrankPin, pose->crank_pin);
    }
  }
}

TEST_CASE("a linkage takes only its own bodies and points, and points whose side can change") {
  const auto wants = [](const auto &linkage, auto rule) {
    using Space = Workspace<std::decay_t<decltype(linkage)>>;
    return Space(linkage, {.limits = {{.name = "?", .rule = std::move(rule)}}}).is_valid();
  };
  const auto five = stem();
  auto config = golden_four_bar::corner().config;
  const Four four(config);
  const auto zone = [](Point p) {
    return PointRegion<double>{.point = p, .outline = rectangle(0, 0, 1, 1)};
  };
  const auto parts = [](Body body) {
    return Clearance<double>{
        {.body = body, .outline = {V(0, 0)}, .radius = 0.01},
        {.body = body == Body::Ground ? Body::Tool : Body::Ground, .outline = {V(1, 1)}}};
  };
  for (const Point p : {Point::Tool, Point::Joint}) {
    CHECK(wants(five, zone(p)));
    CHECK(wants(four, zone(p)));
  }
  for (const Point p : {Point::PivotA, Point::PivotB}) { // they stay where they are
    CHECK_FALSE(wants(five, zone(p)));
    CHECK_FALSE(wants(four, zone(p)));
  }
  for (const Point p : {Point::KneeA, Point::KneeB}) {
    CHECK(wants(five, zone(p)));
    CHECK_FALSE(wants(four, zone(p)));
  }
  CHECK(wants(four, zone(Point::CrankPin)));
  CHECK_FALSE(wants(five, zone(Point::CrankPin)));
  for (const Body b : {Body::Ground, Body::Tool}) {
    CHECK(wants(five, parts(b)));
    CHECK(wants(four, parts(b)));
  }
  for (const Body b : {Body::ProximalA, Body::DistalA, Body::ProximalB, Body::DistalB}) {
    CHECK(wants(five, parts(b)));
    CHECK_FALSE(wants(four, parts(b)));
  }
  for (const Body b : {Body::Crank, Body::Coupler, Body::Rocker}) {
    CHECK_FALSE(wants(five, parts(b)));
    CHECK(wants(four, parts(b)));
  }

  // three points of a line that never changes side, or is no line, limit nothing
  const auto side = [](Point start, Point end, Point point) {
    return PointSide<double>{.start = start, .end = end, .point = point};
  };
  CHECK(wants(five, side(Point::Joint, Point::Tool, Point::KneeB)));
  auto bare = five.config();
  bare.tool = V(0, 0);
  CHECK_FALSE(wants(Five(bare), side(Point::Joint, Point::Tool, Point::KneeB)));
  CHECK_FALSE(wants(Five(bare), side(Point::Joint, Point::KneeB, Point::Tool)));
  CHECK(wants(Five(bare), side(Point::PivotA, Point::KneeA, Point::Tool)));
  // the leg's tool is held level by a parallel link: it goes round its joint
  REQUIRE(config.parallel_offset.magnitude() > 0);
  CHECK(wants(four, side(Point::PivotB, Point::Joint, Point::Tool)));
  config.parallel_offset = V(0, 0);
  CHECK_FALSE(wants(Four(config), side(Point::PivotB, Point::Joint, Point::Tool)));
  CHECK(wants(Four(config), side(Point::CrankPin, Point::Joint, Point::Tool)));
  config.tool_link = espp::linkage::Link::Coupler;
  CHECK(wants(Four(config), side(Point::PivotB, Point::Joint, Point::Tool)));
  CHECK_FALSE(wants(Four(config), side(Point::CrankPin, Point::Joint, Point::Tool)));
}

TEST_CASE("cast: every field gets to the microcontroller") {
  // each of these changed on the way would be another limit
  const Part<double> a{.body = Body::DistalA, .outline = {V(1, 2), V(3, 4), V(5, 7)}, .radius = 6},
      b{.body = Body::Tool, .outline = {V(8, 9)}, .radius = 0.5};
  const SeatSpace::Config config{
      .limits = {{.name = "joint", .rule = JointRange<double>{1, {0.25, 0.5}}, .keep = 1},
                 {.name = "joints", .rule = JointRegion<double>{rectangle(1, 2, 3, 4)}, .keep = 2},
                 {.name = "zone",
                  .rule = PointRegion<double>{.point = Point::KneeB,
                                              .outline = rectangle(5, 6, 7, 8),
                                              .keep_out = true},
                  .keep = 3},
                 {.name = "side",
                  .rule = PointSide<double>{Point::PivotB, Point::KneeB, Point::KneeA, Side::Right},
                  .keep = 4},
                 {.name = "parts", .rule = Clearance<double>{a, b}, .keep = 5},
                 {.name = "sines", .rule = Conditioning<double>{0.25, 0.5}, .keep = 6},
                 {.name = "load", .rule = HoldingTorque<double>{V(1, 2), V(3, 4)}, .keep = 7},
                 {.name = "none", .rule = {}, .keep = 8}},
      .joint_error = V(0.25, 0.5),
      .center = V(1, 2),
      .max_step = 0.03125};
  const auto to = config.cast<FiveBar<float>>();
  REQUIRE(to.limits.size() == config.limits.size());
  for (size_t i = 0; i < to.limits.size(); i++) {
    CHECK(to.limits[i].name == config.limits[i].name);
    CHECK(to.limits[i].keep == static_cast<float>(i + 1));
    CHECK(to.limits[i].rule.index() == config.limits[i].rule.index());
  }
  using VF = espp::Vector2d<float>;
  const auto &joint = std::get<JointRange<float>>(to.limits[0].rule);
  CHECK((joint.joint == 1 && joint.range.min == 0.25f && joint.range.max == 0.5f));
  CHECK(std::get<JointRegion<float>>(to.limits[1].rule).outline[2] == VF(3, 4));
  const auto &zone = std::get<PointRegion<float>>(to.limits[2].rule);
  CHECK((zone.point == Point::KneeB && zone.keep_out && zone.outline.size() == 4 &&
         zone.outline[1] == VF(7, 6)));
  const auto &side = std::get<PointSide<float>>(to.limits[3].rule);
  CHECK((side.start == Point::PivotB && side.end == Point::KneeB && side.point == Point::KneeA &&
         side.side == Side::Right));
  const auto &parts = std::get<Clearance<float>>(to.limits[4].rule);
  CHECK((parts.a.body == Body::DistalA && parts.a.outline[2] == VF(5, 7) && parts.a.radius == 6));
  CHECK((parts.b.body == Body::Tool && parts.b.outline[0] == VF(8, 9) && parts.b.radius == 0.5f));
  const auto &sines = std::get<Conditioning<float>>(to.limits[5].rule);
  CHECK((sines.holding == 0.25f && sines.moving == 0.5f));
  const auto &load = std::get<HoldingTorque<float>>(to.limits[6].rule);
  CHECK((load.force == VF(1, 2) && load.max == VF(3, 4)));
  CHECK(to.joint_error == VF(0.25f, 0.5f));
  REQUIRE(to.center);
  CHECK(*to.center == VF(1, 2));
  CHECK(to.max_step == 0.03125f);
}

TEST_CASE("max_step: how far apart the poses of a move are") {
  const auto five = stem();
  const auto from = five.inverse(V(0.066, 0.25)), to = five.inverse(V(0.066, 0.45));
  REQUIRE(from);
  REQUIRE(to);
  double last_a = 0, most = 0;
  int poses = 0;
  const auto watch = SeatSpace::Custom([&](const Five::Pose &pose) {
    if (poses++ > 0)
      most = std::max(most, std::abs(pose.q.x() - last_a));
    last_a = pose.q.x();
    return 1.0;
  });
  int before = 0;
  for (const double step : {2.0, 1.0, 0.25, 0.05}) {
    const SeatSpace space(five,
                          {.limits = {{.name = "watch", .rule = watch}}, .max_step = deg(step)});
    for (const bool line : {false, true}) {
      CAPTURE(step);
      CAPTURE(line);
      poses = 0;
      most = 0;
      CHECK((line ? space.check_line(*from, to->tool) : space.check_move(*from, *to)).ok());
      CHECK(most <= deg(step) + 1e-9);
      CHECK(most > deg(step) / 5); // and not many times finer than asked
    }
    CHECK(poses > before);
    before = poses;
  }
}

TEST_CASE("the joint error of a four-bar") {
  const auto golden = golden_four_bar::corner();
  const Four corner(golden.config);
  const double end = golden.config.travel->max;
  const CornerSpace careful(corner, {.joint_error = deg(2)});
  const auto close = corner.forward(end - deg(1)), clear = corner.forward(end - deg(3));
  REQUIRE(close);
  REQUIRE(clear);
  CHECK(careful.check(*clear).ok());
  CHECK(careful.check(*close).reason == CornerReason::Stops);
  CHECK(careful.check(*close).margin == doctest::Approx(-deg(1)));
  CHECK(why(careful, careful.check(*close)) == "past the linkage's stops");
  const auto stopped = careful.check_move(*clear, *close);
  CHECK_FALSE(stopped.ok());
  CHECK(stopped.pose.q == doctest::Approx(end - deg(2)).epsilon(0.01));
}

TEST_CASE("the joint error: one joint out, with a small thing in the way") {
  // a 4 mm pin where the tool goes when only q_a is 2 degrees off
  const auto five = stem();
  const auto pose = five.inverse(V(0.0978, 0.3589));
  REQUIRE(pose);
  const auto off = five.forward(pose->q + V(deg(2), 0));
  REQUIRE(off);
  const V at = off->tool;
  const SeatSpace space(
      five,
      {.limits = {{.name = "pin",
                   .rule = PointRegion<double>{.outline = rectangle(at.x() - 0.004, at.y() - 0.004,
                                                                    at.x() + 0.004, at.y() + 0.004),
                                               .keep_out = true}}},
       .joint_error = V(deg(2), deg(2))});
  CHECK(why(space, space.check(*pose)) == "pin");
  CHECK(space.check(*pose).margin == doctest::Approx(-0.004));
}

TEST_CASE("the joint error: away from a singular pose, where some of it cannot close") {
  // as the machine comes away, a pose with an error that could not be begins to:
  // nearer in than it was, however far outside the limit
  const auto five = stem();
  const auto limit =
      SeatSpace::Limit{.name = "singular", .rule = Conditioning<double>{.holding = 0.3}};
  const V error(deg(1), deg(1));
  const SeatSpace space(five, {.limits = {limit}, .joint_error = error}), bare(five, {});
  int came_away = 0;
  for (const double x : {-0.1, 0.0, 0.066, 0.15}) {
    const auto home = five.inverse(V(x, 0.35));
    REQUIRE(home);
    REQUIRE(space.check(*home).ok());
    const auto edge = bare.check_line(*home, V(x, 0.8)).pose; // as far as the links go
    CAPTURE(x);
    const SeatSpace closing(five, {.joint_error = error});
    REQUIRE(closing.check(edge).reason == SeatReason::NoPose);
    const auto away = space.check_move(edge, *home);
    // it only turns away from the singular pose, so nothing should stop it
    CHECK(away.ok());
    CHECK_FALSE(away.inside);
    CHECK(space.check(away.pose).ok());
    // but not into it: one that closed may not stop closing
    CHECK_FALSE(space.check_move(*home, edge).ok());
    CHECK(closing.check_move(*home, edge).check.reason == SeatReason::NoPose);
    came_away += away.ok();
    // and one that says nothing of how far outside it is, as it begins to close, is
    // refused: here all that could not close at the start, wherever on the way
    const V way = home->q - edge.q;
    const auto on_the_way = [&](const V &q) { return std::abs(way.cross(q - edge.q)) < 1e-9; };
    const SeatSpace silent(
        five, {.limits = {{.name = "silent", .rule = SeatSpace::Custom([&](const Five::Pose &pose) {
                                               for (const double a : {-1.0, 0.0, 1.0}) {
                                                 for (const double b : {-1.0, 0.0, 1.0}) {
                                                   const V off(deg(a), deg(b));
                                                   if (on_the_way(pose.q - off) &&
                                                       !five.forward(edge.q + off))
                                                     return kNan;
                                                 }
                                               }
                                               return 1.0;
                                             })}},
               .joint_error = error});
    CHECK(silent.check_move(edge, edge).ok());
    CHECK(why(silent, silent.check_move(edge, *home).check) == "silent");
    // nor may one that began to close stop again, on one move away and back
    const auto start = five.inverse(V(0.15, 0.3));
    REQUIRE(start);
    const auto side = bare.check_line(*start, V(0.7, 0.3)).pose;
    REQUIRE(closing.check(side).reason == SeatReason::NoPose);
    const auto across = closing.check_line(edge, side.tool);
    CHECK_FALSE(across.ok());
    CHECK(across.fraction > 0.1);
    CHECK(closing.check(across.pose).ok());
  }
  CHECK(came_away == 4);
}

TEST_CASE("found outside with a joint error: no pose of it goes further out") {
  // one that is far outside is no excuse for the others, the commanded one least of all
  const auto five = stem();
  struct Case {
    double error{};    ///< deg
    V from{}, to{};    ///< joint angles, rad
    V wall{};          ///< a point of the wall
    double facing{};   ///< the way into it, rad
    double fraction{}; ///< about how far it may go
  };
  for (const auto &c : {Case{1, V(-1.1784321, 0.0484214665), V(-0.99865249, 0.302855788),
                             V(0.332953789, -0.122504029), -0.926459236, 0},
                        Case{3, V(2.6444246, -2.30752642), V(1.93656491, -2.65186395),
                             V(-0.145352314, -0.089922393), 0.506950257, 0.31}}) {
    const V into(std::cos(c.facing), std::sin(c.facing)), along(-into.y(), into.x());
    const SeatSpace space(
        five,
        {.limits = {{.name = "wall",
                     .rule =
                         PointRegion<double>{.outline = {c.wall - along * 2.0, c.wall + along * 2.0,
                                                         c.wall + along * 2.0 + into * 2.0,
                                                         c.wall - along * 2.0 + into * 2.0},
                                             .keep_out = true}}},
         .joint_error = V(deg(c.error), deg(c.error)),
         .center = c.from});
    const auto from = five.forward(c.from), to = five.forward(c.to);
    REQUIRE(from);
    REQUIRE(to);
    CAPTURE(c.error);
    CHECK_FALSE(space.check(*from).ok());           // some of it is outside, or cannot close
    CHECK((c.wall - from->tool).dot(into) > 0.005); // but the tool is not
    CHECK((to->tool - c.wall).dot(into) > 0.01);    // and here it would be
    const auto move = space.check_move(*from, *to);
    CHECK_FALSE(move.ok());
    CHECK(move.fraction == doctest::Approx(c.fraction).epsilon(0.05));
    CHECK((move.pose.tool - c.wall).dot(into) < 1e-9);
  }
}

TEST_CASE("getting back in with a joint error: every pose by the rule, by itself") {
  // against the rule written out: at every pose of a move, each of the nine is no
  // further out than it has been
  const auto five = stem();
  auto config = stem_config();
  config.joint_error = V(deg(1), deg(1));
  const SeatSpace careful(five, config), exact(five, stem_config());
  std::mt19937 rng(17);
  std::uniform_real_distribution<double> x(-0.2, 0.35), y(0.12, 0.6);
  int went = 0, stopped = 0;
  while (went + stopped < 60) {
    const auto from = five.inverse(V(x(rng), y(rng))), to = five.inverse(V(x(rng), y(rng)));
    if (!from || !to || careful.check(*from).ok())
      continue;
    const auto move = careful.check_move(*from, *to);
    (move.ok() ? went : stopped)++;
    const V start = careful.check_move(*from, *from).pose.q; // as the motors have it
    for (const double a : {-1.0, 0.0, 1.0}) {
      for (const double b : {-1.0, 0.0, 1.0}) {
        std::vector<double> least(config.limits.size(), -kInfinity);
        for (int i = 0; i <= 200; i++) {
          const V q = start + (move.pose.q - start) * (i / 200.0) + V(deg(a), deg(b));
          const auto pose = five.forward(q);
          if (!pose)
            continue;
          for (size_t limit = 0; limit < least.size(); limit++) {
            const double margin = exact.margin(limit, *pose);
            // between two poses it looked at, it may be out by what the tool moves
            CHECK(margin >= std::min(least[limit], 0.0) - 0.005);
            least[limit] = std::max(least[limit], margin);
          }
        }
      }
    }
  }
  CHECK(went > 15);
  CHECK(stopped > 5);
}

TEST_CASE("a limit of your own: rounding is not going further out") {
  const auto five = stem();
  const auto own = SeatSpace::Custom([](const Five::Pose &pose) { return pose.tool.y() - 0.32; });
  const SeatSpace space(five, {.limits = {{.name = "up here", .rule = own}}});
  const auto below = five.inverse(V(-0.05, 0.30)), on = five.inverse(V(0.05, 0.32));
  REQUIRE(below);
  REQUIRE(on);
  // along the limit, 20 mm under it all the way
  const auto along = space.check_line(*below, V(0.05, 0.30));
  CHECK(along.ok());
  CHECK(along.check.reason == SeatReason::Returning);
  CHECK_FALSE(space.check_line(*below, V(0.05, 0.2999)).ok());
  CHECK(space.check(*on).ok()); // exactly on it
  CHECK(space.check_line(*on, V(-0.05, 0.32)).ok());
  // what is no margin is refused, too much of it too
  for (const double margin : {kInfinity, -kInfinity, kNan}) {
    const SeatSpace broken(
        five, {.limits = {{.name = "?", .rule = SeatSpace::Custom([=](const Five::Pose &) {
                                          return margin;
                                        })}}});
    CHECK_FALSE(broken.check(*on).ok());
    CHECK_FALSE(broken.check_move(*on, *on).ok());
  }
}

TEST_CASE("which way a joint turns: the middle of its region, and none for a whole turn") {
  // both cranks nearly on one axle, 60 degrees apart: the whole of it turns about that
  const Five five({.pivot_a = V(0, 0),
                   .pivot_b = V(0.01, 0),
                   .proximal_a = 0.3,
                   .distal_a = 0.3,
                   .proximal_b = 0.3,
                   .distal_b = 0.3,
                   .bend_a = espp::linkage::Bend::Ccw,
                   .bend_b = espp::linkage::Bend::Cw,
                   .closure = Side::Right});
  const V spread(deg(-30), deg(30)), turn(deg(100), deg(100));
  const auto from = five.forward(spread - turn), to = five.forward(spread + turn);
  REQUIRE(from);
  REQUIRE(to);
  const auto turned = [&](SeatSpace::Config config) {
    const SeatSpace space(five, std::move(config));
    REQUIRE(space.is_valid());
    const auto move = space.check_move(*from, *to);
    CHECK(move.ok());
    return (move.pose.q.y() - from->q.y()) * 180 / std::numbers::pi;
  };
  // the middle is 0, so through it, 200 degrees, and not the shorter 160 the other way
  const JointRegion<double> both{rectangle(deg(-150), deg(-150), deg(150), deg(150))};
  CHECK(turned({.limits = {{.name = "both", .rule = both}}}) == doctest::Approx(200));
  CHECK(turned({}) == doctest::Approx(-160));
  CHECK(turned({.center = V(0, 0)}) == doctest::Approx(200));
  // a crank that goes all the way round has no middle to keep to
  auto config = golden_four_bar::corner().config;
  config.travel = {-std::numbers::pi, std::numbers::pi};
  const Four turning(config);
  const CornerSpace space(turning, {});
  REQUIRE(space.is_valid());
  const auto before = turning.forward(deg(175)), after = turning.forward(deg(-175));
  REQUIRE(before);
  REQUIRE(after);
  const auto over = space.check_move(*before, *after);
  CHECK(over.ok());
  CHECK(over.pose.q == doctest::Approx(deg(185)));
}

TEST_CASE("a part right through another is refused, in float too") {
  // where every corner is out, and the middle of the edge is only just in
  const auto five = FiveBar<float>(golden_five_bar::stem_seat().config.cast<float>());
  using Small = Workspace<FiveBar<float>>;
  using VF = espp::Vector2d<float>;
  const auto pose = five.inverse(VF(0.066f, 0.2085f));
  REQUIRE(pose);
  const auto arm = Small(five, {}).frame(*pose, Body::ProximalA);
  const std::vector<VF> line{VF(0, 0), VF(0.31f, 0)},
      wide{VF(0, -0.01f), VF(0.31f, -0.01f), VF(0.31f, 0.01f), VF(0, 0.01f)};
  // a plate 55 mm thick across the arm, to just short of its middle; and with a corner cut
  // out of it further on, so not convex
  const std::vector<VF> plate{VF(0.1f, -0.05f), VF(0.15502f, -0.05f), VF(0.15502f, 0.15f),
                              VF(0.1f, 0.15f)},
      cut{VF(0.1f, -0.05f), VF(0.15502f, -0.05f), VF(0.15502f, 0.1f),
          VF(0.13f, 0.1f),  VF(0.13f, 0.15f),     VF(0.1f, 0.15f)};
  for (const auto &outline : {line, wide}) {
    for (const auto &drawn : {plate, cut}) {
      Part<float> across{.outline = {}};
      for (const auto &p : drawn)
        across.outline.push_back(arm.to_plane(p));
      const Small space(
          five, {.limits = {{.name = "arm to plate",
                             .rule = Clearance<float>{{.body = Body::ProximalA, .outline = outline},
                                                      across}}}});
      REQUIRE(space.is_valid());
      CHECK_FALSE(space.inverse(pose->tool));
      int allowed = 0;
      for (int i = -1000; i <= 1000; i++) {
        const auto turned = five.forward(pose->q + VF(static_cast<float>(i) * 1e-5f, 0));
        REQUIRE(turned);
        allowed += space.check(*turned).ok();
      }
      CHECK(allowed == 0);
    }
  }
}

TEST_CASE("a line ends, however small the steps") {
  // in float a step can be too short to add anything to how far the line has come
  const auto five = FiveBar<float>(golden_five_bar::stem_seat().config.cast<float>());
  using Small = Workspace<FiveBar<float>>;
  using VF = espp::Vector2d<float>;
  const auto from = five.inverse(VF(0.066f, 0.2085f));
  REQUIRE(from);
  long poses = 0;
  bool ended = true;
  const auto count = Small::Custom([&](const FiveBar<float>::Pose &) {
    if (++poses < 60000)
      return 1.0f;
    ended = false; // refuse, so the test ends too
    return -1.0f;
  });
  for (const float step : {2e-4f, 1e-4f}) {
    const Small space(five, {.limits = {{.name = "count", .rule = count}}, .max_step = step});
    REQUIRE(space.is_valid());
    for (int i = 0; i < 9; i++) { // to the edge of its reach, all round
      const float a = static_cast<float>(deg(40.0 * i));
      const VF to = from->tool + VF(std::cos(a), std::sin(a)) * 0.6f;
      poses = 0;
      const auto line = space.check_line(*from, to);
      CAPTURE(step);
      CAPTURE(i);
      CHECK(ended);
      CHECK_FALSE(line.check.reason == Small::Reason::Limit);
      ended = true;
    }
  }
  // far away, a step of it is shorter still
  const Small plain(five, {});
  CHECK_FALSE(plain.check_line(*from, VF(1e9f, 0)).ok());
  CHECK_FALSE(plain.check_line(*from, VF(1e30f, 1e30f)).ok());
}

TEST_CASE("a move steps finer where the tool runs away from the joints") {
  const auto five = stem();
  // away from where the distal links line up, a small turn takes the tool a long way
  const auto home = five.inverse(V(0.066, 0.35));
  REQUIRE(home);
  const auto edge = SeatSpace(five, {}).check_line(*home, V(0.066, 0.8)).pose;
  const double size = 0.310 + 0.170 + 0.270 + 0.270 + 0.1, step = deg(0.25);
  std::optional<Five::Pose> last;
  double most = 0;
  int poses = 0;
  const SeatSpace space(
      five, {.limits = {{.name = "watch", .rule = SeatSpace::Custom([&](const Five::Pose &pose) {
                                            if (last)
                                              most = std::max(most, last->tool.distance(pose.tool));
                                            last = pose;
                                            poses++;
                                            return 1.0;
                                          })}}});
  const auto move = space.check_move(edge, *home);
  CHECK(move.ok());
  CHECK(move.fraction == 1);
  CHECK(most <= step * size + 1e-9);
  // which an even step would have passed: the first is further
  const V turn = (home->q - edge.q);
  const double even = step / std::max(std::abs(turn.x()), std::abs(turn.y()));
  const auto first = five.forward(edge.q + turn * even);
  REQUIRE(first);
  CHECK(first->tool.distance(edge.tool) > 1.2 * step * size);
  CHECK(poses < 1.5 / even); // and it is only finer there
}

TEST_CASE("a line steps finer where the joint outruns the tool") {
  // the tool far back over arm A, so that the joint swings further than it does
  const Five five({.pivot_a = V(0, 0),
                   .pivot_b = V(0.08, 0),
                   .proximal_a = 0.39,
                   .distal_a = 0.28,
                   .proximal_b = 0.37,
                   .distal_b = 0.18,
                   .tool = V(-0.25, 0.08),
                   .bend_a = espp::linkage::Bend::Cw,
                   .bend_b = espp::linkage::Bend::Cw,
                   .closure = Side::Right});
  const auto from = five.inverse(V(0.09, -0.41));
  REQUIRE(from);
  std::optional<V> last;
  double most = 0;
  const SeatSpace space(
      five, {.limits = {{.name = "watch", .rule = SeatSpace::Custom([&](const Five::Pose &pose) {
                                            if (last)
                                              most = std::max(most, last->distance(pose.joint));
                                            last = pose.joint;
                                            return 1.0;
                                          })}}});
  const auto line =
      space.check_line(*from, from->tool + V(std::cos(deg(310)), std::sin(deg(310))) * 0.2);
  CHECK(line.fraction > 0.1);
  const double size = 0.39 + 0.28 + 0.37 + 0.18 + V(-0.25, 0.08).magnitude(), step = deg(0.25);
  CHECK(most <= step * size + 1e-9);
  CHECK(most > step * size * 0.5); // where it does not hold them back they are close to it
}

TEST_CASE("a clearance that no pose could be outside is not usable") {
  const auto five = stem();
  const auto problem = [&](const Part<double> &a, const Part<double> &b, double keep = 0) {
    const SeatSpace::Config config{
        .limits = {{.name = "?", .rule = Clearance<double>{a, b}, .keep = keep}}};
    const SeatSpace space(five, config);
    // in float it is the same, and either way round
    const FiveBar<float> small(five.config().cast<float>());
    CHECK(Workspace<FiveBar<float>>(small, config.cast<FiveBar<float>>()).is_valid() ==
          space.is_valid());
    CHECK(
        SeatSpace(five, {.limits = {{.name = "?", .rule = Clearance<double>{b, a}, .keep = keep}}})
            .is_valid() == space.is_valid());
    CHECK(space.problem() == (space.is_valid() ? "" : "?"));
    return !space.is_valid();
  };
  const auto part = [](Body body, std::vector<V> outline, double radius = 0) {
    return Part<double>{.body = body, .outline = std::move(outline), .radius = radius};
  };
  const auto pin = part(Body::Tool, {V(0, 0)}), post = part(Body::Ground, {V(0.1, 0.4)});
  const auto bar = part(Body::DistalA, {V(0, 0), V(0.27, 0)});
  const auto wall = part(Body::Ground, {V(0, 0.4), V(0.3, 0.4)});
  // a point touches a line or a point, at most
  CHECK(problem(pin, post));
  CHECK(problem(pin, wall));
  CHECK(problem(bar, post));
  CHECK(problem(part(Body::DistalA, {V(0.1, 0), V(0.1, 0)}), wall)); // a bar of no length
  // with a radius on either, something to keep, or an area, there is something to be in
  for (const double radius : {0.0, 0.01}) {
    CHECK(problem(pin, part(Body::Ground, wall.outline, radius)) == (radius == 0));
    CHECK(problem(part(Body::Tool, pin.outline, radius), post) == (radius == 0));
    CHECK(problem(pin, wall, radius) == (radius == 0));
  }
  CHECK_FALSE(problem(pin, part(Body::Ground, rectangle(0, 0.4, 0.3, 0.41))));
  // and so there is where two lines cross
  CHECK_FALSE(problem(bar, wall));
  // what is to be kept has to be more than check() allows for rounding: with less no pose is
  // refused, not even one with the point in the middle of the line
  const auto refuses = [&]<typename Linkage>(const Linkage &machine, double keep, double radius) {
    using T = typename Workspace<Linkage>::Scalar;
    using Point2 = espp::Vector2d<T>;
    const auto pose = machine.forward(Point2(T(0.7), T(2.5)));
    REQUIRE(pose.has_value());
    const Part<T> on_tool{.body = Body::Tool, .outline = {Point2()}, .radius = T(radius)};
    const Part<T> through{.outline = {pose->tool - Point2(1, 0), pose->tool + Point2(1, 0)}};
    const Workspace<Linkage> space(
        machine,
        {.limits = {{.name = "?", .rule = Clearance<T>{on_tool, through}, .keep = T(keep)}}});
    CHECK_FALSE(space.check(*pose).ok()); // by the limit, or by all of it not being usable
    return space.is_valid();
  };
  const FiveBar<float> small(five.config().cast<float>());
  const double fine = 256 * std::numeric_limits<double>::epsilon() * 1.12;
  const double coarse = 256 * static_cast<double>(std::numeric_limits<float>::epsilon()) * 1.12;
  for (const double much : {0.0, 0.5, 0.9, 1.1, 2.0, 1000.0}) {
    CAPTURE(much);
    CHECK(refuses(five, much * fine, 0) == (much > 1));
    CHECK(refuses(five, 0, much * fine) == (much > 1));
    CHECK(refuses(small, much * coarse, 0) == (much > 1));
    CHECK(refuses(small, much * coarse / 2, much * coarse / 2) == (much > 1));
  }

  // it is so: none of the poses is outside what is not usable, by the gap itself, and some are
  // outside the rest
  const auto deepest = [&](const Part<double> &a, const Part<double> &b) {
    const SeatSpace frames(five, {});
    double least = kInfinity;
    for (int i = 0; i < 72 * 72; i++) {
      if (const auto pose = five.forward(V(deg(5.0 * (i % 72)), deg(5.0 * (i / 72)))))
        least =
            std::min(least, gap_of(a, frames.frame(*pose, a.body), b, frames.frame(*pose, b.body)));
    }
    return least;
  };
  CHECK(deepest(pin, wall) >= 0);
  CHECK(deepest(bar, post) >= 0);
  CHECK(deepest(bar, wall) < -0.01);
  CHECK(deepest(pin, part(Body::Ground, wall.outline, 0.05)) < -0.01);
}

TEST_CASE("limits in another unit, or drawn wrong") {
  const auto five = stem();
  const auto wants = [&](SeatSpace::Rule rule) {
    return SeatSpace(five, {.limits = {{.name = "?", .rule = std::move(rule)}}}).is_valid();
  };
  const auto zone = [](std::vector<V> outline) {
    return PointRegion<double>{.outline = std::move(outline), .keep_out = true};
  };
  CHECK(wants(zone(rectangle(-5, 0.1, 5, 0.2))));
  CHECK_FALSE(wants(zone(rectangle(-50, 100, 50, 200)))); // mm
  const Part<double> pin{.body = Body::ProximalA, .outline = {V(0.3, 0)}, .radius = 0.01};
  CHECK(wants(Clearance<double>{pin, {.outline = {V(0, 0), V(1, 0)}}}));
  CHECK_FALSE(wants(Clearance<double>{pin, {.outline = {V(0, 0), V(170, 0)}}}));
  CHECK(wants(Clearance<double>{{.body = Body::DistalA, .outline = {V(0.31, 0)}}, pin}));
  CHECK_FALSE(wants(Clearance<double>{{.body = Body::DistalA, .outline = {V(310, 0)}}, pin}));
  CHECK(wants(JointRange<double>{0, {-7, -6}}));
  CHECK_FALSE(wants(JointRange<double>{0, {88, 92}})); // deg
  CHECK_FALSE(wants(JointRegion<double>{rectangle(0, 88, 1, 92)}));
  CHECK(wants(JointRegion<double>{rectangle(-3, -3, 3, 3)}));
  CHECK_FALSE(wants(JointRegion<double>{rectangle(-4, 0, 4, 1)})); // over a turn of either
  CHECK_FALSE(wants(JointRegion<double>{rectangle(0, -4, 1, 4)}));
  CHECK(SeatSpace(five, {.center = V(0, 7)}).is_valid());
  CHECK(SeatSpace(five, {.center = V(0, 150)}).problem() == "center"); // deg
  // round twice, or a star in one stroke: what it encloses twice would count as outside
  auto twice = rectangle(-0.1, 0.3, 0.1, 0.4);
  CHECK(wants(zone(twice)));
  twice.insert(twice.end(), twice.begin(), twice.begin() + 4);
  CHECK_FALSE(wants(zone(twice)));
  std::vector<V> star, pentagon;
  for (int i = 0; i < 5; i++) {
    star.emplace_back(std::cos(deg(144 * i)), std::sin(deg(144 * i)));
    pentagon.emplace_back(std::cos(deg(-72 * i)), std::sin(deg(-72 * i))); // clockwise is as good
  }
  CHECK_FALSE(wants(zone(star)));
  CHECK(wants(zone(pentagon)));
  // or with a loop in it one way and another the other, so that it turns once in all
  CHECK_FALSE(wants(zone({V(0, 0), V(2, 0), V(2, 1), V(1, 1), V(1, -1), V(4, -1), V(4, 4), V(1, 4),
                          V(1, 5), V(2, 5), V(2, 3.5), V(0, 3.5)})));
  // or with a spike: an edge straight back along the last
  CHECK_FALSE(wants(zone({V(0, 0), V(1, 0), V(1, 1), V(0, 1), V(0, 2), V(0, 1)})));
  CHECK_FALSE(wants(zone({V(0, 0), V(1, 0), V(2, 0), V(1, 0), V(1, 1), V(0, 1)})));
  // or crossing itself at a corner only, with something in it twice or the other way
  CHECK_FALSE(wants(zone({V(1, 3), V(1, 2), V(0, 1), V(0, 2), V(3, 2), V(1, 0), V(2, 2)})));
  CHECK_FALSE(wants(zone({V(2, 2), V(2, 0), V(0, 2), V(0, 1), V(1, 1), V(2, 1), V(3, 2)})));
  // corners given twice are no mistake, nor is closing it with the first one again
  CHECK(wants(zone({V(0, 0), V(0, 0), V(1, 0), V(1, 1), V(1, 1), V(0, 1), V(0, 0)})));
  // nor two rooms that meet at a corner
  CHECK(wants(zone({V(0, 0), V(1, -1), V(1, 1), V(0, 0), V(-1, 1), V(-1, -1)})));
}

TEST_CASE("an outline is as good at any angle, however its edges line up") {
  // which side of a line a point on it is on is only rounding, and is no crossing
  const auto side = [](std::vector<V> &out, const V &from, const V &to, int parts) {
    for (int i = 0; i < parts; i++)
      out.push_back(from + (to - from) * (static_cast<double>(i) / parts));
  };
  std::vector<V> square, comb;
  const auto corners = rectangle(-0.1, -0.1, 0.1, 0.1);
  for (size_t i = 0; i < corners.size(); i++)
    side(square, corners[i], corners[(i + 1) % corners.size()], 20);
  comb = {V(0, 0), V(0.16, 0)};
  for (int tooth = 7; tooth >= 0; tooth--) {
    const double at = 0.02 * tooth;
    comb.insert(comb.end(),
                {V(at + 0.02, 0.1), V(at + 0.01, 0.1), V(at + 0.01, 0.05), V(at, 0.05)});
  }
  const std::vector<V> h{V(0, 0),       V(0.02, 0),    V(0.02, 0.05), V(0.08, 0.05),
                         V(0.08, 0),    V(0.1, 0),     V(0.1, 0.12),  V(0.08, 0.12),
                         V(0.08, 0.07), V(0.02, 0.07), V(0.02, 0.12), V(0, 0.12)};
  // a frame round a hole, with a slit into it
  const std::vector<V> frame{V(0, 0),       V(0.1, 0),     V(0.1, 0.1),   V(0, 0.1),
                             V(0, 0.05),    V(0.02, 0.05), V(0.02, 0.08), V(0.08, 0.08),
                             V(0.08, 0.02), V(0.02, 0.02), V(0.02, 0.05), V(0, 0.05)};
  std::mt19937 rng(23);
  std::uniform_real_distribution<double> turn(0, 360), where(-1, 1);
  for (const auto &outline : {square, comb, h, frame}) {
    for (int i = 0; i < 400; i++) {
      const auto at = placed(where(rng), where(rng), turn(rng));
      Part<double> part;
      std::transform(outline.begin(), outline.end(), std::back_inserter(part.outline),
                     [&](const V &p) { return at.to_plane(p); });
      CAPTURE(outline.size());
      CAPTURE(i);
      CHECK(part.is_valid());
      const auto small = part.cast<float>();
      CHECK(small.is_valid());
      // the square stays convex, so has an exact way out; the others are not
      CHECK(Bounds<double>::of(part).convex == (outline.size() == square.size()));
      CHECK(Bounds<float>::of(small).convex == (outline.size() == square.size()));
    }
  }
  // two blocks in one line, 50 mm apart, are 50 mm apart
  const Part<double> block{.outline = corners};
  for (int i = 0; i < 2000; i++) {
    const auto at = placed(where(rng), where(rng), turn(rng));
    const Frame<double> beside{.origin = at.to_plane(V(0.25, 0)), .along = at.along};
    CHECK(gap_of(block, at, block, beside) == doctest::Approx(0.05));
    using VF = espp::Vector2d<float>;
    const auto rounded = [](const V &v) {
      return VF(static_cast<float>(v.x()), static_cast<float>(v.y()));
    };
    const Frame<float> at_f{.origin = rounded(at.origin), .along = rounded(at.along)},
        beside_f{.origin = at_f.to_plane(VF(0.25f, 0)), .along = at_f.along};
    const auto block_f = block.cast<float>();
    CHECK(espp::linkage::gap(block_f, at_f, block_f, beside_f) ==
          doctest::Approx(0.05f).epsilon(1e-4));
  }
}

TEST_CASE("a machine a long way from its drawing's origin") {
  auto config = golden_five_bar::stem_seat().config;
  const V far_off(1000, -2000);
  config.pivot_a += far_off;
  config.pivot_b += far_off;
  const auto zone = rectangle(1000, -1999.8, 1000.2, -1999.5);
  const Five five(config);
  const SeatSpace space(
      five, {.limits = {{.name = "zone", .rule = PointRegion<double>{.outline = zone}},
                        {.name = "bar",
                         .rule = Clearance<double>{{.body = Body::DistalA, .outline = {V(0.27, 0)}},
                                                   {.outline = {far_off}, .radius = 0.01}}}}});
  CHECK(space.problem() == "");
  CHECK(space.inverse(far_off + V(0.1, 0.3)));
  CHECK_FALSE(space.inverse(far_off + V(0.1, 0.19)));
}

TEST_CASE("a line to a far target goes as far as the links do") {
  // in float a share of a long line is coarse, though the way there is not
  const Five five = stem();
  const FiveBar<float> small(five.config().cast<float>());
  const Workspace<FiveBar<float>> space(small, {});
  const SeatSpace wide(five, {});
  const auto from = small.inverse(espp::Vector2d<float>(0.066f, 0.35f));
  const auto start = five.inverse(V(0.066, 0.35));
  REQUIRE(from);
  REQUIRE(start);
  for (const double away : {1.0, 100.0, 1000.0}) {
    for (double degrees = 0; degrees < 360; degrees += 5) {
      const V to = start->tool + V(std::cos(deg(degrees)), std::sin(deg(degrees))) * away;
      const auto as_double = wide.check_line(*start, to);
      const auto as_float = space.check_line(
          *from, espp::Vector2d<float>(static_cast<float>(to.x()), static_cast<float>(to.y())));
      CAPTURE(away);
      CAPTURE(degrees);
      CHECK_FALSE(as_float.ok());
      const V reached(as_float.pose.tool.x(), as_float.pose.tool.y());
      CHECK(reached.distance(as_double.pose.tool) < 0.003); // about two steps
    }
  }
}

TEST_CASE("float: two of a shape that is not convex, a hair out of the same place") {
  // within what the workspace allows for rounding, but not two that only touch
  const FiveBar<float> five(golden_five_bar::stem_seat().config.cast<float>());
  using Small = Workspace<FiveBar<float>>;
  using VF = espp::Vector2d<float>;
  const auto pose = five.inverse(VF(0.066f, 0.2085f));
  REQUIRE(pose);
  const std::vector<VF> hook{VF(0, 0),         VF(0.05f, 0),     VF(0.05f, 0.05f),
                             VF(0.04f, 0.05f), VF(0.04f, 0.01f), VF(0, 0.01f)};
  for (int i = 0; i < 12; i++) {
    const float off = 5e-6f * static_cast<float>(i);
    const VF at = pose->tool + VF(off, off * 0.3f);
    std::vector<VF> drawn(hook.size());
    std::transform(hook.begin(), hook.end(), drawn.begin(), [&](const VF &p) { return at + p; });
    const Small space(five,
                      {.limits = {{.name = "hooks",
                                   .rule = Clearance<float>{{.body = Body::Tool, .outline = hook},
                                                            {.outline = drawn}}}}});
    REQUIRE(space.is_valid());
    CAPTURE(off);
    CHECK_FALSE(space.check(*pose).ok());
  }
}

TEST_CASE("many turns on, a joint's limit is where it was") {
  // a float's angle is coarse there, and the allowance for that must stay small
  const auto five = FiveBar<float>(golden_five_bar::stem_seat().config.cast<float>());
  using Small = Workspace<FiveBar<float>>;
  using VF = espp::Vector2d<float>;
  const auto home = five.inverse(VF(0.066f, 0.2085f));
  REQUIRE(home);
  const Small space(five,
                    {.limits = {{.name = "crank A",
                                 .rule = JointRange<float>{0, {home->q.x() - 1, home->q.x()}}}}});
  REQUIRE(space.is_valid());
  for (const int turns : {0, 1, -1, 10, 100}) {
    CAPTURE(turns);
    const float on = 2 * std::numbers::pi_v<float> * static_cast<float>(turns);
    const auto past = five.forward(home->q + VF(on + 0.002f, 0)); // 0.1 degrees
    const auto inside = five.forward(home->q + VF(on - 0.002f, 0));
    REQUIRE(past);
    REQUIRE(inside);
    CHECK_FALSE(space.check(*past).ok());
    CHECK(space.check(*inside).ok());
  }
}

TEST_CASE("found in a wall: the way out is the nearest, so draw it deep") {
  const auto five = stem();
  // 6 mm into a wall 10 mm thick, from below
  const auto pushed = five.inverse(V(0, 0.306));
  REQUIRE(pushed);
  const auto space = [&](double top) {
    return SeatSpace(
        five, {.limits = {{.name = "wall",
                           .rule = PointRegion<double>{.outline = rectangle(-1, 0.300, 1, top),
                                                       .keep_out = true}}}});
  };
  // drawn as it is, nothing tells which side it came from: the far one is nearer
  CHECK(space(0.310).check_line(*pushed, V(0, 0.4)).ok());
  CHECK_FALSE(space(0.310).check_line(*pushed, V(0, 0.29)).ok());
  // drawn with all that is behind it, it goes back the way it came
  CHECK_FALSE(space(1.0).check_line(*pushed, V(0, 0.4)).ok());
  CHECK(space(1.0).check_line(*pushed, V(0, 0.29)).ok());
}

TEST_CASE("AngleRange::depth: how far inside, across +-pi") {
  const AngleRange<double> across{.min = deg(150), .max = deg(210)};
  CHECK(across.depth(deg(180)) == doctest::Approx(deg(30)));
  CHECK(across.depth(deg(-180)) == doctest::Approx(deg(30)));
  CHECK(across.depth(deg(-155)) == doctest::Approx(deg(5)));
  CHECK(across.depth(deg(145)) == doctest::Approx(-deg(5)));
  CHECK(across.depth(deg(-140)) == doctest::Approx(-deg(10)));
  CHECK(across.depth(deg(0)) == doctest::Approx(-deg(150)));
  CHECK(across.depth(deg(150 + 720)) == doctest::Approx(0));
  CHECK(AngleRange<double>{-10, 10}.depth(3) == kInfinity);
  CHECK(std::isnan(across.depth(kNan)));
  CHECK(std::isnan(AngleRange<double>{1, 0}.depth(0.5)));
  // the same answer as contains()
  for (double a = -720; a < 720; a += 0.37)
    CHECK(across.contains(deg(a)) == (across.depth(deg(a)) >= 0));
}

// --- what a check shares between its poses -----------------------------------
// The poses a joint error makes of one are solved and measured together. Each has to
// come out as if it had been asked about by itself.

namespace {
/// An outline round a point, its corners in order, convex or not.
std::vector<V> outline_round(std::mt19937 &random, const V &middle, double size, bool convex) {
  std::uniform_real_distribution<double> u(0, 1);
  const size_t corners = 3 + random() % 20;
  const double first = u(random) * 6;
  std::vector<V> outline;
  for (size_t i = 0; i < corners; i++) {
    const double a = first + 2 * std::numbers::pi * double(i) / double(corners);
    const double r = size * (convex ? 1 : 0.4 + 0.6 * u(random));
    outline.push_back(middle + V(std::cos(a), std::sin(a)) * r);
  }
  if (random() % 2)
    std::reverse(outline.begin(), outline.end());
  return outline;
}

/// The distance from a point to an outline's nearest edge, by looking along each.
double distance_to(const std::vector<V> &outline, const V &p) {
  double best = kInfinity;
  for (size_t i = 0; i < outline.size(); i++) {
    const V &a = outline[i], &b = outline[(i + 1) % outline.size()];
    const V ab = b - a;
    const double t = std::clamp(ab.dot(p - a) / ab.dot(ab), 0.0, 1.0);
    best = std::min(best, p.distance(a + ab * t));
  }
  return best;
}
} // namespace

TEST_CASE("a few points at once: each is as far in an outline as it is by itself") {
  std::mt19937 random(11);
  std::uniform_real_distribution<double> u(-1, 1);
  int inside = 0, outside = 0, enough_of_it = 0;
  for (int n = 0; n < 30000; n++) {
    const auto outline = outline_round(random, V(u(random), u(random)), 1, n % 3 == 0);
    // from all in one place to all over it
    const double spread = std::pow(10, -3 + 3.5 * std::abs(u(random)));
    const V middle(u(random) * 1.8, u(random) * 1.8);
    std::array<V, 9> points{};
    const size_t count = 1 + random() % points.size();
    for (size_t i = 0; i < count; i++)
      points[i] = middle + V(u(random), u(random)) * spread;
    const double enough = n % 4 == 0 ? 0 : n % 4 == 1 ? kInfinity : std::abs(u(random)) * 0.4;
    const bool keep_in = n % 5 != 0;
    std::array<double, 9> depths{};
    espp::linkage::detail::depths_in(outline, points, count, keep_in, enough, depths);
    for (size_t i = 0; i < count; i++) {
      const double distance = distance_to(outline, points[i]);
      if (distance < 1e-9)
        continue; // on an edge it may go either way
      const bool in = espp::linkage::detail::winding(outline, points[i]) != 0;
      const bool right = in == keep_in;
      const double expected = !right ? -distance : std::min(distance, enough);
      if (std::abs(depths[i] - expected) > 1e-12) {
        CAPTURE(n);
        CAPTURE(i);
        CHECK(depths[i] == doctest::Approx(expected));
      }
      inside += right && distance < enough;
      enough_of_it += right && distance >= enough;
      outside += !right;
    }
  }
  CHECK(inside > 5000);
  CHECK(enough_of_it > 10000);
  CHECK(outside > 10000);
  // one that is not finite is not in it, and spoils the others rather than being missed
  std::array<double, 2> depths{};
  for (const bool keep_in : {true, false}) {
    for (const double enough : {0.0, 0.1, kInfinity}) {
      for (const V bad : {V(kNan, 0), V(0, kNan), V(kInfinity, 0), V(0, -kInfinity)}) {
        espp::linkage::detail::depths_in(rectangle(-1, -1, 1, 1), {V(0, 0), bad}, 2, keep_in,
                                         enough, depths);
        CHECK(std::isnan(depths[0]));
        CHECK(std::isnan(depths[1]));
      }
    }
  }
}

TEST_CASE("one pose after another: the direction kept between two parts changes no gap") {
  std::mt19937 random(12);
  std::uniform_real_distribution<double> u(-1, 1);
  int skipped = 0, exact = 0, overlapping = 0;
  for (int n = 0; n < 1500; n++) {
    const auto shape = [&](Body body) {
      const size_t kind = random() % 4;
      Part<double> part{.body = body, .radius = random() % 2 ? 0 : 0.05 * std::abs(u(random))};
      if (kind == 0)
        part.outline = {V(u(random), u(random)) * 0.3};
      else if (kind == 1)
        part.outline = {V(0, 0), V(0.5 + u(random) * 0.3, 0)};
      else
        part.outline = outline_round(random, V(u(random), u(random)) * 0.3, 0.3, kind == 2);
      return part;
    };
    const auto a = shape(Body::Ground), b = shape(Body::Tool);
    const auto bounds_a = Bounds<double>::of(a), bounds_b = Bounds<double>::of(b);
    const double enough = n % 2 ? 0 : 0.1 * std::abs(u(random));
    V axis;
    espp::linkage::detail::GapFinder<double> gap(a, bounds_a, b, bounds_b, enough, 0, axis);
    // the same parts a hundred times as large: the direction's length must not count
    const auto larger = [](Part<double> part) {
      std::transform(part.outline.begin(), part.outline.end(), part.outline.begin(),
                     [](const V &p) { return p * 100; });
      part.radius *= 100;
      return part;
    };
    const auto large_a = larger(a), large_b = larger(b);
    const auto large_bounds_a = Bounds<double>::of(large_a),
               large_bounds_b = Bounds<double>::of(large_b);
    V large_axis;
    espp::linkage::detail::GapFinder<double> large_gap(large_a, large_bounds_a, large_b,
                                                       large_bounds_b, enough * 100, 0, large_axis);
    double x = u(random), y = u(random), turn = 180 * u(random);
    const double vx = 0.03 * u(random), vy = 0.03 * u(random), spin = 5 * u(random);
    for (int step = 0; step < 60; step++) {
      const auto at_a = placed(0.1, 0.2, -turn), at_b = placed(x, y, turn);
      const double found = gap(at_a, at_b), truth = gap_of(a, at_a, b, at_b);
      const double large = large_gap({.origin = at_a.origin * 100, .along = at_a.along},
                                     {.origin = at_b.origin * 100, .along = at_b.along}) /
                           100;
      // exact, or at least `enough` when there is more than that
      const bool good = truth >= enough ? found >= enough - 1e-12 && found <= truth + 1e-12
                                        : found == truth || std::abs(found - truth) < 1e-12;
      if (truth < enough - 1e-9 && large != truth && !(std::abs(large - truth) < 1e-9)) {
        CAPTURE(n);
        CAPTURE(step);
        CHECK(large == doctest::Approx(truth));
      }
      if (!good) {
        CAPTURE(n);
        CAPTURE(step);
        CHECK(found == doctest::Approx(truth));
      }
      skipped += truth > enough && found < truth;
      exact += truth < enough;
      overlapping += truth < 0;
      x += vx;
      y += vy;
      turn += spin;
    }
  }
  CHECK(skipped > 20000);
  CHECK(exact > 5000);
  CHECK(overlapping > 5000);
}

/// The gap as every pair of edges tells it, and as far as the parts' hulls do.
template <typename T> struct BothWays : espp::linkage::detail::GapFinder<T> {
  using Finder = espp::linkage::detail::GapFinder<T>;
  using Finder::between_hulls;
  using Finder::Finder;
  using Finder::kManyPairs;
  using Finder::measure;
};

TEST_CASE_TEMPLATE("gap: of parts with many corners it is what each pair of edges tells", T, float,
                   double) {
  using P = espp::Vector2d<T>;
  std::mt19937 random(21);
  std::uniform_real_distribution<double> u(-1, 1);
  constexpr T kTold = std::numeric_limits<T>::infinity();
  // what both ways round by, on parts within 3 of the origin
  const T rounding = 200 * std::numeric_limits<T>::epsilon();
  int apart = 0, near = 0, overlapping = 0, hollow = 0, wrong = 0, not_told = 0;
  for (int n = 0; n < 6000; n++) {
    const bool dented = n % 3 == 0;
    const auto shape = [&](Body body) {
      Part<T> part{.body = body, .radius = random() % 2 ? T(0) : T(0.02 * std::abs(u(random)))};
      const size_t corners = 7 + random() % 14;
      const double wide = 0.05 + 0.25 * std::abs(u(random)),
                   high = 0.05 + 0.25 * std::abs(u(random));
      const double x = 0.3 * u(random), y = 0.3 * u(random);
      for (size_t i = 0; i < corners; i++) {
        const double angle = deg(360.0 * i / corners), in = dented ? 0.7 + 0.3 * u(random) : 1;
        part.outline.push_back(
            P(T(x + wide * in * std::cos(angle)), T(y + high * in * std::sin(angle))));
      }
      return part;
    };
    const auto a = shape(Body::Ground), b = shape(Body::Tool);
    REQUIRE(a.outline.size() * b.outline.size() >= BothWays<T>::kManyPairs);
    const auto bounds_a = Bounds<T>::of(a), bounds_b = Bounds<T>::of(b);
    const bool convex = bounds_a.convex && bounds_b.convex;
    const auto at = [&](double far) {
      const double angle = 3.2 * u(random);
      return Frame<T>{.origin = P(T(far * u(random)), T(far * u(random))),
                      .along = P(T(std::cos(angle)), T(std::sin(angle)))};
    };
    const auto at_a = at(0.2), at_b = at(0.7);
    const T enough = n % 2 ? T(0.05 * std::abs(u(random))) : T(0);
    P axis = P(T(u(random)), T(u(random))), other = axis, third = axis; // (any will do)
    BothWays<T> finder(a, bounds_a, b, bounds_b, enough, 0, axis);
    BothWays<T> edges(a, bounds_a, b, bounds_b, enough, 0, other);
    BothWays<T> all(a, bounds_a, b, bounds_b, kTold, 0, third);
    const T truth = edges.measure(at_a, at_b),
            exact = espp::linkage::gap(a, at_a, bounds_a, b, at_b, bounds_b);
    const auto told = finder.between_hulls(at_a, at_b);
    const auto measured = all.between_hulls(at_a, at_b);
    // what there is to say is right, and a direction along which it is so is kept
    bool good = !(std::abs(exact - truth) > rounding); // (both may be minus infinity)
    if (told) {
      good = good && (truth >= enough ? *told >= enough - rounding && *told <= truth + rounding
                                      : std::abs(*told - truth) <= rounding);
      // so that the next time one look along it does
      const T kept = std::min(*told, enough) + a.radius + b.radius - rounding;
      good = good &&
             (kept <= 0 || espp::linkage::detail::apart_along(
                               a.outline, at_a.turn_to_body(axis), b.outline,
                               at_b.turn_to_body(axis), axis.dot(at_b.origin - at_a.origin), kept));
    }
    if (measured)
      good = good && convex && std::abs(*measured - truth) <= rounding;
    // and it is said of all that are convex and apart
    const bool cores_apart = truth + a.radius + b.radius > T(0.001);
    if (convex && cores_apart && (!told || !measured))
      not_told++;
    if (!good) {
      wrong++;
      CAPTURE(n);
      CHECK(double(exact) == doctest::Approx(double(truth)));
      CHECK(double(told.value_or(truth)) == doctest::Approx(double(truth)));
    }
    apart += truth >= enough;
    near += truth < enough && cores_apart;
    overlapping += truth < 0 && !cores_apart;
    hollow += !convex && told;
  }
  CHECK(wrong == 0);
  CHECK(not_told <= 3); // (now and then rounding leaves it to the edges)
  CHECK(apart > 2000);
  CHECK(near > 50);
  CHECK(overlapping > 800);
  CHECK(hollow > 500);
}

TEST_CASE("gap: in float a little into a part a long way from its body's origin is not apart") {
  // 0.23 mm, with corners 140 m out: as near to touching as that collision says 0, which would do
  // where there is nothing to keep
  using F = espp::Vector2d<float>;
  const Part<float> a{.outline = {F(142.457443f, 1.01025343f), F(142.39772f, 0.730060756f),
                                  F(142.437424f, 0.446336806f), F(142.571777f, 0.193304583f),
                                  F(142.784561f, 0.00147778413f), F(143.050125f, -0.105997376f),
                                  F(143.336426f, -0.11616914f), F(143.608948f, -0.0277984347f),
                                  F(143.834808f, 0.14844431f), F(143.986771f, 0.391311258f),
                                  F(144.046494f, 0.67150259f), F(144.00679f, 0.955225646f),
                                  F(143.872452f, 1.20826089f), F(143.659653f, 1.40008283f),
                                  F(143.394104f, 1.50756407f), F(143.107788f, 1.51772928f),
                                  F(142.835266f, 1.4293648f), F(142.609406f, 1.25311685f)}};
  const Part<float> b{.outline = {F(-111.422928f, -8.31005669f), F(-107.252686f, -4.38406277f),
                                  F(-112.927628f, 1.64394343f), F(-117.09787f, -2.28205061f)}};
  const Frame<float> at_a{.origin = F(0.124067158f, 0.868620753f),
                          .along = F(-0.867921472f, 0.49670139f)};
  const Frame<float> at_b{.origin = F(-21.8215256f, 18.9755669f),
                          .along = F(0.867921472f, -0.49670139f)};
  REQUIRE(a.outline.size() * b.outline.size() >= BothWays<float>::kManyPairs);
  const auto bounds_a = Bounds<float>::of(a), bounds_b = Bounds<float>::of(b);
  for (const float enough : {0.f, 0.01f, float(kInfinity)}) {
    const float gap = espp::linkage::gap(a, at_a, bounds_a, b, at_b, bounds_b, enough);
    CHECK(gap < -0.0001f); // (it rounds by 0.00002)
    CHECK(gap > -0.0004f);
  }
  // nor when one of them is not convex, which has only its hull to go by
  Part<float> hollow = a;
  hollow.outline[4] = F(143.f, 0.3f);
  const auto bounds = Bounds<float>::of(hollow);
  REQUIRE(!bounds.convex);
  CHECK(espp::linkage::gap(hollow, at_a, bounds, b, at_b, bounds_b, 0.f) < 0);
}

TEST_CASE("parts of many corners: checks and moves as with every pair of edges looked at") {
  // the same limit twice: as a Clearance, and as a function that measures it the long way
  const auto five = stem();
  std::mt19937 random(22);
  std::uniform_real_distribution<double> u(-1, 1);
  int allowed = 0, stopped = 0, returning = 0;
  for (int n = 0; n < 24; n++) {
    const auto shape = [&](Body body, const V &middle, double size) {
      Part<double> part{.body = body, .radius = 0.005 * std::abs(u(random))};
      const size_t corners = 7 + random() % 12;
      const double wide = size * (1 + 0.5 * u(random)), high = size * (1 + 0.5 * u(random));
      for (size_t i = 0; i < corners; i++) {
        const double angle = deg(360.0 * i / corners);
        part.outline.push_back(middle + V(wide * std::cos(angle), high * std::sin(angle)));
      }
      return part;
    };
    const auto a = shape(n % 2 ? Body::ProximalA : Body::Tool, V(0.05, 0), 0.04);
    const auto b = shape(Body::Ground, V(0.15 + 0.2 * u(random), 0.25 + 0.15 * u(random)), 0.08);
    const auto bounds_a = Bounds<double>::of(a), bounds_b = Bounds<double>::of(b);
    const SeatSpace places(five, {});
    const auto the_long_way = [&](const Five::Pose &pose) {
      V axis;
      return BothWays<double>(a, bounds_a, b, bounds_b, kInfinity, 1e-13, axis)
          .measure(places.frame(pose, a.body), places.frame(pose, b.body));
    };
    const double keep = 0.03 * std::abs(u(random));
    const V error = n % 3 ? V(0, 0) : V(0.01, 0.01);
    const SeatSpace quick(
        five,
        {.limits = {{.name = "quick", .rule = Clearance<double>{.a = a, .b = b}, .keep = keep}},
         .joint_error = error});
    const SeatSpace slow(
        five, {.limits = {{.name = "slow", .rule = SeatSpace::Custom(the_long_way), .keep = keep}},
               .joint_error = error});
    REQUIRE(quick.is_valid());
    REQUIRE(slow.is_valid());
    for (int k = 0; k < 12; k++) {
      const V from(0.1 + 0.25 * u(random), 0.3 + 0.25 * u(random)),
          to(0.1 + 0.25 * u(random), 0.3 + 0.25 * u(random));
      const auto start = five.inverse(from);
      if (!start)
        continue;
      CAPTURE(n);
      CAPTURE(k);
      const auto here = quick.check(*start), there = slow.check(*start);
      CHECK(here.reason == there.reason);
      CHECK(std::abs(here.margin - there.margin) < 1e-9);
      const auto way = quick.check_line(*start, to), long_way = slow.check_line(*start, to);
      CHECK(way.check.reason == long_way.check.reason);
      CHECK(way.fraction == doctest::Approx(long_way.fraction).epsilon(1e-6));
      allowed += way.ok() && here.ok();
      stopped += !way.ok() && way.fraction > 0;
      returning += !here.ok() && way.fraction > 0;
    }
  }
  CHECK(allowed > 10);
  CHECK(stopped > 5);
  CHECK(returning > 2);
}

TEST_CASE("gap, in float: parts drawn far from the origin are as deep in each other as they are") {
  // collision knows less there than a workspace allows for
  using F = espp::Vector2d<float>;
  const Part<float> ground{.outline = {F(10.051f, 0.045f), F(10.024f, 0.124f), F(9.982f, 0.13f),
                                       F(9.952f, 0.06f), F(9.949f, -0.045f), F(9.976f, -0.124f),
                                       F(10.018f, -0.13f), F(10.048f, -0.06f)}};
  const Part<float> tool{.body = Body::Tool,
                         .outline = {F(0.085f, -0.053f), F(0.088f, 0.047f), F(0.003f, 0.1f),
                                     F(-0.085f, 0.053f), F(-0.088f, -0.047f), F(-0.003f, -0.1f)}};
  REQUIRE(ground.outline.size() * tool.outline.size() >= BothWays<float>::kManyPairs);
  const Frame<float> at{.origin = F(9.879f, -0.088f)};
  CHECK(std::abs(espp::linkage::gap(ground, {}, tool, at) + 0.0178778f) < 2e-6f);
  CHECK(std::abs(espp::linkage::gap(tool, at, ground, {}) + 0.0178778f) < 2e-6f);
}

TEST_CASE("gap: a frame that is not quite a turn is allowed for with many corners as with few") {
  // up to 0.5 mm for each metre, which is more than collision takes
  const auto round = [](Body body, size_t corners) {
    Part<double> part{.body = body};
    for (size_t i = 0; i < corners; i++) {
      const double angle = deg(360.0 * i / corners);
      part.outline.push_back(V(0.1 * std::cos(angle), 0.1 * std::sin(angle)));
    }
    return part;
  };
  for (const double stretched : {1.0, 1.00015, 0.99985, 1.0004}) {
    const Frame<double> at_a{.along = V(stretched, 0)}, at_b = placed(0.25, 0);
    const double few = gap_of(round(Body::Ground, 4), at_a, round(Body::Tool, 4), at_b);
    const double many = gap_of(round(Body::Ground, 40), at_a, round(Body::Tool, 40), at_b);
    CHECK(few == doctest::Approx(0.05).epsilon(0.001));
    CHECK(many == doctest::Approx(few));
  }
}

TEST_CASE("found outside a limit, in float and far from the origin: no further in, but out") {
  // The machine of the seat, and the plane drawn from nearby to 100 times its size away. The
  // judge is the same workspace in double.
  using FiveF = FiveBar<float>;
  using F = espp::Vector2d<float>;
  std::mt19937 random(24);
  std::uniform_real_distribution<double> u(-1, 1);
  const double size = 1.12, allowed = 256 * double(std::numeric_limits<float>::epsilon()) * size;
  int moved = 0, out = 0, refused = 0, on_limit = 0, wrong_side = 0;
  double off = 0, further_in = 0;
  for (int n = 0; n < 240; n++) {
    const double far = std::array{0.0, 2.0, 10.0, 100.0}[n % 4] * size, to = 3.2 * u(random);
    const FiveF five({.pivot_a = F(float(far * std::cos(to)), float(far * std::sin(to))),
                      .pivot_b = F(float(far * std::cos(to) + 0.17), float(far * std::sin(to))),
                      .proximal_a = 0.31f,
                      .distal_a = 0.17f,
                      .proximal_b = 0.27f,
                      .distal_b = 0.27f,
                      .tool = F(0.1f, 0)});
    const V pivot(five.config().pivot_a.x(), five.config().pivot_a.y());
    const V middle = pivot + V(0.1 + 0.1 * u(random), 0.35 + 0.1 * u(random));
    const auto shape = [&](Body body, const V &centre) {
      Part<float> part{.body = body};
      const size_t corners = 7 + random() % 14;
      const double wide = 0.08 + 0.04 * u(random), high = 0.08 + 0.04 * u(random);
      for (size_t i = 0; i < corners; i++) {
        const double angle = deg(360.0 * i / corners);
        part.outline.push_back(F(float(centre.x() + wide * std::cos(angle)),
                                 float(centre.y() + high * std::sin(angle))));
      }
      return part;
    };
    auto a = shape(Body::Ground, middle + V(0.1, 0.05)), b = shape(Body::Tool, V(0, 0));
    if (n % 8 < 4)
      std::swap(a, b);
    const Workspace<FiveF> space(
        five, {.limits = {{.name = "x", .rule = Clearance<float>{.a = a, .b = b}, .keep = 0.03f}}});
    REQUIRE(space.is_valid());
    const Five exact(five.config().cast<double>());
    const SeatSpace judge(exact, space.config().cast<Five>());
    const auto true_margin = [&](const F &tool) {
      const auto pose = exact.inverse(V(tool.x(), tool.y()));
      return pose ? judge.margin(0, *pose) : kNan;
    };
    for (int k = 0; k < 25; k++) {
      const auto start =
          five.inverse(F(float(middle.x() + 0.1 * u(random)), float(middle.y() + 0.1 * u(random))));
      if (!start)
        continue;
      const double margin = true_margin(start->tool);
      if (!(margin < 0.05)) // further off it need not be exact
        continue;
      off = std::max(off, std::abs(double(space.margin(0, *start)) - margin));
      if (margin > 0) {
        on_limit++;
        wrong_side += !space.check(*start).ok();
      }
      if (margin > -0.0001)
        continue;
      for (int i = 0; i < 12; i++) {
        const double length = i % 2 ? 0.03 : 0.0002, angle = deg(30 * i + 7);
        const F end(float(start->tool.x() + length * std::cos(angle)),
                    float(start->tool.y() + length * std::sin(angle)));
        const auto move = space.check_line(*start, end);
        const double after = true_margin(move.pose.tool);
        if (move.fraction > 0) {
          moved++;
          further_in = std::max(further_in, margin - after);
        }
        // a way that leads out from its first step on is let go
        const auto judged = judge.check_line(*exact.inverse(V(start->tool.x(), start->tool.y())),
                                             V(end.x(), end.y()));
        if (judged.ok() && true_margin(end) > margin + 1e-4) {
          out++;
          refused += !move.ok();
        }
      }
    }
  }
  CHECK(moved > 1000);
  CHECK(out > 1000);
  CHECK(on_limit > 50);
  CHECK(off < allowed / 4); // and most of that is the solver's and the coordinates'
  CHECK(further_in < 1.5 * allowed);
  CHECK(refused == 0);
  CHECK(wrong_side == 0);
}

TEST_CASE("in float: how far a part is into a wide floor") {
  // whichever goes first, collision has large corners to round by
  const auto five = stem();
  const FiveBar<float> narrow(five.config().cast<float>());
  const double allowed = 256 * double(std::numeric_limits<float>::epsilon()) * 1.12;
  std::mt19937 random(25);
  std::uniform_real_distribution<double> u(-1, 1);
  double off = 0;
  for (int n = 0; n < 1500; n++) {
    const size_t corners = 12 + random() % 13;
    const double wide = 0.055 + 0.025 * u(random), high = 0.055 + 0.025 * u(random);
    const V along(std::cos(u(random)), std::sin(u(random)));
    Part<double> foot{.body = Body::Tool};
    for (size_t i = 0; i < corners; i++) {
      const double angle = deg(360.0 * i / corners);
      foot.outline.push_back(along.normalized() * (wide * std::cos(angle)) +
                             along.normalized().perpendicular() * (high * std::sin(angle)));
    }
    const Part<double> floor{.outline = rectangle(-50, -0.3, 50, 0.2)};
    const SeatSpace judge(five, {.limits = {{.name = "floor",
                                             .rule = Clearance<double>{.a = floor, .b = foot},
                                             .keep = 0.01}}});
    const Workspace<FiveBar<float>> space(narrow, judge.config().cast<FiveBar<float>>());
    REQUIRE(space.is_valid());
    const auto pose = narrow.inverse(
        espp::Vector2d<float>(float(0.1 + 0.05 * u(random)), float(0.24 + 0.04 * u(random))));
    REQUIRE(pose);
    const auto truly = five.inverse(V(pose->tool.x(), pose->tool.y()));
    REQUIRE(truly);
    off = std::max(off, std::abs(double(space.margin(0, *pose)) - judge.margin(0, *truly)));
  }
  CHECK(off < allowed / 4);
}

TEST_CASE("a part with dents that do not count slides along another as a straight one does") {
  // by its hull or by its edges, but not by turns: 0.001 mm deeper by one than by the other is no
  // further in
  const auto five = stem();
  const auto home = five.inverse(V(0.1, 0.3));
  REQUIRE(home);
  const double x = home->tool.x(), y = home->tool.y();
  for (const double dent : {0.0, 1e-7, 1e-6}) {
    const Part<double> seat{.body = Body::Tool,
                            .outline = {V(-0.1, 0), V(-0.05, dent), V(0.05, dent), V(0.1, 0),
                                        V(0.1, 0.05), V(0.05, 0.05), V(0, 0.05), V(-0.05, 0.05),
                                        V(-0.1, 0.05)}};
    const Part<double> post{.outline = {V(x - 0.01, y - 0.1), V(x + 0.01, y - 0.1),
                                        V(x + 0.01, y - 0.05), V(x + 0.01, y), V(x - 0.01, y),
                                        V(x - 0.01, y - 0.05)}};
    REQUIRE(Bounds<double>::of(seat).convex);
    const SeatSpace space(
        five, {.limits = {
                   {.name = "x", .rule = Clearance<double>{.a = seat, .b = post}, .keep = 0.005}}});
    for (const V &way : {V(0.03, 0), V(-0.03, 0), V(0.03, 1e-6), V(0, 5e-7), V(0, 0.03)}) {
      CAPTURE(dent);
      CAPTURE(way.x());
      CAPTURE(way.y());
      CHECK(space.check_line(*home, home->tool + way).ok());
    }
  }
}

TEST_CASE("the joint error: the poses looked at are the ones at those angles") {
  // a limit of your own sees each pose whole, with the angles that nothing else needs
  std::vector<Five::Pose> seen;
  seen.reserve(20000);
  const auto five = stem();
  const auto same = [](const auto &a, const auto &b) {
    return a.q.distance(b.q) < 1e-9 && a.knee_a.distance(b.knee_a) < 1e-9 &&
           a.knee_b.distance(b.knee_b) < 1e-9 && a.joint.distance(b.joint) < 1e-9 &&
           a.tool.distance(b.tool) < 1e-9 && std::abs(a.knee_angle_a - b.knee_angle_a) < 1e-9 &&
           std::abs(a.knee_angle_b - b.knee_angle_b) < 1e-9;
  };
  const auto home = five.inverse(V(0.066, 0.300));
  REQUIRE(home);
  for (const V error : {V(0, 0), V(0.02, 0), V(0, 0.03), V(0.02, 0.03)}) {
    const SeatSpace space(
        five, {.limits = {{.name = "look", .rule = SeatSpace::Custom([&](const Five::Pose &p) {
                                             seen.push_back(p);
                                             return 1.0;
                                           })}},
               .joint_error = error});
    REQUIRE(space.is_valid());
    const size_t each = (error.x() > 0 ? 3 : 1) * (error.y() > 0 ? 3 : 1);
    const auto all_there = [&](const Five::Pose &pose, size_t from) {
      REQUIRE(seen.size() >= from + each);
      for (const double a : {-error.x(), 0.0, error.x()}) {
        for (const double b : {-error.y(), 0.0, error.y()}) {
          const auto expected = five.forward(pose.q + V(a, b));
          REQUIRE(expected);
          CHECK(std::any_of(seen.begin() + long(from), seen.begin() + long(from + each),
                            [&](const auto &p) { return same(p, *expected); }));
        }
      }
    };
    seen.clear();
    CHECK(space.check(*home).ok());
    CHECK(seen.size() == each);
    all_there(*home, 0);
    // on a move the first of each set is the one commanded
    const auto high = five.inverse(V(0.12, 0.45));
    REQUIRE(high);
    for (const bool line : {true, false}) {
      seen.clear();
      const auto move = line ? space.check_line(*home, high->tool) : space.check_move(*home, *high);
      CHECK(move.ok());
      REQUIRE(seen.size() % each == 0);
      for (size_t i = 0; i < seen.size(); i += each)
        all_there(seen[i], i);
      // and the pose it ends in is whole too
      CHECK(same(move.pose, *five.forward(move.pose.q)));
      CHECK(move.pose.tool.distance(high->tool) < 1e-9);
    }
    // so is that of a move stopped on the way, or one whose limits need no angles
    const SeatSpace walled(
        five, {.limits = {{.name = "wall",
                           .rule = PointRegion<double>{.outline = rectangle(-1, -1, 1, 0.36)}}},
               .joint_error = error});
    const auto stopped = walled.check_line(*home, V(0.12, 0.45));
    CHECK_FALSE(stopped.ok());
    CHECK(stopped.fraction > 0);
    CHECK(same(stopped.pose, *five.forward(stopped.pose.q)));
    CHECK(same(*walled.inverse(V(0.1, 0.3)), *five.inverse(V(0.1, 0.3))));
  }
  // and a four-bar's
  const Four four(golden_four_bar::corner().config);
  std::vector<Four::Pose> crank;
  const CornerSpace corner(
      four, {.limits = {{.name = "look", .rule = CornerSpace::Custom([&](const Four::Pose &p) {
                                           crank.push_back(p);
                                           return 1.0;
                                         })}},
             .joint_error = 0.02});
  REQUIRE(corner.is_valid());
  const auto level = four.forward(golden_four_bar::corner().poses[0].q);
  REQUIRE(level);
  CHECK(corner.check(*level).ok());
  CHECK(crank.size() == 3);
  const auto move = corner.check_move(*level, *four.forward(level->q + 0.1));
  CHECK(move.ok());
  for (const auto &p : crank) {
    const auto expected = four.forward(p.q);
    REQUIRE(expected);
    CHECK(p.joint.distance(expected->joint) < 1e-9);
    CHECK(p.tool.distance(expected->tool) < 1e-9);
    CHECK(p.coupler_angle == doctest::Approx(expected->coupler_angle));
    CHECK(p.rocker_angle == doctest::Approx(expected->rocker_angle));
  }
}

TEST_CASE("the linkage's stops: the quick look and the angle agree") {
  std::mt19937 random(13);
  std::uniform_real_distribution<double> u(-1, 1);
  const auto free = stem();
  int in = 0, out = 0, close = 0;
  for (int n = 0; n < 3000; n++) {
    const auto pose = free.inverse(V(0.12 + 0.15 * u(random), 0.35 + 0.15 * u(random)));
    if (!pose)
      continue;
    // from a stop with hardly any travel to one of nearly a whole turn, sometimes with
    // an end of it right by the pose, and any number of turns on
    const auto range = [&](double angle) {
      const double width = std::pow(10, -3 + 3.75 * std::abs(u(random)));
      const double min =
          random() % 2 ? angle + (random() % 2 ? 0 : -width) + 1e-5 * u(random) : 3 * u(random);
      const double turns = 2 * std::numbers::pi * double(int(random() % 5) - 2);
      return AngleRange<double>{min + turns, min + turns + std::min(width, 6.2)};
    };
    auto config = free.config();
    if (n % 3 != 0)
      config.knee_a = range(pose->knee_angle_a);
    if (n % 3 != 1)
      config.knee_b = range(pose->knee_angle_b);
    double depth = kInfinity;
    if (config.knee_a)
      depth = std::min(depth, config.knee_a->depth(pose->knee_angle_a));
    if (config.knee_b)
      depth = std::min(depth, config.knee_b->depth(pose->knee_angle_b));
    if (std::abs(depth) < 1e-10)
      continue;
    const auto check = SeatSpace(Five(config), {}).check(*pose);
    CHECK(check.ok() == (depth > 0));
    if (depth < 0) {
      CHECK(check.reason == SeatReason::Stops);
      CHECK(check.margin == doctest::Approx(depth));
    }
    in += depth > 0;
    out += depth < 0;
    close += std::abs(depth) < 1e-4;
  }
  CHECK(in > 300);
  CHECK(out > 300);
  CHECK(close > 300);
}

TEST_CASE("the linkage's stops are at the angles its points make, not what a pose says") {
  auto config = golden_five_bar::stem_seat().config;
  const auto pose = Five(config).inverse(V(0.12, 0.35));
  REQUIRE(pose);
  for (const double inside : {0.0004, -0.0004}) {
    config.knee_a = AngleRange<double>{pose->knee_angle_a - inside, pose->knee_angle_a + 1};
    const Five five(config);
    for (const double says : {-0.001, 0.0, 0.001}) { // near enough to be the same pose
      auto stated = *pose;
      stated.knee_angle_a += says;
      REQUIRE(five.matches(stated));
      const auto check = SeatSpace(five, {}).check(stated);
      CHECK(check.ok() == (inside > 0));
      if (!check.ok())
        CHECK(check.margin == doctest::Approx(inside));
    }
  }
}

TEST_CASE("any unit of length gives the same answers, in float") {
  // metres, millimetres, and up to where a float can still multiply four of them
  std::vector<int> answers;
  int refused = 0;
  for (const double unit : {1.0, 1e-4, 1e-2, 1e3, 3e5}) {
    const auto scaled = [&](std::vector<V> outline) {
      std::transform(outline.begin(), outline.end(), outline.begin(),
                     [&](const V &p) { return p * unit; });
      return outline;
    };
    auto c = golden_five_bar::stem_seat().config;
    for (V *v : {&c.pivot_a, &c.pivot_b, &c.tool})
      *v = *v * unit;
    for (double *length : {&c.proximal_a, &c.distal_a, &c.proximal_b, &c.distal_b})
      *length *= unit;
    auto limits = pin_limits();
    limits.push_back({.name = "region",
                      .rule = PointRegion<double>{.outline = scaled(stem_range::tool_outline())},
                      .keep = 0.005 * unit});
    limits.push_back(
        {.name = "bracket",
         .rule = Clearance<double>{{.body = Body::DistalA,
                                    .outline = scaled({V(0, 0), V(0.27, 0)}),
                                    .radius = .015 * unit},
                                   {.outline = scaled(rectangle(0.02, 0.10, 0.10, 0.20))}}});
    const FiveBar<float> five(c.cast<float>());
    const Workspace<FiveBar<float>> space(
        five,
        SeatSpace::Config{.limits = limits, .joint_error = V(0.01, 0.01)}.cast<FiveBar<float>>());
    REQUIRE(space.is_valid());
    std::vector<int> these;
    for (double x = -0.0512; x < 0.3; x += 0.0131) {
      for (double y = 0.2017; y < 0.58; y += 0.0131) {
        const auto pose = five.inverse(espp::Vector2d<float>(float(x * unit), float(y * unit)));
        const auto check = pose ? space.check(*pose) : Workspace<FiveBar<float>>::Check{};
        these.push_back(int(check.reason) * 10 + int(check.limit));
        refused += !check.ok();
      }
    }
    if (answers.empty())
      answers = these;
    CHECK(these == answers);
  }
  CHECK(refused > 1000);
  // and further than that it is refused, not worked out wrong
  for (const double unit : {1e-6, 1e7}) {
    const Five five({.pivot_b = V(unit, 0),
                     .proximal_a = unit,
                     .distal_a = unit,
                     .proximal_b = unit,
                     .distal_b = unit});
    const Workspace<FiveBar<float>> space(FiveBar<float>(five.config().cast<float>()), {});
    CHECK_FALSE(space.is_valid());
    CHECK(space.problem() == "the linkage's size, in its unit of length");
    CHECK(SeatSpace(five, {}).is_valid()); // a double goes a lot further
  }
}

TEST_CASE("a line to where the tool is already holds it there") {
  const auto five = stem();
  auto careful = stem_config();
  careful.joint_error = V(deg(1), deg(1));
  int held = 0;
  for (const auto &space : {SeatSpace(five, stem_config()), SeatSpace(five, careful)}) {
    for (double x = -0.15; x < 0.4; x += 0.0117) {
      for (double y = 0.05; y < 0.62; y += 0.0117) {
        const auto pose = five.inverse(V(x, y));
        if (!pose)
          continue;
        // beside a singular pose as well, where solving for it again would turn the joints
        const auto stay = space.check_line(*pose, pose->tool);
        CHECK(stay.ok());
        CHECK(stay.inside == space.check(*pose).ok());
        CHECK(stay.pose.tool == pose->tool);
        CHECK(std::abs(std::remainder(stay.pose.q.x() - pose->q.x(), deg(360))) < 1e-12);
        CHECK(std::abs(std::remainder(stay.pose.q.y() - pose->q.y(), deg(360))) < 1e-12);
        held += !stay.inside;
      }
    }
  }
  CHECK(held > 1000);
}

// --- found by a review: what it takes to keep a promise ----------------------

TEST_CASE("a move with a joint error: none of the poses goes further than a step at once") {
  // one of them can be much nearer to a singular pose than the one commanded, and cross
  // a zone while that hardly moves
  const auto five = stem();
  const auto from = five.forward(V(-1.48, -0.471)), to = five.forward(V(-1.481, -0.445));
  REQUIRE(from);
  REQUIRE(to);
  const SeatSpace zone(
      five, {.limits = {{.name = "post",
                         .rule = PointRegion<double>{.outline = {V(.2762, -.2018), V(.2715, -.1913),
                                                                 V(.261, -.196), V(.2657, -.2065)},
                                                     .keep_out = true},
                         .keep = 0.0049}},
             .joint_error = V(0.0175, 0.0175)});
  REQUIRE(zone.is_valid());
  REQUIRE(zone.check(*from).ok());
  REQUIRE(zone.check(*to).ok());
  CHECK_FALSE(zone.check(*five.forward(V(-1.48096, -0.446125))).ok()); // on the way
  const auto across = zone.check_move(*from, *to);
  CHECK_FALSE(across.ok());
  CHECK(across.check.reason == SeatReason::Limit);

  // so for any linkage: watch every pose that is looked at
  std::mt19937 random(21);
  std::uniform_real_distribution<double> u(0, 1);
  int moves = 0, singular = 0;
  for (int n = 0; n < 8000; n++) {
    const Five any({.pivot_b = V(0.1 + 0.3 * u(random), 0),
                    .proximal_a = 0.1 + 0.3 * u(random),
                    .distal_a = 0.1 + 0.4 * u(random),
                    .proximal_b = 0.1 + 0.3 * u(random),
                    .distal_b = 0.1 + 0.4 * u(random),
                    .tool = V(0.2 * u(random), 0.1 * u(random)),
                    .closure = n % 2 ? Side::Left : Side::Right});
    const auto start = any.forward(V(6 * u(random) - 3, 6 * u(random) - 3));
    if (!start)
      continue;
    const auto end = any.forward(start->q + V(0.06 * u(random) - 0.03, 0.06 * u(random) - 0.03));
    if (!end)
      continue;
    std::vector<Five::Pose> last, now;
    double furthest = 0;
    const size_t each = n % 3 == 0 ? 3 : 9;
    const SeatSpace watched(
        any, {.limits = {{.name = "watch", .rule = SeatSpace::Custom([&](const Five::Pose &p) {
                                             now.push_back(p);
                                             if (now.size() == each) {
                                               for (size_t i = 0; i < last.size(); i++) {
                                                 furthest = std::max(
                                                     {furthest, now[i].tool.distance(last[i].tool),
                                                      now[i].joint.distance(last[i].joint)});
                                               }
                                               last.swap(now);
                                               now.clear();
                                             }
                                             return 1.0;
                                           })}},
              .joint_error = V(0.02, each == 3 ? 0 : 0.02)});
    const auto &c = any.config();
    const double size = c.proximal_a + c.distal_a + c.proximal_b + c.distal_b + c.tool.magnitude();
    for (const bool line : {false, true}) {
      last.clear();
      now.clear();
      furthest = 0;
      // (where some of them do not close there is no telling which is which)
      const auto move =
          line ? watched.check_line(*start, end->tool) : watched.check_move(*start, *end);
      if (move.check.reason == SeatReason::NoPose || !move.inside)
        continue;
      moves++;
      singular += any.singularity(*start).parallel < 0.3;
      CHECK(furthest <= watched.config().max_step * size * (1 + 1e-9));
    }
  }
  CHECK(moves > 2000);
  CHECK(singular > 50);
}

TEST_CASE("found in a part that is not convex: no move, but as convex pieces a way out") {
  // how deep it was measured to be got less while the two went further into each other
  const Four four({.pivot_b = V(0.5, 0), .crank = 0.2, .coupler = 0.5, .rocker = 0.4});
  const auto from = four.forward(1.03), further_in = four.forward(0.95);
  REQUIRE(from);
  REQUIRE(further_in);
  const Part<double> ground{.outline = {V(-.24, .2), V(.11, .16), V(-.42, .06)}};
  const auto on_crank = [](std::vector<V> outline) {
    return Part<double>{.body = Body::Crank, .outline = std::move(outline)};
  };
  const CornerSpace whole(
      four,
      {.limits = {{.name = "whole",
                   .rule = Clearance<double>{
                       on_crank({V(-.57, .05), V(-.08, .08), V(.4, 0), V(-.06, .51)}), ground}}}});
  REQUIRE(whole.is_valid());
  CHECK(whole.margin(0, *from) == -kInfinity);
  for (double q = 0; q < 2; q += 0.05) {
    if (const auto to = four.forward(q))
      CHECK_FALSE(whole.check_move(*from, *to).ok());
  }
  CHECK_FALSE(whole.check_move(*from, *further_in).ok());

  // a hook on the crank whose tip is 5 mm in a block ahead of it, whole and in two pieces
  const auto block = Part<double>::from_drawing(Body::Ground, {}, [&] {
    auto corners = rectangle(0.1, 0.075, 0.25, 0.2); // seen from the crank
    for (auto &corner : corners)
      corner = whole.frame(*from, Body::Crank).to_plane(corner);
    return corners;
  }());
  const CornerSpace hook(
      four, {.limits = {{.name = "hook",
                         .rule = Clearance<double>{on_crank({V(0, -.01), V(.2, -.01), V(.2, .08),
                                                             V(.18, .08), V(.18, .01), V(0, .01)}),
                                                   block}}}});
  const CornerSpace pieces(
      four,
      {.limits = {{.name = "shank",
                   .rule = Clearance<double>{on_crank(rectangle(0, -.01, .2, .01)), block}},
                  {.name = "tip",
                   .rule = Clearance<double>{on_crank(rectangle(.18, -.01, .2, .08)), block}}}});
  REQUIRE(hook.is_valid());
  REQUIRE(pieces.is_valid());
  CHECK(hook.margin(0, *from) == -kInfinity);
  CHECK(pieces.margin(1, *from) == doctest::Approx(-0.005));
  const auto back = four.forward(0.8), on = four.forward(1.05);
  REQUIRE(back);
  REQUIRE(on);
  CHECK_FALSE(hook.check_move(*from, *back).ok());
  const auto out = pieces.check_move(*from, *back);
  CHECK(out.ok());
  CHECK_FALSE(out.inside);
  CHECK(pieces.check(out.pose).ok());
  CHECK_FALSE(pieces.check_move(*from, *on).ok());
}

TEST_CASE("float: resting on a part that is not convex, and a little in or off it") {
  // the gap is what it measures, until there is no telling
  using F = espp::Vector2d<float>;
  const Part<float> notched{.outline = {F(-0.1f, -0.05f), F(0.1f, -0.05f), F(0.1f, 0.05f),
                                        F(0.02f, 0.05f), F(0, 0.03f), F(-0.02f, 0.05f),
                                        F(-0.1f, 0.05f)}};
  const Part<float> foot{.outline = {F(0.05f, 0), F(0.06f, 0.01f), F(0.05f, 0.02f)}};
  REQUIRE_FALSE(Bounds<float>::of(notched).convex);
  for (const float origin : {0.0f, 10.0f}) {
    for (const float in : {-4e-5f, -1e-5f, 0.0f, 5e-6f}) {
      const Frame<float> at{.origin = F(origin, origin)},
          on{.origin = F(origin, origin + 0.05f - in)};
      // (the foot's corner is over the notched part's top)
      const float gap = espp::linkage::gap(notched, at, foot, on);
      const float placed = (on.origin.y() - at.origin.y()) - 0.05f; // as float has it
      CAPTURE(origin);
      CAPTURE(in);
      CHECK(std::abs(gap - placed) < 1e-7f + 2 * std::numeric_limits<float>::epsilon() * origin);
    }
    const Frame<float> at{.origin = F(origin, origin)}, deep{.origin = F(origin, origin + 0.049f)};
    CHECK(espp::linkage::gap(notched, at, foot, deep) == -std::numeric_limits<float>::infinity());
  }
}

TEST_CASE("a pose of the joint error that closes only on the way still has to say how far") {
  // it was nowhere, so wherever it turns up is nearer in; but not where there is no
  // telling how far out that is
  const auto five = stem();
  const auto edge = SeatSpace(five, {}).check_line(*five.inverse(V(0.066, 0.4)), V(0.066, 0.6));
  const auto away = five.inverse(V(0.066, 0.45));
  REQUIRE(away);
  const V error(deg(1.5), 0);
  const bool further = !five.forward(edge.pose.q + error);
  REQUIRE(further != !five.forward(edge.pose.q - error)); // one of the two does not close
  const V missing = further ? error : -error;
  for (const double says : {1.0, -1.0, kNan}) {
    V commanded = edge.pose.q;
    int turned_up = 0;
    const SeatSpace space(
        five, {.limits = {{.name = "there", .rule = SeatSpace::Custom([&](const Five::Pose &p) {
                                              if (p.q.distance(commanded) < deg(0.7))
                                                commanded = p.q;
                                              const bool it =
                                                  p.q.distance(commanded + missing) < deg(0.7);
                                              turned_up += it;
                                              return it ? says : 1.0;
                                            })}},
               .joint_error = error});
    REQUIRE(space.is_valid());
    const auto move = space.check_move(edge.pose, *away);
    CHECK(turned_up > 0);
    CHECK_FALSE(move.inside);
    CHECK(move.ok() == !std::isnan(says));
    if (std::isnan(says)) {
      CHECK(move.check.reason == SeatReason::Limit);
      CHECK(move.check.margin == 0);
      CHECK(turned_up == 1);
    }
  }
}

TEST_CASE("float: how far in counts as touching does not grow with the parts, or the distance") {
  using FiveF = FiveBar<float>;
  using F = espp::Vector2d<float>;
  for (const double origin : {0.0, 20.0, 100.0}) {
    auto config = golden_five_bar::stem_seat().config;
    config.pivot_a = config.pivot_a + V(origin, 0);
    config.pivot_b = config.pivot_b + V(origin, 0);
    const FiveF five(config.cast<float>());
    const auto &c = five.config();
    const float size = c.proximal_a + c.distal_a + c.proximal_b + c.distal_b + c.tool.magnitude();
    const float documented = 256 * std::numeric_limits<float>::epsilon() * size;
    const auto pose = five.inverse(F(float(origin + 0.12), 0.35f));
    REQUIRE(pose);
    for (const float wall : {0.2f, 20.0f}) {
      for (const float in : {-3.0f, -2.0f, -0.25f, 0.25f, 2.0f, 3.0f}) {
        // a pin on the tool, this far in a wall (< 0: off it)
        const float side = pose->tool.x() + in * documented, up = pose->tool.y();
        const Workspace<FiveF> space(
            five,
            {.limits = {{.name = "wall",
                         .rule = Clearance<float>{
                             {.body = Body::Tool, .outline = {F(0, 0)}},
                             {.outline = {F(side - wall, up - wall), F(side, up - wall),
                                          F(side, up + wall), F(side - wall, up + wall)}}}}}});
        REQUIRE(space.is_valid());
        CAPTURE(origin);
        CAPTURE(wall);
        CAPTURE(in);
        CHECK(space.check(*pose).ok() == (in < 1));
        CHECK(std::abs(space.margin(0, *pose) + in * documented) < 0.5f * documented);
      }
    }
  }
}

TEST_CASE("Part::from_drawing: a corner along a straight side does not make it hollow") {
  // a plate with a corner halfway along each side, drawn a long way from the origin
  std::mt19937 random(22);
  std::uniform_real_distribution<double> u(0, 1);
  const auto plates = [&]<typename T>(T) {
    using Vec = espp::Vector2d<T>;
    for (int n = 0; n < 2000; n++) {
      const double far = std::pow(10, 2 * u(random)), turn = n % 4 ? 6.3 * u(random) : 0;
      const V at(far, -far * u(random)), x = V(std::cos(turn), std::sin(turn)) * 0.02;
      std::vector<Vec> drawn;
      for (const V &c :
           {V(0, 0), V(.5, 0), V(1, 0), V(1, .5), V(1, 1), V(.5, 1), V(0, 1), V(0, .5)}) {
        const V p = at + x * c.x() + x.perpendicular() * c.y();
        drawn.push_back(Vec(T(p.x()), T(p.y())));
      }
      const double a = 6.3 * u(random);
      const Frame<T> frame{.origin = Vec(T(at.x() + 0.1), T(at.y())),
                           .along = Vec(T(std::cos(a)), T(std::sin(a)))};
      const auto part = Part<T>::from_drawing(Body::DistalA, frame, drawn);
      CHECK(part.is_valid());
      CHECK(part.outline.size() <= 8);
      CHECK(Bounds<T>::of(part).convex);
    }
  };
  plates(0.0);
  plates(0.0f);

  // corners rounded in fine steps, each all but in line with the next a long way out:
  // nothing of the part may get lost, or a post in it would be clear of it
  const auto rounded = [&]<typename T>(T, double far, double radius, int steps) {
    using Vec = espp::Vector2d<T>;
    const V at(far, -far / 2);
    std::vector<V> plate;
    for (int corner = 0; corner < 4; corner++) {
      const V centre((corner == 0 || corner == 3 ? 1 : -1) * (0.025 - radius),
                     (corner < 2 ? 1 : -1) * (0.025 - radius));
      for (int i = 0; i <= steps; i++) {
        const double a = std::numbers::pi / 2 * (corner + double(i) / steps);
        plate.push_back(centre + V(std::cos(a), std::sin(a)) * radius);
      }
    }
    std::vector<Vec> drawn(plate.size());
    std::transform(plate.begin(), plate.end(), drawn.begin(),
                   [&](const V &p) { return Vec(T(at.x() + p.x()), T(at.y() + p.y())); });
    const Frame<T> frame{.origin = Vec(T(at.x()), T(at.y()))};
    const auto part = Part<T>::from_drawing(Body::DistalA, frame, drawn);
    REQUIRE(part.is_valid());
    const auto bounds = Bounds<T>::of(part);
    CHECK(bounds.convex);
    const auto to_post = [&](const Vec &p) {
      const Part<T> post{.outline = {p}};
      return espp::linkage::gap(part, Frame<T>{}, bounds, post, Frame<T>{}, Bounds<T>::of(post));
    };
    // what the drawing's coordinates and the part's own round by, and what a post may be in by
    const T rounding = T(8) * std::numeric_limits<T>::epsilon() * T(far + 0.05);
    for (size_t i = 0; i < drawn.size(); i += 1 + drawn.size() / 40) {
      const Vec &p = drawn[i];
      CHECK(to_post(frame.to_body(p)) <= rounding);
      CHECK(to_post(frame.to_body(p) * T(0.96)) < T(-0.0004) + rounding); // about 1 mm in
    }
  };
  for (const double far : {0.0, 5.0, 20.0, 100.0}) {
    for (const double radius : {0.003, 0.02}) {
      for (const int steps : {16, 60}) {
        rounded(0.0f, far, radius, steps);
        rounded(0.0, far, radius, steps);
      }
    }
  }
  // nor does a small one on a long link, whose frame rounds once more the corners along
  // its sides
  for (int n = 0; n < 4000; n++) {
    using F = espp::Vector2d<float>;
    const double size = 0.003 + 0.002 * u(random), a = 6.3 * u(random), turn = 6.3 * u(random);
    std::vector<F> drawn;
    const auto corner = [&](double x, double y) {
      drawn.push_back(F(float(0.8 + size * (x * std::cos(turn) - y * std::sin(turn))),
                        float(0.6 + size * (x * std::sin(turn) + y * std::cos(turn)))));
    };
    for (int k = 0; k < 6; k++)
      corner(k / 6.0, 0);
    for (int k = 0; k < 6; k++)
      corner(1, k / 6.0);
    for (int k = 6; k > 0; k--)
      corner(k / 6.0, 1);
    for (int k = 6; k > 0; k--)
      corner(0, k / 6.0);
    const Frame<float> frame{.origin = F(0.2f, 0.3f),
                             .along = F(float(std::cos(a)), float(std::sin(a)))};
    const auto part = Part<float>::from_drawing(Body::DistalA, frame, drawn);
    REQUIRE(part.is_valid());
    CHECK(Bounds<float>::of(part).convex);
  }
  // nor does one in a file with 6 decimals, a side of any slope
  for (int n = 0; n < 2000; n++) {
    const double turn = 6.3 * u(random);
    const V x = V(std::cos(turn), std::sin(turn)) * 0.1;
    std::vector<V> outline;
    for (const V &c :
         {V(0, 0), V(.5, 0), V(1, 0), V(1, .3), V(1, 1), V(.7, 1), V(0, 1), V(0, .9)}) {
      const V p = x * c.x() + x.perpendicular() * c.y();
      outline.push_back(V(std::round(p.x() * 1e6) / 1e6, std::round(p.y() * 1e6) / 1e6));
    }
    auto dented = outline;
    dented[1] = dented[1] * 0.999 + dented[5] * 0.001; // but a dent of 0.1 mm does
    if (n % 2) {
      std::reverse(outline.begin(), outline.end());
      std::reverse(dented.begin(), dented.end());
    }
    CHECK(Bounds<double>::of(Part<double>{.outline = outline}).convex);
    CHECK_FALSE(Bounds<double>::of(Part<double>{.outline = dented}).convex);
  }
  // a hollow side in many short steps is hollow, though each is all but straight
  std::vector<V> bowl{V(1, 1), V(-1, 1)};
  for (int i = 0; i <= 2000; i++) {
    const double at = -1 + i / 1000.0;
    bowl.push_back(V(at, 0.02 * (1 - at * at)));
  }
  CHECK(Part<double>{.outline = bowl}.is_valid());
  CHECK_FALSE(Bounds<double>::of(Part<double>{.outline = bowl}).convex);
  // and so is one with a slit too narrow to be much of an area
  const Part<double> slit{
      .outline = {V(0, 0), V(1, 0), V(1, 1), V(0.500001, 1), V(0.5, 0.4), V(0.499999, 1), V(0, 1)}};
  CHECK(slit.is_valid());
  CHECK_FALSE(Bounds<double>::of(slit).convex);
  // the others stay, and so does one that is hollow on purpose
  const std::vector<V> hollow{V(0, 0), V(1, 0), V(1, 1), V(0.5, 0.999), V(0, 1)};
  CHECK(Part<double>::from_drawing(Body::Ground, {}, hollow).outline.size() == 5);
  CHECK_FALSE(Bounds<double>::of(Part<double>::from_drawing(Body::Ground, {}, hollow)).convex);
}

TEST_CASE("a line to the edge of the reach gets there, however fine the steps") {
  // the crank turns with the root of the way that is left, so the last steps are short
  const Five five({.pivot_b = V(0.2, 0),
                   .proximal_a = 0.3,
                   .distal_a = 0.3,
                   .proximal_b = 0.35,
                   .distal_b = 0.35,
                   .tool = V(0.05, 0)});
  for (const double max_step : {0.0043633231, 3e-4, 1e-4, 3e-5}) {
    CAPTURE(max_step);
    const SeatSpace space(five, {.max_step = max_step});
    int there = 0;
    for (double angle = 50; angle < 130; angle += 9) {
      CAPTURE(angle);
      const V way(std::cos(deg(angle)), std::sin(deg(angle)));
      const auto from = five.inverse(way * 0.62), to = five.inverse(way * 0.65); // arm A straight
      if (!from || !to)
        continue;
      there++;
      const auto move = space.check_line(*from, way * 0.65);
      CHECK(move.ok());
      CHECK(move.fraction == 1);
      CHECK(move.pose.tool.distance(way * 0.65) < 1e-9);
      // and past it is still past it
      CHECK_FALSE(space.check_line(*from, way * 0.651).ok());
    }
    CHECK(there > 3);
  }
}

TEST_CASE("holding torque: a strong joint does not loosen the limit of a weak one") {
  const auto five = stem();
  const auto pose = five.inverse(V(0.12, 0.35));
  REQUIRE(pose);
  const V load(0, 2000);
  const auto torque = five.joint_torques(*pose, load);
  REQUIRE(torque);
  for (const double spare : {-1e-9, 1e-9}) {
    const SeatSpace space(five,
                          {.limits = {{.name = "weak",
                                       .rule = HoldingTorque<double>{
                                           load, V(1e9, std::abs(torque->y()) * (1 + spare))}}}});
    REQUIRE(space.is_valid());
    CHECK(space.check(*pose).ok() == (spare > 0));
  }
}

TEST_CASE("a side of a line that has shrunk to a point is refused") {
  // crank A reaches pivot B, so the line from pivot B to knee A can have no length
  const Five five({.pivot_b = V(0.3, 0),
                   .proximal_a = 0.3,
                   .distal_a = 0.4,
                   .proximal_b = 0.2,
                   .distal_b = 0.4});
  for (const auto side : {Side::Left, Side::Right}) {
    const SeatSpace space(five, {.limits = {{.name = "side",
                                             .rule = PointSide<double>{.start = Point::PivotB,
                                                                       .end = Point::KneeA,
                                                                       .point = Point::Tool,
                                                                       .side = side}}}});
    REQUIRE(space.is_valid());
    int looked = 0;
    for (double b = -3; b < 3; b += 0.1) {
      const auto pose = five.forward(V(0, b));
      if (!pose)
        continue;
      looked++;
      CHECK(std::isnan(space.margin(0, *pose)));
      CHECK(space.check(*pose).reason == SeatReason::Limit);
      CHECK_FALSE(space.check_move(*pose, *pose).ok());
    }
    CHECK(looked > 5);
  }
}

TEST_CASE("a tool on a pin is that pin: a limit it cannot leave is none") {
  // on knee A it stays on the crank's line, and as good as on it
  for (const double off : {0.0, 1e-15}) {
    const Five five({.pivot_b = V(0.3, 0),
                     .proximal_a = 0.2,
                     .distal_a = 0.3,
                     .proximal_b = 0.2,
                     .distal_b = 0.25,
                     .tool = V(-0.3 + off, 0)});
    const auto wants = [&](Point start, Point end, Point point) {
      return SeatSpace(five,
                       {.limits = {{.name = "side", .rule = PointSide<double>{start, end, point}}}})
          .is_valid();
    };
    CHECK_FALSE(wants(Point::PivotA, Point::KneeA, Point::Tool));
    CHECK_FALSE(wants(Point::Tool, Point::PivotB, Point::KneeA));
    CHECK(wants(Point::PivotB, Point::KneeB, Point::Tool));
  }
  Four::Config config{.pivot_b = V(0.5, 0), .crank = 0.2, .coupler = 0.5, .rocker = 0.4};
  const auto wants = [&](Point start, Point end, Point point) {
    return CornerSpace(Four(config),
                       {.limits = {{.name = "side", .rule = PointSide<double>{start, end, point}}}})
        .is_valid();
  };
  config.tool_link = espp::linkage::Link::Coupler;
  config.tool = V(-0.5, 0); // on the crank's pin
  CHECK_FALSE(wants(Point::PivotA, Point::CrankPin, Point::Tool));
  CHECK(wants(Point::PivotA, Point::Tool, Point::Joint));
  config.tool_link = espp::linkage::Link::Rocker;
  config.tool = V(-0.4, 0); // on pivot B
  CHECK_FALSE(wants(Point::PivotA, Point::Tool, Point::PivotB));
  CHECK_FALSE(
      CornerSpace(Four(config),
                  {.limits = {{.name = "region",
                               .rule = PointRegion<double>{.outline = rectangle(0, 0, 1, 1)}}}})
          .is_valid());
  CHECK(wants(Point::PivotA, Point::CrankPin, Point::Tool));
  config.parallel_offset = V(0.1, 0.1); // and there with an offset, all the way round
  CHECK_FALSE(wants(Point::PivotA, Point::PivotB, Point::Tool));
  CHECK(wants(Point::PivotA, Point::CrankPin, Point::Tool));
  CHECK_FALSE(
      CornerSpace(Four(config),
                  {.limits = {{.name = "region",
                               .rule = PointRegion<double>{.outline = rectangle(0, 0, 1, 1)}}}})
          .is_valid());
  // a parallelogram's coupler does not turn, so neither does its tool about its ends
  auto parallel = Four::Config::parallelogram(V(0, 0), V(0.5, 0), 0.2, V(0.1, 0.1));
  parallel.parallel_offset = V(0.05, 0);
  const CornerSpace on_coupler(
      Four(parallel),
      {.limits = {{.name = "side",
                   .rule = PointSide<double>{Point::CrankPin, Point::Joint, Point::Tool}}}});
  CHECK_FALSE(on_coupler.is_valid());
  // but any other coupler does turn, and an offset does not
  auto turning = parallel;
  turning.rocker = 0.25;
  CHECK(CornerSpace(
            Four(turning),
            {.limits = {{.name = "side",
                         .rule = PointSide<double>{Point::CrankPin, Point::Joint, Point::Tool}}}})
            .is_valid());
  // nor on the rocker's end, which is the coupler's as well
  parallel.tool_link = espp::linkage::Link::Rocker;
  parallel.tool = V(0, 0);
  const auto side = [&](Point start, Point end, Point point) {
    return CornerSpace(Four(parallel),
                       {.limits = {{.name = "side", .rule = PointSide<double>{start, end, point}}}})
        .is_valid();
  };
  CHECK_FALSE(side(Point::CrankPin, Point::Joint, Point::Tool));
  CHECK_FALSE(side(Point::Tool, Point::CrankPin, Point::Joint));
  CHECK(side(Point::PivotB, Point::Joint, Point::Tool)); // the rocker does turn
}

TEST_CASE("a joint that goes all the way round between two poses is not missed") {
  // crossed, with a crank all but as long as its base: while the pin passes pivot B the
  // rocker goes once round it, and is then where it was
  for (const double shorter : {1e-6, 1e-5, 1e-4, -1e-4, 1e-3}) {
    auto config = Four::Config::parallelogram(V(0, 0), V(0.35, 0), 0.35 - shorter);
    config.closure = Side::Right;
    const Four four(config);
    const auto from = four.forward(-0.02), to = four.forward(0.021);
    REQUIRE(from);
    REQUIRE(to);
    CAPTURE(shorter);
    CHECK(from->joint.distance(V(0, 0)) < 0.12); // both beside pivot A
    CHECK(to->joint.distance(V(0, 0)) < 0.12);
    double furthest = 0;
    for (int i = -2000; i <= 2000; i++) {
      if (const auto pose = four.forward(shorter / 200 * i / 0.35))
        furthest = std::max(furthest, pose->joint.x());
    }
    CHECK(furthest > 0.6); // and past pivot B on the way
    for (const double max_step : {0.0043633231, 0.0277, 0.09}) {
      CAPTURE(max_step);
      for (const double error : {0.0, 0.002}) {
        const CornerSpace space(
            four,
            {.limits = {{.name = "post",
                         .rule = PointRegion<double>{.point = Point::Joint,
                                                     .outline = rectangle(0.6, -0.2, 0.8, 0.2),
                                                     .keep_out = true}}},
             .joint_error = error,
             .max_step = max_step});
        REQUIRE(space.is_valid());
        REQUIRE(space.check(*from).ok());
        REQUIRE(space.check(*to).ok());
        CHECK_FALSE(space.check_move(*from, *to).ok());
        CHECK_FALSE(space.check_move(*to, *from).ok());
      }
      // where nothing is in its way it may, unless that is too fast to follow
      const CornerSpace open(
          four, {.limits = {{.name = "far off",
                             .rule = PointRegion<double>{.point = Point::Joint,
                                                         .outline = rectangle(2, 2, 3, 3),
                                                         .keep_out = true}}},
                 .max_step = max_step});
      if (std::abs(shorter) >= 1e-4)
        CHECK(open.check_move(*from, *to).ok());
    }
  }
}

TEST_CASE("nor is it with the pin on pivot B as far as float can tell") {
  using F = espp::Vector2d<float>;
  using FourF = FourBar<float>;
  std::mt19937 random(11);
  std::uniform_real_distribution<double> u(0, 1);
  for (int n = 0; n < 200; n++) {
    const double length = 0.2 + 0.4 * u(random), way = 6.0 * u(random) - 3.0;
    const F pivot_a(static_cast<float>(u(random)), static_cast<float>(u(random)));
    const F pivot_b = pivot_a + F(static_cast<float>(length * std::cos(way)),
                                  static_cast<float>(length * std::sin(way)));
    const float base = pivot_a.distance(pivot_b);
    const float arm = n % 3 == 0   ? base
                      : n % 3 == 1 ? std::nextafter(base, 1.0f)
                                   : std::nextafter(base, 0.0f);
    auto config = FourF::Config::parallelogram(pivot_a, pivot_b, arm);
    config.closure = Side::Right;
    const FourF four(config);
    const auto from = four.forward(static_cast<float>(way - 0.01 - 0.05 * u(random)));
    const auto to = four.forward(static_cast<float>(way + 0.01 + 0.05 * u(random)));
    REQUIRE(from);
    REQUIRE(to);
    const Workspace<FourF> space(four, {.max_step = n % 2 == 0 ? 0.0043633231f : 0.02f});
    CAPTURE(n);
    CHECK_FALSE(space.check_move(*from, *to).ok());
  }
}

TEST_CASE("nor is it in one of the poses of a joint error") {
  // only with the error does the pin pass pivot B
  auto config = Four::Config::parallelogram(V(0, 0), V(0.35, 0), 0.35 - 1e-6);
  config.closure = Side::Right;
  const Four four(config);
  const auto from = four.forward(0.005), to = four.forward(0.05);
  REQUIRE(from);
  REQUIRE(to);
  const CornerSpace::Limit post{
      .name = "post",
      .rule = PointRegion<double>{
          .point = Point::Joint, .outline = rectangle(0.6, -0.2, 0.8, 0.2), .keep_out = true}};
  CHECK(CornerSpace(four, {.limits = {post}}).check_move(*from, *to).ok());
  const CornerSpace space(four, {.limits = {post}, .joint_error = 0.02});
  REQUIRE(space.check(*from).ok());
  REQUIRE(space.check(*to).ok());
  CHECK_FALSE(space.check_move(*from, *to).ok());
}

TEST_CASE("a parallelogram passes its line with arms as long as its base") {
  const auto passes = [](auto scalar, double shorter) {
    using T = decltype(scalar);
    using F = espp::Vector2d<T>;
    using Linkage = FourBar<T>;
    const Linkage four(Linkage::Config::parallelogram(F(0, 0), F(T(0.35), 0), T(0.35 - shorter)));
    const auto from = four.forward(T(-0.5)), to = four.forward(T(0.61));
    REQUIRE(from);
    REQUIRE(to);
    for (const double max_step : {0.001, 0.0043633231, 0.0277, 0.09}) {
      for (const double error : {0.0, 0.0175}) {
        const Workspace<Linkage> space(four, {.joint_error = T(error), .max_step = T(max_step)});
        CAPTURE(shorter);
        CAPTURE(max_step);
        CHECK(space.check_move(*from, *to).ok());
        CHECK(space.check_move(*to, *from).ok());
      }
    }
  };
  for (const double shorter : {0.0, 1e-7, 1e-6, 1e-5, 1e-3}) {
    passes(0.0, shorter);
    passes(0.0f, shorter);
  }
}

TEST_CASE("nor is a five-bar's joint, where its knees come together and part") {
  // cranks end to end between the pivots: the knees meet, or all but, and turn round
  const auto config = [](double gap, double longer) {
    return FiveBar<double>::Config{.pivot_a = V(0, 0),
                                   .pivot_b = V(0.2 + gap, 0),
                                   .proximal_a = 0.1,
                                   .distal_a = 0.15,
                                   .proximal_b = 0.1,
                                   .distal_b = 0.15 + longer,
                                   .bend_a = espp::linkage::Bend::Ccw,
                                   .bend_b = espp::linkage::Bend::Cw,
                                   .closure = Side::Left};
  };
  const double pi = std::numbers::pi;
  // the joint swings out about them and back; with distal links of one length, or all but
  for (const double shorter : {0.0, 1e-7, 1e-6}) {
    for (const double off : {4.6e-8, 1e-6, 7e-6}) {
      const FiveBar<double> five(config(shorter, -shorter));
      const auto from = five.forward(V(-0.04, pi + off + 0.04));
      const auto to = five.forward(V(0.04, pi + off - 0.04));
      REQUIRE(from);
      REQUIRE(to);
      V out = from->joint;
      for (int i = -2000; i <= 2000; i++) {
        const double at = std::copysign(std::pow(10.0, -12.0 * std::abs(i) / 2000), i);
        const auto pose = five.forward(V(0.04 * at, pi + off - 0.04 * at));
        if (pose && pose->joint.distance(from->joint) > out.distance(from->joint))
          out = pose->joint;
      }
      REQUIRE(out.distance(from->joint) > 0.1);
      REQUIRE(out.distance(to->joint) > 0.1);
      for (const double max_step : {0.0043633231, 0.0277, 0.0899}) {
        // as large as what a step is documented to miss (0.7 is the linkage's size)
        const double half = 0.01 + 0.7 * max_step;
        const auto post = rectangle(out.x() - half, out.y() - half, out.x() + half, out.y() + half);
        for (const double error : {0.0, 1e-5}) {
          const SeatSpace space(five,
                                {.limits = {{.name = "post",
                                             .rule = PointRegion<double>{.point = Point::Joint,
                                                                         .outline = post,
                                                                         .keep_out = true}}},
                                 .joint_error = V(error, error),
                                 .max_step = max_step});
          REQUIRE(space.check(*from).ok());
          REQUIRE(space.check(*to).ok());
          CAPTURE(shorter);
          CAPTURE(off);
          CAPTURE(max_step);
          CAPTURE(error);
          CHECK_FALSE(space.check_move(*from, *to).ok());
          CHECK_FALSE(space.check_move(*to, *from).ok());
        }
      }
    }
  }
  // and where they stay a little apart it is followed, whatever the distal links
  for (const double longer : {0.0, 1e-4, 0.002, 0.05}) {
    const FiveBar<double> apart(config(longer + 1e-4, longer));
    const auto from = apart.forward(V(-0.04, pi + 0.04)), to = apart.forward(V(0.04, pi - 0.04));
    REQUIRE(from);
    REQUIRE(to);
    CAPTURE(longer);
    CHECK(SeatSpace(apart, {}).check_move(*from, *to).ok());
  }
}

namespace {
/// A five-bar with its pivots on the x axis.
template <std::floating_point T>
FiveBar<T> five_bar(double base, const std::array<double, 4> &links, V tool, const char *bends,
                    Side closure) {
  using espp::linkage::Bend;
  const typename FiveBar<double>::Config config{
      .pivot_a = V(0, 0),
      .pivot_b = V(base, 0),
      .proximal_a = links[0],
      .distal_a = links[1],
      .proximal_b = links[2],
      .distal_b = links[3],
      .tool = tool,
      .bend_a = bends[0] == '+' ? Bend::Ccw : Bend::Cw,
      .bend_b = bends[1] == '+' ? Bend::Ccw : Bend::Cw,
      .closure = closure,
  };
  return FiveBar<T>(config.template cast<T>());
}

/// The furthest that the joint goes from both of two poses that a move, or a line, looks at
/// one after the other, in between; in steps of what the documentation allows them to be
/// apart. With the joints off by the error either way as well, solved again. NaN when it
/// looks at one only; infinite when the machine cannot stay on the line.
double goes_unseen(const Five &five, const Five::Pose &from, const Five::Pose &to, bool line,
                   const V &error, double max_step) {
  std::vector<Five::Pose> all;
  const SeatSpace space(
      five, {.limits = {{.name = "seen", .rule = SeatSpace::Custom([&](const Five::Pose &pose) {
                                           all.push_back(pose);
                                           return 1.0;
                                         })}},
             .joint_error = V(std::abs(error.x()), std::abs(error.y())),
             .max_step = max_step});
  REQUIRE(space.is_valid());
  static_cast<void>(line ? space.check_line(from, to.tool) : space.check_move(from, to));
  std::vector<Five::Pose> seen; // as commanded, which is the first of those with an error
  const V way = to.tool - from.tool, turn = to.q - from.q;
  std::copy_if(all.begin(), all.end(), std::back_inserter(seen), [&](const auto &pose) {
    return line ? std::abs(way.cross(pose.tool - from.tool)) < 1e-11 * way.magnitude()
                : std::abs(turn.cross(pose.q - from.q)) < 1e-11 * turn.magnitude();
  });
  const auto &c = five.config();
  const double size = c.proximal_a + c.distal_a + c.proximal_b + c.distal_b +
                      c.pivot_a.distance(c.pivot_b) + c.tool.magnitude();
  double most = seen.size() > 1 ? 0 : kNan;
  for (size_t i = 1; i < seen.size(); i++) {
    const auto &a = seen[i - 1], &b = seen[i];
    for (const V &off : {V(0, 0), error, -error}) {
      const auto start = five.forward(a.q + off), end = five.forward(b.q + off);
      for (int k = 1; start && end && k < 64; k++) {
        const double share = k / 64.0;
        std::optional<Five::Pose> pose;
        if (!line)
          pose = five.forward(a.q + (b.q - a.q) * share + off);
        else if (const auto on_it = five.inverse(a.tool + (b.tool - a.tool) * share))
          pose = five.forward(on_it->q + off);
        else
          return std::numeric_limits<double>::infinity(); // it is not in its assembly there
        if (pose)
          most = std::max(
              most, std::min(pose->joint.distance(start->joint), pose->joint.distance(end->joint)));
      }
    }
  }
  return most / (max_step * size);
}
} // namespace

TEST_CASE("a joint that goes out and back is seen where distal links fold over each other") {
  // the knees turn round where they are as far apart as the distal links differ
  for (const double differ : {1e-3, 3e-3, 6e-3, 0.02}) {
    for (const double off : {0.0, 1e-5, 1e-4}) {
      const Five five = five_bar<double>(0.2 + differ + off, {0.1, 0.15, 0.1, 0.15 - differ},
                                         V(0, 0), "+-", Side::Left);
      for (const double max_step : {0.0043633231, 0.02, 0.0899}) {
        for (int k = 1; k <= 20; k++) {
          const double start = k * max_step / 7, end = start * 1.001;
          const auto from = five.forward(V(-start, std::numbers::pi + start)),
                     to = five.forward(V(end, std::numbers::pi - end));
          REQUIRE(from);
          REQUIRE(to);
          CAPTURE(differ);
          CAPTURE(off);
          CAPTURE(max_step);
          CAPTURE(k);
          CHECK_FALSE(goes_unseen(five, *from, *to, false, V(0, 0), max_step) > 1.0);
        }
      }
    }
  }
}

TEST_CASE("nor where a move begins just beside the pose in which the knees turn round") {
  // they hardly move against each other over the step, but the line between them turns
  for (const double distal : {0.15, 0.5}) {
    const Five five = five_bar<double>(0.2, {0.1, distal, 0.1, distal}, V(0, 0), "+-", Side::Left);
    for (const double max_step : {0.0043633231, 0.02}) {
      for (int k = 0; k < 40; k++) { // how far the knees pass beside each other
        const double off = 1e-6 * std::pow(1.2, k), half = max_step / 2;
        for (const double begins : {0.8, 1.0, 1.1}) {
          const auto from = five.forward(V(-half * begins, std::numbers::pi + off + half * begins)),
                     to = five.forward(V(3 * half, std::numbers::pi + off - 3 * half));
          REQUIRE(from);
          REQUIRE(to);
          CAPTURE(distal);
          CAPTURE(max_step);
          CAPTURE(off);
          CAPTURE(begins);
          CHECK_FALSE(goes_unseen(five, *from, *to, false, V(0, 0), max_step) > 1.0);
        }
      }
    }
  }
}

TEST_CASE("nor does a four-bar's tool where all its links line up") {
  // a long tool on a short rocker that turns round there, in between two poses close to
  // each other
  struct Links {
    double base, coupler, rocker, tool;
  };
  for (const auto &links : {Links{0.198, 0.007, 0.005, 1.0}, Links{0.194, 0.013, 0.007, 0.7},
                            Links{0.181, 0.03, 0.011, 0.9}, Links{0.19, 0.03, 0.02, 0.5},
                            Links{0.295, 0.1, 0.005, 1.0}, Links{0.445, 0.25, 0.005, 2.5}}) {
    for (const Side closure : {Side::Left, Side::Right}) {
      const Four four({.pivot_a = V(0, 0),
                       .pivot_b = V(links.base, 0),
                       .crank = 0.2,
                       .coupler = links.coupler,
                       .rocker = links.rocker,
                       .closure = closure,
                       .tool_link = espp::linkage::Link::Rocker,
                       .tool = V(links.tool, 0)});
      const double size = links.base + 0.2 + links.coupler + links.rocker + links.tool;
      for (const double max_step : {0.0043633231, 0.0174532925}) {
        for (int k = 1; k < 20; k++) {
          const auto from = four.forward(-max_step * k / 20),
                     to = four.forward(max_step * (1 - k / 20.0) * 0.99);
          REQUIRE(from);
          REQUIRE(to);
          std::vector<Four::Pose> seen;
          const CornerSpace space(
              four,
              {.limits = {{.name = "seen", .rule = CornerSpace::Custom([&](const Four::Pose &pose) {
                                             seen.push_back(pose);
                                             return 1.0;
                                           })}},
               .max_step = max_step});
          REQUIRE(space.is_valid());
          static_cast<void>(space.check_move(*from, *to));
          double most = 0;
          for (size_t i = 1; i < seen.size(); i++) {
            for (int part = 1; part < 64; part++) {
              const auto pose =
                  four.forward(seen[i - 1].q + (seen[i].q - seen[i - 1].q) * part / 64);
              if (pose)
                most = std::max(most, std::min(pose->tool.distance(seen[i - 1].tool),
                                               pose->tool.distance(seen[i].tool)));
            }
          }
          CAPTURE(links.base);
          CAPTURE(max_step);
          CAPTURE(k);
          CHECK(most < 2.0 * max_step * size);
        }
      }
    }
  }
}

TEST_CASE("a four-bar goes past the pose where its links line up, in float too") {
  // where rounding makes the joint look fast however short the step is
  using FourF = FourBar<float>;
  struct Links {
    double crank{}, coupler{}, rocker{}, base{};
    Side closure{};
    espp::linkage::Link tool_link{};
    double x{}, y{}, from{}, to{}, error{}, max_step{};
  };
  constexpr auto Coupler = espp::linkage::Link::Coupler, Rocker = espp::linkage::Link::Rocker;
  constexpr double step = 0.0043633231;
  const auto goes = [](const Links &l) {
    const auto at = [](double x, double y) {
      return FourF::Vector(static_cast<float>(x), static_cast<float>(y));
    };
    const FourF four({.pivot_a = at(0, 0),
                      .pivot_b = at(l.base, 0),
                      .crank = static_cast<float>(l.crank),
                      .coupler = static_cast<float>(l.coupler),
                      .rocker = static_cast<float>(l.rocker),
                      .closure = l.closure,
                      .tool_link = l.tool_link,
                      .tool = at(l.x, l.y)});
    const auto from = four.forward(static_cast<float>(l.from)),
               to = four.forward(static_cast<float>(l.to));
    REQUIRE(from);
    REQUIRE(to);
    const Workspace<FourF> space(four, {.joint_error = static_cast<float>(l.error),
                                        .max_step = static_cast<float>(l.max_step)});
    REQUIRE(space.is_valid());
    return space.check_move(*from, *to).ok();
  };
  // in whole millimetres
  CHECK(goes(
      {0.309, 0.223, 0.219, 0.305, Side::Right, Coupler, 0.314, -0.064, 0.101, -0.799, 0, step}));
  CHECK(goes(
      {0.092, 0.104, 0.098, 0.098, Side::Left, Rocker, 0.384, -0.035, 0.715, -0.619, 0.002, step}));
  // a parallelogram from a drawing, its links not quite equal: a shorter coupler can go
  // past, and one that is longer by less than the tolerance
  for (const Side closure : {Side::Left, Side::Right}) {
    for (const double off : {2e-5, 1e-5, -1e-5, -1e-4, -1e-3}) {
      CAPTURE(off);
      CHECK(goes({0.2, 0.3 + off, 0.2, 0.3, closure, Coupler, 0.05, 0, -0.3, 0.3, 0, step}));
      CHECK(goes({0.2, 0.3 + off, 0.2, 0.3, closure, Coupler, 0.05, 0, -0.3, 0.3, 0, 0.001}));
    }
  }
}

TEST_CASE("a leg with its motors all but on one axis takes no more steps for it") {
  // its knees stay beside each other, and both go the same way round
  const auto looked_at = [](double apart) {
    const Five leg = five_bar<double>(apart, {0.2, 0.2, 0.2, 0.2}, V(0, 0), "++", Side::Left);
    const auto from = leg.forward(V(1.0, 1.0)), to = leg.forward(V(1.5, 1.5));
    REQUIRE(from);
    REQUIRE(to);
    int poses = 0;
    const Workspace<Five> space(
        leg, {.limits = {{.name = "count", .rule = Workspace<Five>::Custom([&](const Five::Pose &) {
                                             poses++;
                                             return 1.0;
                                           })}}});
    REQUIRE(space.is_valid());
    CHECK(space.check_move(*from, *to).ok());
    return poses;
  };
  const int far_apart = looked_at(0.001);
  CHECK(looked_at(1e-4) <= far_apart + 2);
  CHECK(looked_at(1e-5) <= far_apart + 2);
}

TEST_CASE("nor does it go out and back unseen on a line") {
  // the tool all but on knee A, about which the joint turns: along the thin ring that it
  // can reach
  int looked = 0;
  for (const double reach : {1e-6, 3e-5, 1e-3}) {
    const Five five =
        five_bar<double>(0.3, {0.4, 0.3, 0.4, 0.35}, V(-0.3, reach), "+-", Side::Left);
    for (const double way : {1.2, 1.48, 1.7}) {
      const V out = espp::linkage::detail::direction(way);
      for (const double across : {-0.9, -0.5, 0.0, 0.5}) {
        const double near = 0.4 + reach * across, far = 0.4 + reach;
        const V half = out.perpendicular() * (std::sqrt(far * far - near * near) * 0.999);
        const auto from = five.inverse(out * near - half * 0.8),
                   to = five.inverse(out * near + half * 0.799);
        for (const double max_step : {0.0043633231, 0.0174532925, 0.0436332313}) {
          if (!from || !to)
            continue;
          CAPTURE(reach);
          CAPTURE(way);
          CAPTURE(across);
          CAPTURE(max_step);
          const double most = goes_unseen(five, *from, *to, true, V(0, 0), max_step);
          CHECK_FALSE(most > 1.0);
          looked += !std::isnan(most);
        }
      }
    }
  }
  CHECK(looked > 25); // (some of the lines leave the ring at once)
  // found by searching for them, 12 to 79 steps between two poses that were looked at: the
  // links fold in a pose with a joint error only, and knees that come together
  struct Found {
    Five five;
    V from, to;
    V error;
  };
  const std::vector<Found> found{
      {.five = five_bar<double>(0.497459674, {0.248054239, 0.188582564, 0.248054239, 0.187231368},
                                V(0.0994, 0.0656), "+-", Side::Left),
       .from = V(-0.000941199801, -3.14047116),
       .to = V(0.000153764624, -3.14063766),
       .error = V(-0.000502335, 0)},
      {.five = five_bar<double>(0.679129598, {0.339564798, 0.0498674626, 0.339564801, 0.0498674626},
                                V(0, 0), "+-", Side::Left),
       .from = V(-0.00107718265, 3.14266996),
       .to = V(0.000172997528, 3.14141966),
       .error = V(0, 0)},
      {.five = five_bar<double>(0.539175614, {0.269587807, 0.155056403, 0.269587807, 0.155056403},
                                V(0, 0), "+-", Side::Left),
       .from = V(0.00314473162, 3.13844792),
       .to = V(-0.00029172367, 3.14188438),
       .error = V(0, 0)},
      {.five = five_bar<double>(0.00887170299, {0.199733768, 0.119194794, 0.208607829, 0.119194794},
                                V(0, 0), "++", Side::Left),
       .from = V(-3.14028564, -3.14034122),
       .to = V(-3.14289967, -3.14284407),
       .error = V(0.00229581, 0)},
  };
  for (const auto &f : found) {
    const auto from = f.five.forward(f.from - f.error), to = f.five.forward(f.to - f.error);
    CAPTURE(f.from.x());
    REQUIRE(from);
    REQUIRE(to);
    CHECK_FALSE(goes_unseen(f.five, *from, *to, true, f.error, 0.0043633231) > 1.2);
    CHECK_FALSE(goes_unseen(f.five, *to, *from, true, f.error, 0.0043633231) > 1.2);
  }
}

TEST_CASE("lines that pass by singular poses are allowed as they were") {
  // of a quarter of a million, some that looking for a joint that goes out and back could
  // take for one: with an arm straight at first, or links in line in a pose with an error
  const auto allowed = [](auto scalar, double base, const std::array<double, 4> &links, V tool,
                          const char *bends, V from, V to, double error) {
    using T = decltype(scalar);
    using Vec = espp::Vector2d<T>;
    const auto five = five_bar<T>(base, links, tool, bends, Side::Right);
    const Workspace<FiveBar<T>> space(five, {.joint_error = Vec(T(error), T(error))});
    const auto start = five.forward(Vec(T(from.x()), T(from.y())));
    REQUIRE(start);
    CAPTURE(from.x());
    CHECK(space.check_line(*start, Vec(T(to.x()), T(to.y()))).ok());
  };
  const std::array<double, 4> stem_links{0.31, 0.17, 0.27, 0.27}, alike{0.2, 0.3, 0.2, 0.3},
      parallel{0.25, 0.3, 0.25, 0.3};
  allowed(0.0f, 0.17, stem_links, V(0.1, 0), "+-", V(-2.96513152, -1.89389229),
          V(-0.262198418, 0.0869069621), 0.01);
  allowed(0.0f, 0.17, stem_links, V(0.1, 0), "+-", V(-0.602828264, 1.34078407),
          V(-0.0135246702, 0.515379906), 0.01);
  allowed(0.0f, 0.17, stem_links, V(0.1, 0), "+-", V(1.54435742, -2.67618704),
          V(0.348144978, 0.240844369), 0.01);
  allowed(0.0f, 0.2, alike, V(0, 0), "+-", V(2.46482444, -0.492690742),
          V(0.0736507624, -0.067881003), 0.01);
  allowed(0.0f, 0.2, alike, V(0, 0), "+-", V(0.668951333, 2.31714654), V(-0.099064067, 0.033522673),
          0);
  allowed(0.0f, 0.2, {0.1, 0.15, 0.1, 0.15}, V(0, 0), "+-", V(-2.48325014, -1.39313066),
          V(-0.046822276, -0.0395138711), 0.01);
  allowed(0.0f, 0.1, parallel, V(0.05, 0), "--", V(0.314276755, 0.529631972),
          V(0.0296427701, -0.0955055505), 0);
  allowed(0.0f, 0.1, parallel, V(0.05, 0), "--", V(1.44092846, -0.846718013),
          V(-0.0235678274, -0.0978113264), 0);
  allowed(0.0, 0.1, parallel, V(0.05, 0), "--", V(1.68231461, 0.819367532),
          V(-0.0257941642, -0.175312403), 0.01);
  allowed(0.0, 0.1, parallel, V(0.05, 0), "--", V(1.87107253, -0.682808642),
          V(0.44399533, -0.325734871), 0.01);
}

namespace {
/// A vector in another floating point type.
template <std::floating_point T> espp::Vector2d<T> vec(const V &v) {
  return espp::Vector2d<T>(static_cast<T>(v.x()), static_cast<T>(v.y()));
}

/// A pose that a workspace looked at.
struct Looked {
  V q{};    ///< its joint angles: (q_a, q_b), or the crank's and 0
  V tool{}; ///< where the tool is
};
/// Where the points that move furthest are at joint angles.
struct Places {
  std::array<V, 2> points{}; ///< the joint and the tool
  std::array<V, 2> ends{};   ///< the knees, or the crank's pin and pivot B
  double room{0};            ///< how much nearer or further apart those can be before they meet,
                             ///< or the two links between them are in line
};
double room_to_turn(const V &from, const V &to, double first, double second) {
  const double apart = from.distance(to);
  return std::min({apart, std::abs(apart - std::abs(first - second)), first + second - apart});
}

/// The furthest that a point is, in between, from both of the places it is in at 0 and at 1.
/// `at` gives them for a share of the way, or nothing where the links do not close.
template <typename At> double furthest_between(const At &at) {
  const auto start = at(0.0), end = at(1.0);
  if (!start || !end)
    return 0;
  const double go = start->ends[0].distance(end->ends[0]) + start->ends[1].distance(end->ends[1]);
  if (std::min(start->room, end->room) > 20 * go) // nothing is near enough to turn fast
    return 0;
  double most = 0;
  const auto look = [&](double share) {
    const std::optional<Places> there = share > 0 && share < 1 ? at(share) : std::nullopt;
    if (!there)
      return std::numeric_limits<double>::infinity();
    for (size_t i = 0; i < there->points.size(); i++)
      most = std::max(most, std::min(there->points[i].distance(start->points[i]),
                                     there->points[i].distance(end->points[i])));
    return there->ends[0].distance(there->ends[1]);
  };
  constexpr int kLooks = 32;
  double best = 0.5, least = std::numeric_limits<double>::infinity();
  for (int k = 1; k < kLooks; k++) {
    const double share = static_cast<double>(k) / kLooks, apart = look(share);
    if (apart < least) {
      least = apart;
      best = share;
    }
  }
  // it turns fastest where they are nearest, and in an ever smaller part of the way
  double low = best - 1.0 / kLooks, high = best + 1.0 / kLooks;
  for (int k = 0; k < 50; k++) {
    const double left = low + (high - low) * 0.382, right = low + (high - low) * 0.618;
    const bool nearer = look(left) < look(right);
    (nearer ? high : low) = nearer ? right : left;
  }
  for (double off = 0.02; off > 1e-13; off /= 2) {
    look((low + high) / 2 - off);
    look((low + high) / 2 + off);
  }
  return most;
}

/// The same for all of a move as far as it may be driven, in each of the poses that a joint
/// error stands for. `all` is what it looked at: a pose as commanded, those that are off by the
/// error, and the next. `on_the_way` gives the joint angles for a share of the way from one
/// that was commanded to another, `places` where things are at joint angles.
template <typename OnTheWay, typename PlacesAt>
double furthest_unseen(const std::vector<Looked> &all, const V &error, const V &end,
                       const OnTheWay &on_the_way, const PlacesAt &places) {
  // which of -1, 0 and 1 times the error a pose is off by; nothing when it is not one of those
  const auto times = [](double by, double of) -> std::optional<int> {
    for (const int n : {0, 1, -1}) {
      if (std::abs(by - n * of) < 2e-6)
        return n;
    }
    return std::nullopt;
  };
  double most = 0;
  std::optional<Looked> last;
  std::set<std::pair<int, int>> were, are; // the poses that close, by how far they are off
  for (size_t i = 0; i < all.size();) {
    const Looked &pose = all[i];
    are = {{0, 0}};
    for (i++; i < all.size(); i++) {
      const V off = all[i].q - pose.q;
      const auto x = times(off.x(), error.x()), y = times(off.y(), error.y());
      if (!x || !y || (*x == 0 && *y == 0))
        break; // the next as commanded
      are.emplace(*x, *y);
    }
    for (const auto &[x, y] : are) {
      if (!last || were.count({x, y}) == 0)
        continue; // it was not in that one
      const V off(x * error.x(), y * error.y());
      most = std::max(most, furthest_between([&](double share) -> std::optional<Places> {
                        const std::optional<V> q = on_the_way(*last, pose, share);
                        return q ? places(*q + off) : std::nullopt;
                      }));
    }
    were = are;
    last = pose;
    if (pose.q == end)
      break; // no further than that
  }
  return most;
}

/// Where two links from `a` and `b` meet, on the left of the line from one to the other or the
/// right; not finite where they do not reach.
V where_links_meet(const V &a, double from_a, const V &b, double from_b, bool left) {
  const V way = b - a;
  const double apart = way.magnitude(),
               along = (from_a * from_a - from_b * from_b + apart * apart) / (2 * apart),
               beside = std::sqrt((from_a - along) * (from_a + along));
  return a + (way * along + way.perpendicular() * (left ? beside : -beside)) / apart;
}
V angle_to(const V &angles) { // the two of them within half a turn of 0
  return V(std::remainder(angles.x(), 2 * std::numbers::pi),
           std::remainder(angles.y(), 2 * std::numbers::pi));
}

/// How far the joint or the tool is from every pose that is looked at, in documented steps, on a
/// way that a workspace allows, or on the part of it that it does. In double whatever the
/// workspace is in, and by the links' geometry alone.
template <std::floating_point T>
double furthest_unseen(const FiveBar<T> &five, const typename FiveBar<T>::Pose &from,
                       const typename FiveBar<T>::Pose &to, bool line, const V &error,
                       double max_step) {
  using Pose = typename FiveBar<T>::Pose;
  std::vector<Looked> all;
  const Workspace<FiveBar<T>> space(
      five,
      {.limits = {{.name = "looked at",
                   .rule = typename Workspace<FiveBar<T>>::Custom([&](const Pose &pose) {
                     all.push_back({V(pose.q.x(), pose.q.y()), V(pose.tool.x(), pose.tool.y())});
                     return T(1);
                   })}},
       .joint_error = vec<T>(error),
       .max_step = static_cast<T>(max_step)});
  REQUIRE(space.is_valid());
  const auto move = line ? space.check_line(from, to.tool) : space.check_move(from, to);
  const Five exact(five.config().template cast<double>());
  const auto &c = exact.config();
  using espp::linkage::detail::direction;
  const double most = furthest_unseen(
      all, error, V(move.pose.q.x(), move.pose.q.y()),
      [&](const Looked &a, const Looked &b, double share) -> std::optional<V> {
        if (!line)
          return a.q + angle_to(b.q - a.q) * share;
        const auto pose = exact.inverse(a.tool + (b.tool - a.tool) * share);
        return pose ? std::optional<V>(pose->q) : std::nullopt;
      },
      [&](const V &q) -> std::optional<Places> {
        const V knee_a = c.pivot_a + direction(q.x()) * c.proximal_a,
                knee_b = c.pivot_b + direction(q.y()) * c.proximal_b,
                joint = where_links_meet(knee_a, c.distal_a, knee_b, c.distal_b,
                                         c.closure == Side::Left);
        if (!std::isfinite(joint.x()))
          return std::nullopt;
        const V along = (joint - knee_a) / c.distal_a;
        return Places{{joint, joint + along * c.tool.x() + along.perpendicular() * c.tool.y()},
                      {knee_a, knee_b},
                      room_to_turn(knee_a, knee_b, c.distal_a, c.distal_b)};
      });
  return most /
         (max_step * (c.proximal_a + c.distal_a + c.proximal_b + c.distal_b + c.tool.magnitude()));
}
/// And of a four-bar whose opposite links differ.
template <std::floating_point T>
double furthest_unseen(const FourBar<T> &four, const typename FourBar<T>::Pose &from,
                       const typename FourBar<T>::Pose &to, double error, double max_step) {
  using Pose = typename FourBar<T>::Pose;
  std::vector<Looked> all;
  const Workspace<FourBar<T>> space(
      four, {.limits = {{.name = "looked at",
                         .rule = typename Workspace<FourBar<T>>::Custom([&](const Pose &pose) {
                           all.push_back({V(pose.q, 0), V(pose.tool.x(), pose.tool.y())});
                           return T(1);
                         })}},
             .joint_error = static_cast<T>(error),
             .max_step = static_cast<T>(max_step)});
  REQUIRE(space.is_valid());
  const auto move = space.check_move(from, to);
  const Four exact(four.config().template cast<double>());
  const auto &c = exact.config();
  REQUIRE_FALSE(c.opposite_links_equal());
  const bool on_rocker = c.tool_link == espp::linkage::Link::Rocker;
  const double most = furthest_unseen(
      all, V(error, 0), V(move.pose.q, 0),
      [&](const Looked &a, const Looked &b, double share) -> std::optional<V> {
        return a.q + angle_to(b.q - a.q) * share;
      },
      [&](const V &q) -> std::optional<Places> {
        const V pin = c.pivot_a + espp::linkage::detail::direction(q.x()) * c.crank,
                joint =
                    where_links_meet(pin, c.coupler, c.pivot_b, c.rocker, c.closure == Side::Left);
        if (!std::isfinite(joint.x()))
          return std::nullopt;
        const V along = on_rocker ? (joint - c.pivot_b) / c.rocker : (joint - pin) / c.coupler;
        return Places{{joint, joint + along * c.tool.x() + along.perpendicular() * c.tool.y()},
                      {pin, c.pivot_b},
                      room_to_turn(pin, c.pivot_b, c.coupler, c.rocker)};
      });
  return most / (max_step * (c.crank + c.coupler + c.rocker + c.pivot_a.distance(c.pivot_b) +
                             c.tool.magnitude()));
}
} // namespace

TEST_CASE("nor where the knees all but meet, in float and on a line") {
  // found by searching, 14 steps in a move and 10 on a line in a pose with an error: the first
  // is past where float can tell how far apart the knees are, the other can be followed
  {
    const auto five = five_bar<float>(
        0.386786763493, {0.193393381746, 0.498456508217, 0.193393381746, 0.498456508217},
        V(-0.0440082476, -0.0792820675), "--", Side::Left);
    const auto from = five.forward(vec<float>(V(-7.49247249633e-05, 3.14166757831))),
               to = five.forward(vec<float>(V(4.3351609946e-05, 3.14154930198)));
    REQUIRE(from);
    REQUIRE(to);
    CHECK(furthest_unseen(five, *from, *to, false, V(0, 0), 0.001) < 1.5);
    CHECK(furthest_unseen(five, *to, *from, false, V(0, 0), 0.001) < 1.5);
    const Workspace<FiveBar<float>> space(five, {.max_step = 0.001f});
    CHECK(space.check_move(*from, *to).check.reason == espp::linkage::Reason::NoPose);
  }
  const Five five = five_bar<double>(0.126130029984, {0.063037, 0.167168, 0.063076, 0.167168},
                                     V(0, 0), "+-", Side::Left);
  const V error(0, 0.0035);
  const auto from = five.forward(V(-0.00295433774002, 3.14102955752)),
             to = five.forward(V(0.000287716705294, 3.13778750307));
  REQUIRE(from);
  REQUIRE(to);
  CHECK(furthest_unseen(five, *from, *to, true, error, 0.0043633231) < 1.5);
  CHECK(furthest_unseen(five, *to, *from, true, error, 0.0043633231) < 1.5);
  // where an arm is straight float is out by a lot more, and so are the poses with an error;
  // and by more still with a short link on it
  struct Straight {
    double base{};
    std::array<double, 4> links{};
    V tool{};
    const char *bends{""};
    Side closure{};
    V error{}, from{}, to{};
    double fraction{1}; ///< how much of it may be driven, at the most
  };
  const std::vector<Straight> cases{
      {.base = 0.416532278,
       .links = {0.208266146, 0.496423605, 0.208266146, 0.496423605},
       .tool = V(0, 0),
       .bends = "--",
       .closure = Side::Left,
       .error = V(0.00382203992, 0),
       .from = V(-0.00429604025, 3.14206665),
       .to = V(-0.00349180728, 3.14126242)},
      {.base = 0.355635941,
       .links = {0.177800145, 0.370899999, 0.177835793, 0.370899999},
       .tool = V(0.0216041934, 0.0861272663),
       .bends = "+-",
       .closure = Side::Right,
       .error = V(0, 0.00152511706),
       .from = V(-0.000502702429, 3.1405851),
       .to = V(0.000179952237, 3.13988226)},
      {.base = 0.184230983,
       .links = {0.0800353065, 0.00369330426, 0.264266282, 0.00369330775},
       .tool = V(0, 0),
       .bends = "+-",
       .closure = Side::Left,
       .error = V(0.000368593, 0.00108719),
       .from = V(-3.14149247, -3.14036501),
       .to = V(-3.13995426, -3.13989761),
       .fraction = 0.01},
  };
  for (const auto &s : cases) {
    const auto straight = five_bar<float>(s.base, s.links, s.tool, s.bends, s.closure);
    const auto start = straight.forward(vec<float>(s.from)),
               end = straight.forward(vec<float>(s.to));
    CAPTURE(s.base);
    REQUIRE(start);
    REQUIRE(end);
    CHECK(furthest_unseen(straight, *start, *end, true, s.error, 0.0043633231) < 1.5);
    const Workspace<FiveBar<float>> space(straight, {.joint_error = vec<float>(s.error)});
    CHECK(static_cast<double>(space.check_line(*start, end->tool).fraction) <= s.fraction);
  }
  // but not nearer than it has to be: with a tenth of a millimetre between the knees it can tell
  const auto apart = five_bar<float>(0.2001, {0.1, 0.15, 0.1, 0.15}, V(0, 0), "+-", Side::Left);
  const auto start = apart.forward(vec<float>(V(-0.04, std::numbers::pi + 0.04))),
             end = apart.forward(vec<float>(V(0.04, std::numbers::pi - 0.04)));
  REQUIRE(start);
  REQUIRE(end);
  CHECK(furthest_unseen(apart, *start, *end, false, V(0, 0), 0.0043633231) < 1.5);
  CHECK(Workspace<FiveBar<float>>(apart, {}).check_move(*start, *end).ok());
}

TEST_CASE("nor does a joint turn further on a line than the poses show") {
  // along the edge of what either arm reaches, or all but, with a very short driven link: it
  // turns to the edge and back within a step of the tool, which hardly moves the rest
  int looked = 0;
  for (const bool other : {false, true}) {
    const std::array<double, 4> links = other ? std::array<double, 4>{0.4, 0.3, 5e-4, 0.3295}
                                              : std::array<double, 4>{5e-4, 0.3295, 0.4, 0.3};
    for (const double off : {1e-7, 1e-6, 1e-5, 1e-4, 1e-3}) {
      for (const double slant : {0.0, 0.05}) {
        for (const char *bends : {"++", "+-", "-+", "--"}) {
          const Five five = five_bar<double>(0.25, links, V(0, 0), bends, Side::Left);
          const V pivot(other ? 0.25 : 0, 0),
              out = espp::linkage::detail::direction(1.9),
              along = espp::linkage::detail::direction(1.9 + std::numbers::pi / 2 + slant);
          const V nearest = pivot + out * (0.33 - off - 0.002 * slant);
          const double half = 0.8 * std::sqrt(2 * 0.33 * off);
          const auto from = five.inverse(nearest - along * half),
                     to = five.inverse(nearest + along * half);
          if (!from || !to)
            continue;
          std::vector<Five::Pose> seen;
          const SeatSpace space(
              five,
              {.limits = {{.name = "seen", .rule = SeatSpace::Custom([&](const Five::Pose &pose) {
                                             seen.push_back(pose);
                                             return 1.0;
                                           })}},
               .max_step = 0.02});
          REQUIRE(space.is_valid());
          static_cast<void>(space.check_line(*from, to->tool));
          double most = 0;
          for (size_t i = 1; i < seen.size(); i++) {
            for (int part = 1; part < 100; part++) {
              const auto pose =
                  five.inverse(seen[i - 1].tool + (seen[i].tool - seen[i - 1].tool) * part / 100.0);
              for (size_t joint = 0; pose && joint < 2; joint++)
                most = std::max(
                    most, std::max(std::abs(std::remainder(pose->q[joint] - seen[i - 1].q[joint],
                                                           2 * std::numbers::pi)),
                                   std::abs(std::remainder(pose->q[joint] - seen[i].q[joint],
                                                           2 * std::numbers::pi))));
            }
          }
          CAPTURE(other);
          CAPTURE(off);
          CAPTURE(slant);
          CHECK(most <= 2 * 0.02);
          looked += seen.size() > 1;
        }
      }
    }
  }
  CHECK(looked > 20);
}

namespace {
/// Random numbers that are the same with every compiler: what a std:: distribution makes of a
/// generator is up to the library, and in which order arguments are worked out is up to the
/// compiler, so each draw below has a name first.
class Draws {
public:
  explicit Draws(unsigned seed)
      : rng_(seed) {}
  double between(double low, double high) { return low + (high - low) * (rng_() / 4294967296.0); }
  /// Of any size as often, and
  double size(double low, double high) { return std::exp(between(std::log(low), std::log(high))); }
  /// either way.
  double small(double low, double high) {
    const double by = size(low, high);
    return coin() ? by : -by;
  }
  bool coin() { return (rng_() & 1024) != 0; }
  V in_box(double half) {
    const double x = between(-half, half), y = between(-half, half);
    return V(x, y);
  }

private:
  std::mt19937 rng_;
};

/// A five-bar with its joints at two pairs of angles.
struct FiveMove {
  V pivot_a{}, pivot_b{};
  std::array<double, 4> links{};
  V tool{};
  const char *bends{""};
  V from{}, to{};
  double max_step{0.0043633231};
  Side closure{Side::Left};
};
/// A four-bar with its crank at two angles.
struct FourMove {
  V pivot_a{}, pivot_b{};
  std::array<double, 3> links{};
  espp::linkage::Link tool_link{};
  V tool{};
  double from{}, to{};
  double max_step{0.0043633231};
};
template <std::floating_point T> FiveBar<T> machine(const FiveMove &m) {
  using espp::linkage::Bend;
  return FiveBar<T>({.pivot_a = vec<T>(m.pivot_a),
                     .pivot_b = vec<T>(m.pivot_b),
                     .proximal_a = static_cast<T>(m.links[0]),
                     .distal_a = static_cast<T>(m.links[1]),
                     .proximal_b = static_cast<T>(m.links[2]),
                     .distal_b = static_cast<T>(m.links[3]),
                     .tool = vec<T>(m.tool),
                     .bend_a = m.bends[0] == '+' ? Bend::Ccw : Bend::Cw,
                     .bend_b = m.bends[1] == '+' ? Bend::Ccw : Bend::Cw,
                     .closure = m.closure});
}
template <std::floating_point T> FourBar<T> machine(const FourMove &m) {
  return FourBar<T>({.pivot_a = vec<T>(m.pivot_a),
                     .pivot_b = vec<T>(m.pivot_b),
                     .crank = static_cast<T>(m.links[0]),
                     .coupler = static_cast<T>(m.links[1]),
                     .rocker = static_cast<T>(m.links[2]),
                     .closure = Side::Left,
                     .tool_link = m.tool_link,
                     .tool = vec<T>(m.tool)});
}
} // namespace

TEST_CASE_TEMPLATE("a post as thick as the docs ask for is not let past", T, float, double) {
  // with one and a half steps to keep, moves right through its middle that begin anywhere, also
  // right in front of it; and one of any thickness not when they begin where they keep to
  Draws draws(1035);
  int asked = 0, close = 0;
  for (int i = 0; i < 4000; i++) {
    const bool thin = i % 2 == 0;
    std::array<double, 4> links{};
    std::generate(links.begin(), links.end(), [&] { return draws.between(0.12, 0.4); });
    const double base = draws.between(0.02, 0.4), away = draws.between(-0.05, 0.2),
                 aside = draws.between(-0.1, 0.1), q_a = draws.between(-3, 3),
                 q_b = draws.between(-3, 3), a = draws.between(-0.3, 0.3),
                 b = draws.between(-0.3, 0.3), share = draws.between(0.02, 0.5);
    const auto five = five_bar<T>(base, links, V(away, aside), i % 3 == 0 ? "+-" : "++",
                                  i % 5 < 2 ? Side::Left : Side::Right);
    const V start(q_a, q_b), turn(a, b);
    const auto from = five.forward(vec<T>(start)),
               there = five.forward(vec<T>(start + turn * share)),
               to = five.forward(vec<T>(start + turn));
    if (!from || !there || !to)
      continue;
    const double size = links[0] + links[1] + links[2] + links[3] + V(away, aside).magnitude(),
                 step = 0.0043633231 * size;
    const T radius = static_cast<T>((thin ? 0.05 : 1.5) * step), keep = static_cast<T>(1.5 * step);
    const auto far = [&](const auto &pose) { return pose->tool.distance(there->tool); };
    if (far(from) <= radius || far(to) <= radius)
      continue; // it would begin or end in it
    using Space = Workspace<FiveBar<T>>;
    const Space space(
        five, {.limits = {{.name = "post",
                           .rule = Clearance<T>{{.body = Body::Tool, .outline = {vec<T>(V(0, 0))}},
                                                {.outline = {there->tool}, .radius = radius}},
                           .keep = keep}}});
    REQUIRE(space.is_valid());
    const auto move = space.check_move(*from, *to);
    CAPTURE(i);
    if (thin)
      CHECK_FALSE((move.ok() && move.inside));
    else
      CHECK_FALSE(move.ok());
    asked++;
    close += far(from) <= radius + keep;
  }
  CHECK(asked > 300);
  CHECK(close > 20);
}

TEST_CASE_TEMPLATE("nor in the worst single steps that were found", T, float, double) {
  // by climbing from random ones: beside a fold, where rounding by far less than a step puts the
  // joint several steps off, the more so with pivots far from the origin or with fine steps
  constexpr auto Coupler = espp::linkage::Link::Coupler, Rocker = espp::linkage::Link::Rocker;
  const std::vector<FiveMove> fives{
      {.pivot_a = V(20, 0),
       .pivot_b = V(20.03855896, -0.021087070927),
       .links = {0.0221452154219, 0.404369056225, 0.0225603003055, 0.405325710773},
       .tool = V(0.264948308468, -5.7813787862e-05),
       .bends = "+-",
       .from = V(-0.464634031057, 2.63276219368),
       .to = V(-0.466420203447, 2.63461065292)},
      {.pivot_a = V(5, 0),
       .pivot_b = V(5.04464769363, -0.146396487951),
       .links = {0.0768599584699, 0.0636294335127, 0.0767478123307, 0.0625289231539},
       .tool = V(2.83458948135, -0.982383191586),
       .bends = "-+",
       .from = V(-1.2657623291, 1.87019824982),
       .to = V(-1.26527559757, 1.86971986294)},
      {.pivot_a = V(10, 0),
       .pivot_b = V(10.0927171707, -0.0717518106103),
       .links = {0.0534637905657, 0.0375435762107, 0.062719963491, 0.0364818200469},
       .tool = V(0.371176451445, -0.391411244869),
       .bends = "--",
       .from = V(-0.651432216167, 2.47537684441),
       .to = V(-0.650748848915, 2.4746966362)},
      {.pivot_a = V(0, 0),
       .pivot_b = V(-0.212426379323, -0.252630412579),
       .links = {0.0690977498889, 0.0326550453901, 0.260531336069, 0.03313254565},
       .tool = V(1.95632648468, 0.779739618301),
       .bends = "--",
       .from = V(-2.29836058617, 0.879170536995),
       .to = V(-2.298350811, 0.879167199135),
       .max_step = 0.002},
      {.pivot_a = V(0, 0),
       .pivot_b = V(0.63218832016, 0.0074538490735),
       .links = {0.354136347771, 0.578378140926, 0.279618948698, 0.579867780209},
       .tool = V(0.262826561928, 0.446104943752),
       .bends = "+-",
       .from = V(0.0209808796644, 3.14184165001),
       .to = V(0.0209950059652, 3.14182710648),
       .max_step = 0.0003},
      {.pivot_a = V(0, 0),
       .pivot_b = V(0.123709961772, -0.128981873393),
       .links = {0.0812643542886, 0.0302412472665, 0.0985348150134, 0.0313162021339},
       .tool = V(0.19960360229, 0.195829644799),
       .bends = "++",
       .from = V(5.46837759018, 8.62542438507),
       .to = V(5.46838140488, 8.6254196167),
       .max_step = 0.0001},
  };
  for (const auto &m : fives) {
    const auto five = machine<T>(m);
    const auto from = five.forward(vec<T>(m.from)), to = five.forward(vec<T>(m.to));
    CAPTURE(m.max_step);
    CAPTURE(m.pivot_a.x());
    REQUIRE(from);
    REQUIRE(to);
    CHECK(furthest_unseen(five, *from, *to, false, V(0, 0), m.max_step) < 1.5);
    CHECK(furthest_unseen(five, *to, *from, false, V(0, 0), m.max_step) < 1.5);
  }
  const std::vector<FourMove> fours{
      {.pivot_a = V(2.02676820755, 0.00425365380943),
       .pivot_b = V(2, 0),
       .links = {0.0266544427723, 0.130686342716, 0.131136342883},
       .tool_link = Coupler,
       .tool = V(0.058390930295, 4.22921730205e-05),
       .from = -2.98315310478,
       .to = -2.98331999779},
      {.pivot_a = V(-0.0336430370808, 0.0211383290589),
       .pivot_b = V(0, 0),
       .links = {0.0395796261728, 0.0260596945882, 0.0262131206691},
       .tool_link = Rocker,
       .tool = V(0.194604158401, 0.0971778482199),
       .from = -0.560693323612,
       .to = -0.560695052147,
       .max_step = 0.0005},
      {.pivot_a = V(0.156625032425, -0.00764495786279),
       .pivot_b = V(0, 0),
       .links = {0.157578155398, 0.121634811163, 0.122401483357},
       .tool_link = Rocker,
       .tool = V(0.396561414003, -0.434990972281),
       .from = 3.09277486801,
       .to = 3.09278964996,
       .max_step = 0.0015},
  };
  for (const auto &m : fours) {
    const auto four = machine<T>(m);
    const auto from = four.forward(static_cast<T>(m.from)), to = four.forward(static_cast<T>(m.to));
    CAPTURE(m.max_step);
    CAPTURE(m.pivot_b.x());
    REQUIRE(from);
    REQUIRE(to);
    CHECK(furthest_unseen(four, *from, *to, 0, m.max_step) < 1.5);
    CHECK(furthest_unseen(four, *to, *from, 0, m.max_step) < 1.5);
  }
}

TEST_CASE("knees that pass nearer than float can tell are not let past") {
  // cranks end to end, a few micrometres longer than what is between the pivots or shorter: which
  // side they pass on is known in float, but not well enough where that puts the joint
  const auto passes = [](auto scalar, double gap, double max_step) {
    using T = decltype(scalar);
    const auto five = five_bar<T>(0.2 + gap, {0.1, 0.15, 0.1, 0.15}, V(0, 0), "+-", Side::Left);
    const auto from = five.forward(vec<T>(V(-0.04, std::numbers::pi + 0.04))),
               to = five.forward(vec<T>(V(0.04, std::numbers::pi - 0.04)));
    REQUIRE(from);
    REQUIRE(to);
    const Workspace<FiveBar<T>> space(five, {.max_step = static_cast<T>(max_step)});
    const auto there = space.check_move(*from, *to), back = space.check_move(*to, *from);
    CHECK(there.ok() == back.ok());
    CHECK((there.ok() || there.check.reason == espp::linkage::Reason::NoPose));
    return there.ok();
  };
  CHECK(passes(0.0, 5e-6, 0.0043633231));
  CHECK_FALSE(passes(0.0f, 5e-6, 0.0043633231)); // (see the class docs: about 1.3e-5 here)
  CHECK(passes(0.0f, 4e-5, 0.0043633231));
  CHECK(passes(0.0, 4e-5, 0.001)); // it is as many times further as the steps are finer
  CHECK_FALSE(passes(0.0f, 2e-5, 0.001));
  CHECK(passes(0.0f, 2e-4, 0.001));
}

TEST_CASE("nor on a line along which an arm stays folded, in float") {
  // which puts its knee off by a third of a millimetre: that far apart the knees seem, and meet
  const FiveMove m{.pivot_b = V(0.594412088, 0),
                   .links = {0.297206044, 0.241342932, 0.297206044, 0.241342932},
                   .tool = V(-0.283985257, 0.176729158),
                   .bends = "+-",
                   .from = V(-0.000130045477, -3.14146261),
                   .to = V(0.000130045477, -3.1417227)};
  const auto five = machine<float>(m);
  const auto from = five.forward(vec<float>(m.from)), to = five.forward(vec<float>(m.to));
  REQUIRE(from);
  REQUIRE(to);
  CHECK(furthest_unseen(five, *from, *to, true, V(0, 0), m.max_step) < 1.5);
  CHECK(furthest_unseen(five, *to, *from, true, V(0, 0), m.max_step) < 1.5);
}

TEST_CASE("nor with a link far shorter than the one it is pinned to, in float") {
  // the solver has where they are pinned from the longer one's length squared, so rounding puts
  // it off by as many times more as that is longer: a rocker of a thousandth of the coupler
  const FourBar<float> four({.pivot_b = vec<float>(V(0.0075533013, 0.00057042035)),
                             .crank = 0.0067061856f,
                             .coupler = 0.0080832029f,
                             .rocker = 9.741797e-06f,
                             .closure = Side::Left,
                             .tool_link = espp::linkage::Link::Rocker,
                             .tool = vec<float>(V(0.043974094, 0.0002148682))});
  const auto start = four.forward(-1.1208677f), end = four.forward(-1.1208599f);
  REQUIRE(start);
  REQUIRE(end);
  CHECK(furthest_unseen(four, *start, *end, 0, 0.0043633231) < 1.5);
  CHECK(furthest_unseen(four, *end, *start, 0, 0.0043633231) < 1.5);
  // and lines that end with arm A straight, the tool next to its knee
  const FiveMove straight[]{{.pivot_b = V(-0.0049193357, 0.00051709625),
                             .links = {0.0010182481, 0.00052457023, 0.0045832871, 0.0011824138},
                             .tool = V(-0.0005256593, 1.5247355e-08),
                             .bends = "--",
                             .from = V(1.870976, 0.24170674),
                             .to = V(-0.00029928377, 0.00097441283)}, // the tool
                            {.pivot_b = V(0.10737799, -1.0036414),
                             .links = {1.0094576, 0.13341539, 0.60139591, 0.24088001},
                             .tool = V(-0.13465795, -8.9348236e-05),
                             .bends = "++",
                             .from = V(-2.0478404, 2.3155883),
                             .to = V(-0.4628529, -0.89849234)}};
  for (const auto &m : straight) {
    const auto five = machine<float>(m);
    const auto from = five.forward(vec<float>(m.from));
    REQUIRE(from);
    auto to = *from;
    to.tool = vec<float>(m.to);
    CHECK(furthest_unseen(five, *from, to, true, V(0, 0), m.max_step) < 1.5);
  }
}

TEST_CASE("how long it looks grows with the way, however hard that is to follow") {
  int looked = 0; // at the poses that are allowed: about half of all
  const auto check = [&]<typename T>(T, const FiveMove &m, bool back = false) {
    using Space = Workspace<FiveBar<T>>;
    const auto five = machine<T>(m);
    const auto from = five.forward(vec<T>(m.from));
    REQUIRE(from);
    looked = 0;
    typename Space::Custom count([&](const typename Space::Pose &) {
      looked++;
      return T(1);
    });
    const Space space(five, {.limits = {{.name = "looked at", .rule = count}},
                             .max_step = static_cast<T>(m.max_step)});
    REQUIRE(space.is_valid());
    if (!back)
      return space.check_line(*from, vec<T>(m.to)).ok(); // (m.to is the tool here)
    const auto end = five.inverse(vec<T>(m.to));
    return end && space.check_line(*end, from->tool).ok();
  };
  // knees that pass a few micrometres apart, with the tool on the joint and half a metre off:
  // every one of its 643 steps has to be about as short as they get, which was 1.8 million poses
  FiveMove slow{
      .pivot_a = V(-73.791473388671875, 180.78485107421875),
      .pivot_b = V(-73.792449951171875, 180.783447265625),
      .links = {455.85623168945312, 507.8309326171875, 455.85623168945312, 507.83163452148438},
      .tool = V(0, 0),
      .bends = "--",
      .from = V(-0.17395751178264618, -0.17394819855690002),
      .to = V(1246.8883056640625, -69.334800720214844)};
  CHECK_FALSE(check(0.0f, slow));
  CHECK(looked > 500);
  CHECK(looked < 16384 + 128 * 643);
  // nor is it for longer than the links could reach when the target is a lot further
  slow.to = slow.to * 1000;
  CHECK_FALSE(check(0.0f, slow));
  CHECK(looked < 16384 + 128 * 8 / slow.max_step);
  // but one that is hard to follow only where it begins, or where it ends, may take a few
  // thousand poses there
  const FiveMove hard{
      .pivot_b = V(-0.62934637069702148, -1.1980658769607544),
      .links = {0.70880657434463501, 0.5351213812828064, 0.70754098892211914, 0.43137401342391968},
      .tool = V(-0.033234730362892151, -0.51011145114898682),
      .bends = "+-",
      .from = V(-0.7835465669631958, 1.3353842496871948),
      .to = V(0.090926229953765869, 0.10111837834119797),
      .closure = Side::Right};
  CHECK(check(0.0f, hard));
  CHECK(looked > 3000);
  CHECK(check(0.0f, hard, true));
  CHECK(looked > 3000);
  // even one of a single step
  CHECK(check(0.0, {.pivot_a = V(0.011436941842385138, 0.00015222646262818743),
                    .pivot_b = V(0.014772630308697649, -0.00437401168727144),
                    .links = {0.00057769470570122447, 0.0073186391137369583, 0.0050449002034863282,
                              0.0073186323318687376},
                    .tool = V(0, 0),
                    .bends = "+-",
                    .from = V(-0.93568234465137656, 8.4890843311926965),
                    .to = V(0.016129691577286043, -0.0061983782202343967),
                    .closure = Side::Right}));
  CHECK(looked > 4500);
  // and so may the lines of ordinary machines that took the most for their length: 1346 poses for
  // 2 steps, and 42000 for 592 fine ones
  CHECK(check(0.0f, {.pivot_b = V(-0.14964748919010162, 0.18668140470981598),
                     .links = {0.85473930835723877, 0.96151334047317505, 0.85473930835723877,
                               0.96151334047317505},
                     .tool = V(-0.12100712954998016, 0.098653711378574371),
                     .bends = "+-",
                     .from = V(0.39473387598991394, 1.2127760648727417),
                     .to = V(0.0035397913306951523, 0.013225644826889038)}));
  CHECK(looked > 600);
  CHECK(check(0.0, {.pivot_b = V(0.10899773086755071, -0.0038583835205036518),
                    .links = {0.98396110522301328, 0.96093104346012859, 0.98396110522301328,
                              0.96093104346012859},
                    .tool = V(0, 0),
                    .bends = "++",
                    .from = V(-1.5715153751282638, -1.8897256528730546),
                    .to = V(-0.058521708428309061, -0.023518793746432842),
                    .max_step = 0.0003,
                    .closure = Side::Right}));
  CHECK(looked > 18000);
}

TEST_CASE_TEMPLATE("nor wherever else it was searched for", T, float, double) {
  // moves and lines past the place where the knees meet or are nearest, or the crank's pin and
  // pivot B: with arms that end to end are just as long as the base, and links that fold there
  Draws draws(1032);
  double most = 0;
  int looked = 0, allowed = 0;
  for (int i = 0; i < 500; i++) {
    const bool line = i % 2 == 0;
    const double arm = draws.between(0.04, 0.3), longer = draws.small(1e-5, 2e-3),
                 other = i % 3 == 0 ? arm : arm * (1 + longer), distal = draws.between(0.05, 0.5),
                 by = draws.small(1e-5, 0.02), differ = i % 5 < 3 ? 0 : by,
                 gap = draws.small(1e-9, 1e-4),
                 base = arm + other + std::abs(differ) + (i % 4 == 0 ? 0 : gap),
                 max_step = i % 7 == 0   ? 0.02
                            : i % 7 == 1 ? 0.0015
                                         : 0.0043633231;
    const std::string bends{draws.coin() ? '+' : '-', draws.coin() ? '+' : '-'};
    const V out = draws.in_box(0.2);
    const Side closure = draws.coin() ? Side::Left : Side::Right;
    const auto five = five_bar<T>(base, {arm, distal, other, distal + differ},
                                  i % 3 == 0 ? V(0, 0) : out, bends.c_str(), closure);
    const double off_a = std::abs(draws.small(3e-4, 0.02)),
                 off_b = std::abs(draws.small(3e-4, 0.02));
    const V error(i % 11 < 5 ? 0 : off_a, i % 13 < 7 ? 0 : off_b);
    // so that one of the poses with an error gets there, the arms turning against each other
    const int which = static_cast<int>(draws.between(0, 9));
    const V there(error.x() * (which % 3 - 1), std::numbers::pi + error.y() * (which / 3 - 1));
    const double turn = draws.small(0.1, 3) * max_step, first = draws.between(0, 1),
                 uneven = draws.small(1e-4, 0.5);
    const V way(turn, -turn * (i % 3 == 0 ? 1 : 1 + uneven));
    const auto from = five.forward(vec<T>(there - way * first)),
               to = five.forward(vec<T>(there + way * (1 - first)));
    if (!from || !to)
      continue;
    const double steps = furthest_unseen(five, *from, *to, line, error, max_step);
    CAPTURE(i);
    CHECK(steps < 1.5);
    most = std::max(most, steps);
    looked++;
  }
  CHECK(looked > 50);
  for (int i = 0; i < 300; i++) {
    // a kite, or one whose links line up, with a long tool
    const double crank = draws.between(0.05, 0.4), coupler = draws.between(0.01, 0.3),
                 another = draws.between(0.01, 0.3), rocker = i % 2 == 0 ? coupler : another,
                 longer = draws.small(1e-8, 1e-2), gap = draws.small(1e-8, 1e-3),
                 base =
                     i % 2 == 0 ? crank * (1 + longer) : crank + std::abs(coupler - rocker) + gap,
                 max_step = i % 7 == 0   ? 0.02
                            : i % 7 == 1 ? 0.0015
                                         : 0.0043633231,
                 off = std::abs(draws.small(3e-4, 0.02)), error = i % 3 != 0 ? 0 : off;
    const V tool = draws.in_box(0.6);
    const auto length = [](double value) { return static_cast<T>(value); };
    const FourBar<T> four(
        {.pivot_a = vec<T>(V(0, 0)),
         .pivot_b = vec<T>(V(base, 0)),
         .crank = length(crank),
         .coupler = length(coupler),
         .rocker = length(rocker),
         .closure = i % 4 < 2 ? Side::Left : Side::Right,
         .tool_link = draws.coin() ? espp::linkage::Link::Rocker : espp::linkage::Link::Coupler,
         .tool = vec<T>(tool)});
    const double turn = draws.small(0.1, 6) * max_step, first = draws.between(0, 1),
                 there = error * (static_cast<int>(draws.between(0, 3)) - 1);
    if (four.config().template cast<double>().opposite_links_equal())
      continue;
    const auto from = four.forward(length(there - turn * first)),
               to = four.forward(length(there + turn * (1 - first)));
    if (!from || !to)
      continue;
    const double steps = furthest_unseen(four, *from, *to, error, max_step);
    CAPTURE(i);
    CHECK(steps < 1.5);
    most = std::max(most, steps);
    looked++;
    allowed +=
        Workspace<FourBar<T>>(four, {.max_step = length(max_step)}).check_move(*from, *to).ok();
  }
  CHECK(looked > 170);
  CHECK(allowed > 60); // it is not by refusing them all
  CHECK(most > 0.4);   // nor by not looking (half a step is a point halfway)
}

TEST_CASE_TEMPLATE("a link turns no more than it is said to", T, float, double) {
  // two links from one place to another that goes along a parabola, their ends near each other
  // or as far apart as they reach, or nearly: against their directions all along it. It is told
  // what the solver makes of ends that are off by as much as rounding may have them.
  using espp::linkage::detail::angle_of;
  using espp::linkage::detail::chain_turns;
  using espp::linkage::detail::direction;
  using espp::linkage::detail::LinkPair;
  using espp::linkage::detail::most_turned;
  using espp::linkage::detail::Span;
  const auto to = [](double value) { return static_cast<T>(value); };
  Draws draws(7);
  int known = 0, tight = 0;
  for (int i = 0; i < 12000; i++) {
    const double one = to(draws.between(0.05, 0.4)), // (as long as T has them)
        ratio = i % 7 < 4 ? draws.size(0.2, 5) : draws.size(1e-3, 1e3),
                 other = i % 3 == 0 ? one : static_cast<double>(to(one * ratio)), first = one,
                 second = other, nearest = std::abs(first - second), furthest = first + second,
                 into = std::exp(draws.between(std::log(1e-8), 0)) * 0.99,
                 apart = i % 2 == 0 ? nearest + (furthest - nearest) * into
                                    : furthest - (furthest - nearest) * into,
                 goes = std::min(first, second) * draws.size(1e-8, 0.3),
                 bends = goes * draws.between(0, 1),
                 moved = i % 4 == 0 ? 0 : draws.size(1e-7, 1e-4),
                 // (and by the rounding of the place that it is told)
        off = moved + furthest * std::numeric_limits<T>::epsilon();
    const double a = draws.between(-3, 3), b = draws.between(-3, 3), c = draws.between(-3, 3),
                 d = draws.between(-3, 3);
    const V middle = direction(a) * apart, way = direction(b) * goes,
            bow = direction(c) * (i % 5 == 0 ? 0 : bends), // its second derivative
        shift = direction(d) * moved;
    const auto at = [&](double share) {
      return middle + way * (share - 0.5) + bow * (share * (share - 1) / 2);
    };
    // both links' directions along the way, or none where they do not reach
    double low[2], high[2], start[2], end[2], stray[2] = {0, 0};
    bool closes = true;
    constexpr int kLooks = 100;
    std::array<std::array<double, kLooks + 1>, 2> angles{};
    for (int k = 0; k <= kLooks && closes; k++) {
      const V tip = at(static_cast<double>(k) / kLooks),
              pin = where_links_meet(V(0, 0), first, tip, second, true);
      closes = std::isfinite(pin.x());
      for (int which = 0; which < 2 && closes; which++) {
        const double angle = angle_of(which == 0 ? pin : tip - pin);
        angles[which][k] = k == 0 ? angle : espp::unwrap_angle(angle, angles[which][k - 1]);
      }
    }
    const V told = at(1) + shift;
    espp::Vector2d<T> pin;
    if (!closes || !LinkPair<T>(to(first), to(second), to(off)).pin({}, vec<T>(told), true, pin))
      continue;
    for (int which = 0; which < 2; which++) {
      const auto &all = angles[which];
      start[which] = all.front();
      end[which] = all.back();
      low[which] = *std::min_element(all.begin(), all.end());
      high[which] = *std::max_element(all.begin(), all.end());
      for (int k = 0; k <= kLooks; k++)
        stray[which] = std::max(stray[which], std::abs(all[k] - start[which] -
                                                       (end[which] - start[which]) * k / kLooks));
    }
    const double bent = bow.magnitude() / 8;
    const Span<T> span{vec<T>(told), vec<T>(way), to(bent), to(bent), to(off)};
    const T infinity = std::numeric_limits<T>::infinity();
    CAPTURE(i);
    // the closer look by itself, told no more than how far off that place is: what it rounds by
    // itself is its own business
    const auto place = vec<T>(told);
    const double by = V(place.x(), place.y()).distance(at(1)) * 1.0001;
    const Span<T> known_to{place, vec<T>(way), to(bent), to(bent), to(by)};
    for (int which = 0; which < 2; which++) {
      const auto closer = which == 0 ? most_turned(to(first), to(second), known_to)
                                     : most_turned(to(second), to(first), known_to);
      CHECK(static_cast<double>(closer.most) * 1.01 + 1e-6 >= high[which] - low[which]);
    }
    for (const T enough : {infinity, T(0)}) { // without a closer look and with one
      const auto turns =
          chain_turns<T>({to(first), to(second)}, {pin, vec<T>(told) - pin}, span,
                         {vec<T>(way + bow / 2), to((way + bow / 2).magnitude() + bow.magnitude()),
                          to(bow.magnitude())},
                         to(end[0] - start[0]), {enough, enough});
      for (int which = 0; which < 2; which++) {
        CAPTURE(which);
        // (rounding by a good part of a link also changes a little how fast it turns there)
        const double most = static_cast<double>(turns[which].most) * 1.01 + 1e-6,
                     beyond = static_cast<double>(turns[which].beyond) * 1.01 + 1e-6,
                     uneven = static_cast<double>(turns[which].stray) * 1.01 + 1e-6,
                     further = std::max(start[which], end[which]),
                     nearer = std::min(start[which], end[which]);
        CHECK(most >= high[which] - low[which]);
        CHECK(beyond >= high[which] - further);
        CHECK(beyond >= nearer - low[which]);
        CHECK(uneven >= stray[which]);
        // and how far the solver can have put it from where it is
        const auto seen = which == 0 ? pin : vec<T>(told) - pin;
        CHECK(static_cast<double>(turns[which].off) * 1.01 + 1e-6 >=
              std::abs(std::remainder(angle_of(V(seen.x(), seen.y())) - end[which],
                                      2 * std::numbers::pi)));
        known += std::isfinite(turns[which].most);
        tight += static_cast<double>(turns[which].most) <
                 4 * (high[which] - low[which]) + 4 * std::sqrt(off);
      }
    }
  }
  CHECK(known > 15000);
  CHECK(tight > known / 2); // (it does not say that they may turn a lot when they do not)
  // ends that can have met, or that rounding can have made so
  const auto turned = [&](const V &before, const V &now, double stray, double off) {
    return static_cast<double>(
        most_turned<T>(T(0.2), T(0.2),
                       {vec<T>(now), vec<T>(now - before), to(stray), to(stray), to(off)})
            .most);
  };
  CHECK(turned(V(1e-3, 0), V(1e-3, 1e-4), 0, 0) < 0.2);
  CHECK(std::isinf(turned(V(1e-3, 0), V(-1e-3, 0), 0, 0)));
  CHECK(std::isinf(turned(V(1e-3, 0), V(1e-3, 1e-4), 2e-3, 0)));
  CHECK(std::isinf(turned(V(1e-3, 0), V(1e-3, 1e-4), 0, 1.1e-3)));
  CHECK(std::isinf(turned(V(kNan, 0), V(1e-3, 0), 0, 0)));
  // straight out past where the second link is square to the way there, and the first turned
  // aside the most: from acos(0.8056) to acos(0.7454) and back to acos(0.8214)
  const auto aside =
      most_turned<T>(T(0.3), T(0.2), {vec<T>(V(0.35, 0)), vec<T>(V(0.2, 0)), 0, 0, 0});
  CHECK(static_cast<double>(aside.most) > std::acos(0.7454) - std::acos(0.8214));
  CHECK(static_cast<double>(aside.most) < 0.13);
  CHECK(static_cast<double>(aside.beyond) > std::acos(0.7454) - std::acos(0.8056) - 1e-3);
  // and past there, where it turns the more the further out they are: rounding may have them so
  const auto past = most_turned<T>(T(0.0671), T(0.0116),
                                   {vec<T>(V(0.0676, 0)), vec<T>(V(8e-4, 0)), 0, 0, T(2e-4)});
  const auto angle_at = [](double apart) {
    return std::acos((0.0671 * 0.0671 + apart * apart - 0.0116 * 0.0116) / (2 * 0.0671 * apart));
  };
  CHECK(static_cast<double>(past.most) > (angle_at(0.0670) - angle_at(0.0678)) * 0.999);
  // and a way to the side, which goes out or in as well when the ends are off to that side
  const auto sideways =
      most_turned<T>(T(0.2), T(0.9), {vec<T>(V(0.75, 0)), vec<T>(V(0, 1e-3)), 0, 0, T(4e-3)});
  const auto turned_to = [](const V &end) {
    const double apart = end.magnitude();
    return angle_of(end) + std::acos((0.2 * 0.2 + apart * apart - 0.9 * 0.9) / (2 * 0.2 * apart));
  };
  CHECK(static_cast<double>(sideways.most) >
        std::abs(turned_to(V(0.75, -4e-3)) - turned_to(V(0.75, -5e-3))) * 0.999);
  // Beside a fold rounding counts by its root, and by no more than the step is long: 1e-6 on the
  // way out from a gap of 1e-3 turns it by about as much more, 1e-6 from the fold by the root.
  const auto out = [&](double gap, double goes, double off) {
    return static_cast<double>(
        most_turned<T>(T(0.25), T(0.15),
                       {vec<T>(V(0.1 + gap + goes, 0)), vec<T>(V(goes, 0)), 0, 0, to(off)})
            .most);
  };
  const double root = std::sqrt(2 * 0.15 / (0.25 * 0.1) * 1e-6); // 3.5e-3 rad
  CHECK(out(1e-3, 1e-6, 1e-6) < 0.05 * root);
  CHECK(out(1e-6, 1e-6, 1e-6) > 0.85 * root); // (in float the place itself is rounded)
  CHECK(out(1e-6, 1e-6, 1e-6) < 1.05 * root);
  CHECK(out(1e-6, 1e-6, 0) < 0.5 * root);
  // and how large their cross product has to be for them to turn no more than so much
  using espp::linkage::detail::calm_squared;
  int calm = 0;
  for (int i = 0; i < 20000; i++) {
    const double first = draws.between(0.05, 0.4), second = draws.between(0.05, 0.4),
                 most = draws.between(0.01, 0.2),
                 apart = draws.between(std::abs(first - second), first + second),
                 goes = std::exp(draws.between(std::log(1e-5), std::log(0.05))),
                 off = i % 2 == 0 ? 0 : std::exp(draws.between(std::log(1e-6), std::log(1e-3))),
                 a = draws.between(-3, 3), b = draws.between(-3, 3);
    // (told where it is with the rounding, and is where it is without)
    const V told(apart, 0), now = told + direction(b) * off, before = now + direction(a) * goes;
    const V pin = where_links_meet(V(0, 0), first, now, second, true),
            was = where_links_meet(V(0, 0), first, before, second, true),
            seen = where_links_meet(V(0, 0), first, told, second, true);
    const double across = seen.cross(told - seen);
    if (!(across * across > static_cast<double>(calm_squared<T>(to(first), to(second), to(goes),
                                                                to(off), T(0), to(most)))))
      continue;
    calm++;
    CAPTURE(i);
    CHECK(std::abs(std::remainder(angle_of(was) - angle_of(pin), 2 * std::numbers::pi)) <=
          most * 1.0001);
  }
  CHECK(calm > 2000);
  CHECK(std::isinf(calm_squared<T>(T(0.2), T(0.2), T(1e-3), 0, 0, 0)));
}

TEST_CASE_TEMPLATE("a line from an arm that is exactly straight is followed", T, float, double) {
  // with the other all but straight as well, whose joint goes with the first one's: that turns
  // fast at first, and how far is known. Any of these was refused with a bound that took it to
  // be anywhere it can turn to.
  struct Line {
    FiveMove machine{};
    V to{};
  };
  const std::vector<Line> lines{
      {.machine = {.pivot_b = V(-0.287359639707, 0.188109879054),
                   .links = {0.182036249439, 0.102721319903, 0.138586014859, 0.181289156615},
                   .tool = V(0.185817912217, -0.0745839634118),
                   .bends = "+-",
                   .from = V(2.2802397539, 1.95090681835)},
       .to = V(-0.261131396608, 0.24826357923)},
      {.machine = {.pivot_b = V(0.0721840892219, -0.0326283745962),
                   .links = {0.103163001487, 0.302714200912, 0.103163001487, 0.302714200912},
                   .tool = V(-0.0474515462973, 0.0948601089516),
                   .bends = "-+",
                   .from = V(-1.57267246251, -2.40972072611)},
       .to = V(-0.118734643617, -0.248306033672)},
      {.machine = {.pivot_b = V(-0.0473700130691, -0.062293590248),
                   .links = {0.276789385023, 0.203927209217, 0.285022727288, 0.254445532547},
                   .tool = V(0.0172015023311, 0.0310028308183),
                   .bends = "-+",
                   .from = V(1.74600323129, 1.53570801082)},
       .to = V(-0.132461768442, 0.417401167098)},
  };
  for (const auto &line : lines) {
    const auto five = machine<T>(line.machine);
    const auto from = five.forward(vec<T>(line.machine.from));
    const auto to = five.inverse(vec<T>(line.to));
    CAPTURE(line.to.x());
    REQUIRE(from);
    REQUIRE(to);
    const Workspace<FiveBar<T>> space(five, {});
    CHECK(space.check_line(*from, to->tool).ok());
    CHECK(space.check_line(*to, from->tool).ok());
    if (std::is_same_v<T, double>) { // (float does not know the arms well enough for each)
      const Workspace<FiveBar<T>> off(five, {.joint_error = vec<T>(V(0.003, 0.003))});
      CHECK(off.check_line(*from, to->tool).ok());
    }
  }
}

TEST_CASE_TEMPLATE("a crossed parallelogram's joint is followed past its line", T, float, double) {
  // the nearer its crank is to its base in length, the faster it goes round there: the joint is
  // its crank's pin and its base, mirrored in the line from that pin to pivot B
  for (const double shorter : {0.05, 0.01, 0.001, 1e-4}) {
    const double base = 0.3, crank = base - shorter;
    for (const auto tool_link : {espp::linkage::Link::Rocker, espp::linkage::Link::Coupler}) {
      const bool on_rocker = tool_link == espp::linkage::Link::Rocker;
      const V tool(0.1, 0.05);
      const FourBar<T> four({.pivot_a = vec<T>(V(0, 0)),
                             .pivot_b = vec<T>(V(base, 0)),
                             .crank = static_cast<T>(crank),
                             .coupler = static_cast<T>(base),
                             .rocker = static_cast<T>(crank),
                             .closure = Side::Right,
                             .tool_link = tool_link,
                             .tool = vec<T>(tool)});
      std::vector<double> looked;
      using Pose = typename FourBar<T>::Pose;
      const Workspace<FourBar<T>> space(
          four, {.limits = {{.name = "looked at",
                             .rule = typename Workspace<FourBar<T>>::Custom([&](const Pose &pose) {
                               looked.push_back(static_cast<double>(pose.q));
                               return T(1);
                             })}}});
      REQUIRE(space.is_valid());
      const auto from = four.forward(T(-0.0503)), to = four.forward(T(0.0497));
      REQUIRE(from);
      REQUIRE(to);
      CAPTURE(shorter);
      CHECK(space.check_move(*from, *to).ok());
      const auto places = [&](double q) {
        const V pin = espp::linkage::detail::direction(q) * crank, line = V(base, 0) - pin,
                coupler = line * (2 * line.x() * base / line.magnitude_squared()) - V(base, 0),
                joint = pin + coupler,
                along = on_rocker ? (joint - V(base, 0)) / crank : coupler / base;
        return std::array<V, 2>{joint, joint + along * tool.x() + along.perpendicular() * tool.y()};
      };
      double most = 0;
      for (size_t i = 1; i < looked.size(); i++) {
        const auto a = places(looked[i - 1]), b = places(looked[i]);
        for (int part = 1; part < 32; part++) {
          const auto there = places(looked[i - 1] + (looked[i] - looked[i - 1]) * part / 32);
          for (size_t point = 0; point < there.size(); point++)
            most = std::max(
                most, std::min(there[point].distance(a[point]), there[point].distance(b[point])));
        }
      }
      CHECK(most < 1.5 * 0.0043633231 * (2 * base + 2 * crank + tool.magnitude()));
      CHECK(looked.size() < 2000);
    }
  }
}

TEST_CASE("a crossed parallelogram passes its line with fine steps in float") {
  // its joint is known as well there as anywhere: a mirror image, and no root of a difference
  for (const double crank : {0.05, 0.1, 0.25}) {
    for (const auto tool_link : {espp::linkage::Link::Rocker, espp::linkage::Link::Coupler}) {
      const FourBar<float> four({.pivot_a = vec<float>(V(0, 0)),
                                 .pivot_b = vec<float>(V(0.3, 0)),
                                 .crank = static_cast<float>(crank),
                                 .coupler = 0.3f,
                                 .rocker = static_cast<float>(crank),
                                 .closure = Side::Right,
                                 .tool_link = tool_link,
                                 .tool = vec<float>(V(0.1, 0.05))});
      const auto from = four.forward(-0.0503f), to = four.forward(0.0497f);
      REQUIRE(from);
      REQUIRE(to);
      for (const double max_step : {0.0043633231, 0.001, 0.0003, 0.0001}) {
        CAPTURE(crank);
        CAPTURE(max_step);
        const Workspace<FourBar<float>> space(four, {.max_step = static_cast<float>(max_step)});
        CHECK(space.check_move(*from, *to).ok());
        CHECK(space.check_move(*to, *from).ok());
      }
    }
  }
}

TEST_CASE_TEMPLATE("a line may begin and end with an arm straight", T, float, double) {
  // where the speeds of the joints are not known, and that is no reason to refuse it
  using Vec = espp::Vector2d<T>;
  using espp::linkage::Bend;
  int lines = 0;
  for (const Side closure : {Side::Left, Side::Right}) {
    for (const Bend bend_b : {Bend::Ccw, Bend::Cw}) {
      const FiveBar<T> five({.pivot_a = Vec(0, 0),
                             .pivot_b = Vec(T(0.1), 0),
                             .proximal_a = T(0.25),
                             .distal_a = T(0.3),
                             .proximal_b = T(0.25),
                             .distal_b = T(0.3),
                             .tool = Vec(T(0.05), 0),
                             .bend_a = Bend::Ccw,
                             .bend_b = bend_b,
                             .closure = closure});
      const Workspace<FiveBar<T>> space(five, {});
      for (int i = 0; i < 40; i++) {
        const auto way = espp::linkage::detail::direction(static_cast<T>(0.8 + 0.02 * i));
        // arm A reaches 0.25 + 0.3 + 0.05
        const auto out = five.inverse(way * T(0.6 - 1e-7)), in = five.inverse(way * T(0.5));
        if (!out || !in)
          continue;
        lines++;
        CAPTURE(i);
        CHECK(space.check_line(*out, in->tool).ok());
        CHECK(space.check_line(*in, out->tool).ok());
      }
    }
  }
  CHECK(lines > 20);
}

TEST_CASE("a leg whose motors are on one axis moves with its knees together in few steps") {
  // they turn together, and are never far apart: that alone makes no step shorter
  const auto poses_looked_at = [](double base) {
    const Five leg({.pivot_a = V(0, 0),
                    .pivot_b = V(base, 0),
                    .proximal_a = 0.2,
                    .distal_a = 0.2,
                    .proximal_b = 0.2,
                    .distal_b = 0.2,
                    .bend_a = espp::linkage::Bend::Ccw,
                    .bend_b = espp::linkage::Bend::Ccw,
                    .closure = Side::Left});
    size_t looked = 0;
    const SeatSpace space(
        leg, {.limits = {{.name = "count", .rule = SeatSpace::Custom([&](const Five::Pose &) {
                                             looked++;
                                             return 1.0;
                                           })}}});
    const auto from = leg.forward(V(0.8, 0.8)), to = leg.forward(V(1.3, 1.3));
    REQUIRE(from);
    REQUIRE(to);
    CHECK(space.check_move(*from, *to).ok());
    return looked;
  };
  for (const double base : {1e-3, 1e-4, 1e-5}) {
    CAPTURE(base);
    CHECK(poses_looked_at(base) < 1000); // 116 even steps
  }
}

TEST_CASE("Conditioning keeps a move from where the distal links fold over each other") {
  // the knees come as close as the distal links differ, and part again
  for (const double longer : {-0.02, -0.002, -1e-4, -1e-6, 0.0, 1e-6, 1e-4, 0.002, 0.02}) {
    const double gap = std::abs(longer) * (1 + 1e-9);
    const Five five({.pivot_a = V(0, 0),
                     .pivot_b = V(0.2 + gap, 0),
                     .proximal_a = 0.1,
                     .distal_a = 0.15,
                     .proximal_b = 0.1,
                     .distal_b = 0.15 + longer,
                     .bend_a = espp::linkage::Bend::Ccw,
                     .bend_b = espp::linkage::Bend::Cw,
                     .closure = Side::Left});
    // far enough from it to be allowed where the move starts and ends
    const auto from = five.forward(V(-0.5, std::numbers::pi + 0.5));
    const auto to = five.forward(V(0.5, std::numbers::pi - 0.5));
    REQUIRE(from);
    REQUIRE(to);
    for (const double max_step : {0.001, 0.0043633231, 0.0277, 0.09}) {
      const SeatSpace space(
          five, {.limits = {{.name = "singular",
                             .rule = Conditioning<double>{.holding = 0.05, .moving = 0.05}}},
                 .max_step = max_step});
      CAPTURE(longer);
      CAPTURE(max_step);
      REQUIRE(space.check(*from).ok());
      REQUIRE(space.check(*to).ok());
      const auto move = space.check_move(*from, *to);
      CHECK(move.check.reason == SeatReason::Limit);
      CHECK(space.describe(move.check) == "singular");
      CHECK_FALSE(space.check_move(*to, *from).ok());
    }
  }
}

TEST_CASE("joint error: a pose that closes only by the tolerance is where it is") {
  // a kite whose pin passes pivot B, where in float it closes though the ends are nearer
  // than its links differ: the joint is a link's length from the pin there as well
  using F = espp::Vector2d<float>;
  using FourF = FourBar<float>;
  const FourF four({.pivot_a = F(0, 0),
                    .pivot_b = F(0.2f, 0),
                    .crank = 0.2f,
                    .coupler = 0.15f,
                    .rocker = 0.15001f,
                    .closure = Side::Left});
  // all round pivot B but for where the joint is on either side of that
  std::vector<F> ring;
  for (int i = 0; i <= 32; i++)
    ring.push_back(F(0.2f, 0) +
                   espp::linkage::detail::direction(static_cast<float>(0.35 + i * (5.58 / 32))) *
                       0.2f);
  for (int i = 32; i >= 0; i--)
    ring.push_back(F(0.2f, 0) +
                   espp::linkage::detail::direction(static_cast<float>(0.35 + i * (5.58 / 32))) *
                       0.1f);
  const Workspace<FourF> space(four, {.limits = {{.name = "ring",
                                                  .rule = PointRegion<float>{.point = Point::Joint,
                                                                             .outline = ring,
                                                                             .keep_out = true}}},
                                      .joint_error = 0.01f});
  REQUIRE(space.is_valid());
  int closes = 0;
  for (int i = -40; i <= 40; i++) {
    const float off = 5e-7f * static_cast<float>(i);
    const auto beside = four.forward(off); // the pose the error stands for
    const auto pose = four.forward(0.01f + off);
    REQUIRE(pose);
    CAPTURE(off);
    if (beside) {
      closes++;
      CHECK(beside->joint.distance(beside->crank_pin) == doctest::Approx(0.15).epsilon(0.001));
    }
    CHECK_FALSE(space.check(*pose).ok());
  }
  CHECK(closes > 40);
}

TEST_CASE("a thin line across a part that is not convex is as far in as it is") {
  using F = espp::Vector2d<float>;
  using FiveF = FiveBar<float>;
  const FiveF five(stem().config().cast<float>());
  const auto refuses = [&](const Part<float> &on_tool, const Part<float> &ground, float x,
                           float y) {
    const Workspace<FiveF> space(
        five, {.limits = {{.name = "line", .rule = Clearance<float>{on_tool, ground}}}});
    REQUIRE(space.is_valid());
    const auto pose = five.inverse(F(x, y));
    REQUIRE(pose);
    CHECK_FALSE(space.check(*pose).ok());
    CHECK(space.margin(0, *pose) < 0);
    // nor is there a way there
    const auto above = five.inverse(F(x, y + 0.002f));
    REQUIRE(above);
    CHECK(space.check(*above).ok());
    CHECK_FALSE(space.check_line(*above, F(x, y)).ok());
  };
  // both its ends stick out of a ridge on a frame many times the linkage's size
  for (const float half : {0.5f, 2.0f, 5.0f, 10.0f, 50.0f}) {
    for (const float width : {0.01f, 0.02f, 0.05f}) {
      for (float in : {0.06e-3f, 0.1e-3f, 0.15e-3f, 0.19e-3f, 0.25e-3f}) {
        const Part<float> bar{.body = Body::Tool, .outline = {F(-width, 0), F(width, 0)}};
        const Part<float> frame{.outline = {F(0.066f - half, 0.1997f), F(0.066f - half, -half),
                                            F(0.066f + half, -half), F(0.066f + half, 0.1997f),
                                            F(0.096f, 0.1997f), F(0.066f, 0.2f),
                                            F(0.036f, 0.1997f)}};
        CAPTURE(half);
        CAPTURE(width);
        CAPTURE(in);
        refuses(bar, frame, 0.066f, 0.2f - in);
      }
    }
  }
  // and the floor as a line, out of both sides of a foot
  for (const float half : {3.0f, 10.0f, 30.0f, 100.0f}) {
    for (const float in : {0.06e-3f, 0.1e-3f, 0.2e-3f, 0.3e-3f}) {
      const Part<float> foot{.body = Body::Tool,
                             .outline = {F(-0.02f, 0), F(0.04f, 0), F(0.04f, 0.02f), F(0, 0.02f),
                                         F(0, 0.06f), F(-0.02f, 0.06f)}};
      const Part<float> floor{.outline = {F(-half, 0.2f), F(half, 0.2f)}};
      CAPTURE(half);
      CAPTURE(in);
      refuses(foot, floor, 0.066f, 0.2f - in);
    }
  }
}

TEST_CASE("what is added all round a part overlaps as the part does") {
  // a pin a little too thick for the slot of a bracket: as deep in however far down it is
  const Part<double> bracket{.outline = {V(0, 0), V(0.1, 0), V(0.1, 0.1), V(0.07, 0.1),
                                         V(0.07, 0.03), V(0.03, 0.03), V(0.03, 0.1), V(0, 0.1)}};
  REQUIRE_FALSE(Bounds<double>::of(bracket).convex);
  const Part<double> slim{.outline = {V(0, 0)}, .radius = 0.019},
      thick{.outline = {V(0, 0)}, .radius = 0.022};
  for (double y = 0.055; y < 0.1; y += 0.005) {
    CHECK(gap_of(bracket, placed(0, 0), slim, placed(0.05, y)) == doctest::Approx(0.001));
    CHECK(gap_of(bracket, placed(0, 0), thick, placed(0.05, y)) == -kInfinity);
    CHECK(gap_of(thick, placed(0.05, y), bracket, placed(0, 0)) == -kInfinity);
  }
  // so it may not be driven further down
  const Part<double> pin{.body = Body::Tool, .outline = {V(0, 0)}, .radius = 0.022};
  const Part<double> slot{.outline = {V(-.054, .13), V(.186, .13), V(.186, .31), V(.086, .31),
                                      V(.086, .17), V(.046, .17), V(.046, .31), V(-.054, .31)}};
  const auto five = stem();
  const SeatSpace space(five, {.limits = {{.name = "slot", .rule = Clearance<double>{pin, slot}}}});
  REQUIRE(space.is_valid());
  const auto in = five.inverse(V(0.066, 0.29));
  REQUIRE(in);
  CHECK_FALSE(space.check_line(*in, V(0.066, 0.20)).ok());
  // nor with a part so large that its own corners round by more than the limit allows for:
  // what check() refuses is an overlap for the moves as well
  using FiveF = FiveBar<float>;
  const FiveF fivef(five.config().cast<float>());
  const auto start = fivef.inverse(espp::Vector2d<float>(0.066f, 0.29f));
  REQUIRE(start);
  int refused = 0;
  for (const float half : {0.6f, 1.0f, 2.0f, 5.0f, 10.0f}) {
    using F = espp::Vector2d<float>;
    const Part<float> large{.outline = {F(-half, 0.17f - half), F(half, 0.17f - half),
                                        F(half, 0.31f), F(0.086f, 0.31f), F(0.086f, 0.17f),
                                        F(0.046f, 0.17f), F(0.046f, 0.31f), F(-half, 0.31f)}};
    for (int n = 0; n < 100; n++) {
      const float too_wide = 1e-5f * static_cast<float>(n);
      const Workspace<FiveF> tight(
          fivef, {.limits = {{.name = "slot",
                              .rule = Clearance<float>{{.body = Body::Tool,
                                                        .outline = {F(0, 0)},
                                                        .radius = 0.020f + too_wide / 2},
                                                       large}}}});
      REQUIRE(tight.is_valid());
      if (tight.check(*start).ok())
        continue;
      refused++;
      CHECK_FALSE(tight.check_line(*start, F(0.066f, 0.20f)).ok());
      CHECK(tight.margin(0, *start) == -std::numeric_limits<float>::infinity());
    }
  }
  CHECK(refused > 300);
  // round corners of convex parts say how far, as before
  const Part<double> block{.outline = rectangle(0, 0, 0.1, 0.1), .radius = 0.01};
  CHECK(gap_of(block, placed(0, 0), thick, placed(0.05, 0.13)) == doctest::Approx(-0.002));
}

TEST_CASE("outside one knee's stop, the other's holds as usual") {
  auto config = golden_five_bar::stem_seat().config;
  config.knee_a = AngleRange<double>{2.51, 3.14};
  config.knee_b = AngleRange<double>{-1.71, 0};
  const Five five(config);
  const SeatSpace space(five, {});
  REQUIRE(space.is_valid());
  const auto from = five.forward(V(1.20, 3.10)), to = five.forward(V(0.75, 3.00));
  REQUIRE(from);
  REQUIRE(to);
  // knee A is outside and gets nearer; knee B is inside and would leave
  REQUIRE(config.knee_a->depth(from->knee_angle_a) < 0);
  REQUIRE(config.knee_a->depth(to->knee_angle_a) > config.knee_a->depth(from->knee_angle_a));
  REQUIRE(config.knee_b->depth(from->knee_angle_b) > 0);
  REQUIRE(config.knee_b->depth(to->knee_angle_b) < -0.3);
  const auto move = space.check_move(*from, *to);
  CHECK_FALSE(move.ok());
  CHECK(move.check.reason == SeatReason::Stops);
  CHECK(config.knee_b->depth(move.pose.knee_angle_b) > -1e-9);
  CHECK(move.check.margin <= config.knee_a->depth(move.pose.knee_angle_a) + 0.01); // knee A's
  CHECK_FALSE(space.check_line(*from, to->tool).ok());
  // by how much is the worse of the two
  for (const auto &pose : {*from, *to}) {
    const auto check = space.check(pose);
    CHECK(check.reason == SeatReason::Stops);
    CHECK(check.margin == doctest::Approx(std::min(config.knee_a->depth(pose.knee_angle_a),
                                                   config.knee_b->depth(pose.knee_angle_b))));
  }
}

TEST_CASE("a bar along the floor of a bracket does not get through its lip") {
  // sunk in the floor by less than rounding, where only the lip tells
  using F = espp::Vector2d<float>;
  const Part<float> bracket{.outline = {F(0, 0), F(0.6f, 0), F(0.6f, 0.06f), F(0.55f, 0.06f),
                                        F(0.55f, 0.05f), F(0, 0.05f)}};
  REQUIRE_FALSE(Bounds<float>::of(bracket).convex);
  for (const float end : {0.56f, 0.59f, 0.65f, 0.9f}) {
    for (const float start : {0.01f, 0.3f, 0.5f}) {
      const Part<float> bar{.outline = {F(start, 0), F(end, 0)}};
      for (float in = -6e-5f; in < 6e-5f; in += 1e-6f) {
        const float gap = espp::linkage::gap(bracket, Frame<float>{}, bar,
                                             Frame<float>{.origin = F(0, 0.05f - in)});
        CAPTURE(start);
        CAPTURE(end);
        CAPTURE(in);
        CHECK(gap == -std::numeric_limits<float>::infinity());
      }
    }
  }
  // of any size, whether it begins over the floor, at its end or in the lip, a little askew
  std::mt19937 random(23);
  std::uniform_real_distribution<float> u(0, 1);
  int through = 0;
  for (int n = 0; n < 40000; n++) {
    const float width = 0.1f + 0.9f * u(random), high = 0.005f + 0.2f * u(random),
                thick = (0.02f + 0.4f * u(random)) * width, below = 0.02f + 0.15f * u(random);
    const Part<float> hooked{.outline = {F(0, -below), F(width, -below), F(width, high),
                                         F(width - thick, high), F(width - thick, 0), F(0, 0)}};
    const float start = width * (n % 4 ? u(random) : 0.002f * u(random)) - 0.05f * (n % 3 == 0),
                end = width * (0.9f + 0.4f * u(random)), lean = 1e-5f * (2 * u(random) - 1);
    if (Bounds<float>::of(hooked).convex || end < width - thick / 2 || start > width - 0.001f)
      continue;
    const Part<float> rod{.outline = {F(start, 0), F(end, (end - start) * lean)}};
    const float in = 6e-5f * (2 * u(random) - 1);
    through++;
    if (espp::linkage::gap(hooked, Frame<float>{}, rod, Frame<float>{.origin = F(0, -in)}) !=
        -std::numeric_limits<float>::infinity()) {
      CAPTURE(n);
      FAIL_CHECK("a bar through a lip is not noticed");
    }
  }
  CHECK(through > 20000);
  // nor where the floor turns up by a few degrees
  const Part<float> ramp{
      .outline = {F(0, 0), F(0.6f, 0), F(0.6f, 0.06f), F(0.4f, 0.05f), F(0, 0.05f), F(0, 0.02f)}};
  REQUIRE_FALSE(Bounds<float>::of(ramp).convex);
  const Part<float> bar{.outline = {F(0.01f, 0), F(0.7f, 0)}};
  for (float in = -2e-5f; in < 6e-5f; in += 1e-6f)
    CHECK(espp::linkage::gap(ramp, Frame<float>{}, bar, Frame<float>{.origin = F(0, 0.05f - in)}) ==
          -std::numeric_limits<float>::infinity());
}
