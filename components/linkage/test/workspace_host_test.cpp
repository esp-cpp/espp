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
#include <limits>
#include <new>
#include <numbers>
#include <optional>
#include <random>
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

TEST_CASE("gap: overlapping parts give how deep, or that it cannot be told") {
  const Part<double> pin{.outline = {V(0, 0)}, .radius = 0.01};
  const Part<double> bar{.outline = {V(-0.3, 0), V(0.3, 0)}, .radius = 0.02};
  const Part<double> block{.outline = rectangle(-0.1, -0.05, 0.1, 0.05)};
  // edges of the bars' round ends overlap, their centre lines do not
  CHECK(gap_of(bar, placed(0, 0), bar, placed(0, 0.03)) == doctest::Approx(-0.01));
  CHECK(gap_of(pin, placed(0, 0.03), block, placed(0, 0)) == doctest::Approx(-0.02 - 0.01));
  // a block's corner 1 mm into another's side
  CHECK(gap_of(block, placed(0, 0), block, placed(0.05, 0.099)) == doctest::Approx(-0.001));
  // two bars crossed: which way is out?
  CHECK(gap_of(bar, placed(0, 0), bar, placed(0, 0, 90)) == -kInfinity);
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
    CHECK(gap_of(a, placed(0, 0), b, placed(0, 0)) < 0); // the same place
    CHECK(gap_of(a, placed(0, 0), b, placed(0.05, 0)) == doctest::Approx(-0.05).epsilon(0.6));
    CHECK(gap_of(a, placed(0, 0), b, placed(0, 0.1)) < 0); // resting on it: touching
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
  const SeatSpace space(five,
                        {.limits = {{.name = "pin B", .rule = Clearance<double>{pin_b, crank_a}},
                                    {.name = "pin A", .rule = Clearance<double>{pin_a, crank_b}}}});
  REQUIRE(space.is_valid());
  for (size_t i = 0; i < published.size(); i++) {
    CAPTURE(golden.poses[i].name);
    const auto pose = five.inverse(golden.poses[i].tool);
    REQUIRE(pose);
    CHECK(std::abs(space.margin(0, *pose) * 1000 - published[i][0]) < 0.06);
    CHECK(std::abs(space.margin(1, *pose) * 1000 - published[i][1]) < 0.06);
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
  CHECK_FALSE(space.check(nearer.pose).ok());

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

TEST_CASE("parts that cross in the model: every move is refused, holding still too") {
  const auto five = stem();
  const auto home = five.inverse(V(0.066, 0.2085));
  REQUIRE(home);
  // the two cranks are drawn in one layer, and they are crossed
  const Part<double> crank_a{.body = Body::ProximalA, .outline = {V(0, 0), V(0.310, 0)}};
  const Part<double> crank_b{.body = Body::ProximalB, .outline = {V(0, 0), V(0.270, 0)}};
  const SeatSpace space(
      five, {.limits = {{.name = "cranks", .rule = Clearance<double>{crank_a, crank_b}}}});
  CHECK(space.check(*home).margin == -kInfinity);
  const auto hold = space.check_move(*home, *home);
  CHECK_FALSE(hold.ok());
  CHECK_FALSE(hold.inside);
  CHECK(why(space, hold.check) == "cranks");
  CHECK_FALSE(space.check_line(*home, V(0.1, 0.3)).ok());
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
  const Part<double> pin{.body = Body::Tool, .outline = {V(0, 0)}};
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
    // (a pin on nothing is never inside it)
    CHECK((outside > 20 || limit.name == "post" || limit.name == "side"));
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
      bool all = exact.check(*pose).ok();
      for (const double a : {-1.5, 1.5}) {
        for (const double b : {-1.5, 1.5}) {
          const auto off = five.forward(pose->q + V(deg(a), deg(b)));
          all = all && off && exact.check(*off).ok();
        }
      }
      CHECK(careful.check(*pose).ok() == all);
      kept += all;
      lost += exact.check(*pose).ok() && !all;
      for (size_t i = 0; i < config.limits.size(); i++)
        CHECK(careful.margin(i, *pose) <= exact.margin(i, *pose));
    }
  }
  CHECK(kept > 1000);
  CHECK(lost > 100);
  // where an error would leave the links unable to close, it is refused too
  const SeatSpace bare(five, {.joint_error = V(deg(1.5), 0)});
  const auto edge = SeatSpace(five, {}).check_line(*five.inverse(V(0.066, 0.4)), V(0.066, 0.6));
  CHECK(edge.pose.tool.y() > 0.57);
  CHECK(bare.check(edge.pose).reason == SeatReason::NoPose);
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
  };
  const auto rule = [&](SeatSpace::Rule r) {
    refuses({.limits = {{.name = "?", .rule = std::move(r)}}});
  };
  const Part<double> pin{.body = Body::ProximalA, .outline = {V(0.3, 0)}};
  rule(JointRange<double>{.joint = 2});
  rule(JointRange<double>{.range = {1, 0}});
  rule(JointRegion<double>{});
  rule(JointRegion<double>{{V(0, 0), V(1, 1)}});
  rule(PointRegion<double>{.outline = {V(0, 0), V(1, 1), V(2, 2)}}); // no area
  rule(PointRegion<double>{.outline = {V(0, 0), V(1, 0), V(0, kNan)}});
  rule(PointRegion<double>{.point = Point::CrankPin,
                           .outline = rectangle(-1, -1, 1, 1)}); // a four-bar's
  rule(PointSide<double>{.start = Point::PivotA, .end = Point::PivotA});
  rule(PointSide<double>{.point = Point::CrankPin});
  rule(Clearance<double>{pin, pin}); // on one body
  rule(Clearance<double>{pin, {}});
  rule(Clearance<double>{pin, {.outline = {V(0, 0)}, .radius = -1}});
  rule(Clearance<double>{pin, {.body = Body::Rocker, .outline = {V(0, 0)}}});
  rule(Conditioning<double>{});
  rule(Conditioning<double>{.holding = 1});
  rule(HoldingTorque<double>{.force = V(0, 1)});
  rule(HoldingTorque<double>{.max = V(1, 1)});
  rule(SeatSpace::Custom{});
  refuses({.joint_error = V(-0.1, 0)});
  refuses({.joint_error = V(0, kNan)});
  refuses({.center = V(0, kInfinity)});
  refuses({.max_step = 0});
  refuses({.max_step = kNan});
  auto config = SeatSpace::Config{.limits = pin_limits()};
  config.limits[1].keep = kNan;
  refuses(config);
  config.limits.assign(SeatSpace::kMaxLimits + 1, pin_limits()[0]);
  refuses(config);
  config.limits.pop_back();
  CHECK(SeatSpace(five, config).is_valid());
  // a linkage that is no linkage
  const SeatSpace none(Five(Five::Config{}), {});
  CHECK_FALSE(none.is_valid());
  CHECK_FALSE(none.check(*home).ok());
  // a joint region needs two joints
  const CornerSpace corner(
      Four(golden_four_bar::corner().config),
      {.limits = {{.name = "?", .rule = JointRegion<double>{stem_range::joint_outline()}}}});
  CHECK_FALSE(corner.is_valid());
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
           {.name = "parts", .rule = Clearance<double>{pin, {.outline = {V(-1, -1)}}}}}});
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
  CHECK(std::isnan(gap_of(pin, {.origin = V(kNan, 0)}, pin, placed(0, 0), 0.01)));
  CHECK_FALSE(space.check_line(*home, V(5, 5)).ok());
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
  while (allowed + refused < 300) {
    const bool bottom = (allowed + refused) % 2 != 0;
    const auto somewhere = [&] { return V(x(rng), bottom ? low(rng) : y(rng)); };
    const auto from = space.inverse(somewhere()), to = space.inverse(somewhere());
    if (!from || !to)
      continue;
    const auto line = space.check_line(*from, to->tool), joints = space.check_move(*from, *to);
    (line.ok() ? allowed : refused)++;
    // much finer than the moves were checked, so allow what lies between two of
    // their poses: half a step of the tool
    const double between = 0.0015;
    for (int i = 0; i <= 700; i++) {
      const double s = i / 700.0;
      if (s <= line.fraction) {
        const auto pose = five.inverse(from->tool + (to->tool - from->tool) * s);
        REQUIRE(pose);
        CHECK(space.margin(3, *pose) > -between);
      }
      if (s <= joints.fraction) {
        const auto pose = five.forward(from->q + (to->q - from->q) * s);
        REQUIRE(pose);
        CHECK(space.margin(3, *pose) > -between);
      }
    }
  }
  CHECK(allowed > 100);
  CHECK(refused > 10);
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
