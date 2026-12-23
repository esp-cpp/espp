// The linkage console's C++ side (console/linkage_console.hpp), which the
// linkage_console web app runs in WebAssembly: its JSON answers for the
// checks, forward and inverse kinematics, the workspace grid and a four-bar's
// tool path. (The web app's own test, web/test/linkage_console_ui_test.js, parses
// every string and checks the page against the golden poses.)

#include <cmath>
#include <numbers>
#include <string>
#include <utility>

#include <doctest/doctest.h>

#include "linkage_console.hpp"

using namespace espp::linkage_console;
using espp::linkage::AngleRange;

namespace {
constexpr double deg = std::numbers::pi / 180.0;
bool contains(const std::string &s, const std::string &part) {
  return s.find(part) != std::string::npos;
}
/// A JSON string never carries a number JSON cannot hold.
void check_numbers(const std::string &json) {
  CHECK_FALSE(contains(json, "nan"));
  CHECK_FALSE(contains(json, "inf"));
}
Five::Config stem() { return presets()[0].config; }
} // namespace

TEST_CASE("presets: valid, in espp.linkage/1 fields, starting at a pose of their assembly") {
  const auto all = presets();
  REQUIRE(!all.empty());
  CHECK(std::string(all[0].name) == "STEM seat lift");
  for (const auto &p : all) {
    CAPTURE(p.name);
    const Five five(p.config);
    CHECK(five.is_valid());
    CHECK(five.forward(p.q).has_value());
  }
  const std::string json = presets_json();
  check_numbers(json);
  CHECK(contains(json, "\"format\":\"espp.linkage/1\""));
  CHECK(contains(json, "\"type\":\"five_bar\""));
  CHECK(contains(json, "\"bend_a\":\"ccw\",\"bend_b\":\"cw\",\"closure\":\"right\""));
  CHECK(contains(json, "\"tool\":[0.1,0]"));
}

TEST_CASE("check_json: usable, or the reason") {
  CHECK(check_json(stem()) == "{\"valid\":true,\"reason\":\"\"}");
  auto c = stem();
  c.proximal_a = 0;
  CHECK(contains(check_json(c), "every link must be longer than 0"));
  c = stem();
  c.pivot_b = c.pivot_a;
  CHECK(contains(check_json(c), "the two pivots must be apart"));
  c = stem();
  c.pivot_b = V(5, 0);
  CHECK(contains(check_json(c), "farther apart than the two arms reach"));
  c = stem();
  c.tool = V(std::nan(""), 0);
  CHECK(contains(check_json(c), "must be numbers"));
  c = stem();
  c.knee_b = AngleRange<double>{1, -1};
  CHECK(contains(check_json(c), "knee B's range"));
}

TEST_CASE("forward_json: a pose with its analysis, or why there is none") {
  const Five five(stem());
  const std::string ok = forward_json(five, V(14.03 * deg, 168.88 * deg), V(0, 2001.7));
  check_numbers(ok);
  CHECK(contains(ok, "\"ok\":true"));
  CHECK(contains(ok, "\"tool\":[0.06599"));
  CHECK(contains(ok, "\"torques\":[427.99"));
  CHECK(contains(ok, "\"condition\":1.81"));
  // the distal links cannot reach each other: cranks pointing apart
  const std::string apart = forward_json(five, V(-150 * deg, -10 * deg), V(0, 0));
  CHECK(contains(apart, "\"ok\":false"));
  CHECK(contains(apart, "cannot reach each other"));
  // the links close, but only with knee A bent the other way
  auto other = stem();
  other.bend_a = espp::linkage::Bend::Cw;
  const std::string branch = forward_json(Five(other), V(14.03 * deg, 168.88 * deg), V(0, 0));
  CHECK(contains(branch, "\"ok\":false"));
  CHECK(contains(branch, "only in another assembly (knee A bent the other way)"));
  // ... or only with the joint on the other side, the knees bent as configured
  const std::string side = forward_json(five, V(-31.1 * deg, -27.1 * deg), V(0, 0));
  CHECK(contains(side, "\"ok\":false"));
  CHECK(contains(side, "only in another assembly (the joint on the other side)"));
  // an invalid geometry says why
  auto bad = stem();
  bad.distal_a = -1;
  CHECK(contains(forward_json(Five(bad), V(0, 0), V(0, 0)), "every link must be longer than 0"));
}

TEST_CASE("inverse_json: every assembly, labelled, the configured one chosen") {
  const Five five(stem());
  const std::string json = inverse_json(five, V(0.066, 0.2085), V(0, 0));
  check_numbers(json);
  CHECK(contains(json, "\"reachable\":true"));
  CHECK(contains(json, "\"chosen\":0"));
  CHECK(contains(json,
                 "\"bend_a\":\"ccw\",\"bend_b\":\"cw\",\"closure\":\"right\",\"configured\":true"));
  // out of reach: no solutions, nothing chosen, no analysis
  const std::string far = inverse_json(five, V(0, 2), V(0, 0));
  CHECK(far == "{\"solutions\":[],\"reachable\":false,\"chosen\":null}");
}

TEST_CASE("workspace_json: condition numbers, other assemblies, knee stops, unreachable") {
  const Five five(stem());
  // a 3 x 1 strip: home (configured), below the pivots (another assembly only), far away
  const std::string json = workspace_json(five, V(-0.1, -0.2), V(2.0, 0.6), 3, 1);
  check_numbers(json);
  CHECK(contains(json, "\"nx\":3,\"ny\":1"));
  // single cells, centred where we want them
  auto cell = [&](const Five &f, double x, double y) {
    const std::string j = workspace_json(f, V(x - 1e-3, y - 1e-3), V(x + 1e-3, y + 1e-3), 1, 1);
    const auto at = j.find("\"cells\":[") + 9;
    return j.substr(at, j.find(']', at) - at);
  };
  CHECK(std::stod(cell(five, 0.066, 0.2085)) >= 1.0);
  CHECK(cell(five, 0.085, -0.15) == "0");
  CHECK(cell(five, 0.0, 2.0) == "null");
  auto stops = stem();
  stops.knee_a = AngleRange<double>{-10 * deg, 100 * deg};
  CHECK(cell(Five(stops), 0.066, 0.2085) == "-1");
  // the grid is bounded
  const std::string big = workspace_json(five, V(-1, -1), V(1, 1), 100000, -5);
  CHECK(contains(big, "\"nx\":400,\"ny\":1"));
}

TEST_CASE("float: the solver a microcontroller runs, from the same geometry") {
  using Float = espp::FiveBar<float>;
  const Float five(stem().cast<float>());
  // home, as forward_json in double has it
  const std::string ok = forward_json(five, V(14.03 * deg, 168.88 * deg), V(0, 2001.7));
  check_numbers(ok);
  CHECK(contains(ok, "\"ok\":true"));
  CHECK(contains(ok, "\"tool\":[0.0659"));
  CHECK(contains(ok, "\"torques\":[42"));
  // just inside the top of the reach, where float rounds knee A straight: the
  // configured assembly is found and labelled as configured
  const std::string top = inverse_json(five, V(0.066, 0.576266), V(0, 0));
  check_numbers(top);
  CHECK(contains(top, "\"reachable\":true"));
  CHECK(contains(top,
                 "\"bend_a\":\"ccw\",\"bend_b\":\"cw\",\"closure\":\"right\",\"configured\":true"));
  // the workspace, and the knee ranges carried over
  auto stops = stem();
  stops.knee_a = AngleRange<double>{-10 * deg, 100 * deg};
  const std::string cell =
      workspace_json(Float(stops.cast<float>()), V(0.065, 0.2075), V(0.067, 0.2095), 1, 1);
  CHECK(contains(cell, "\"cells\":[-1]"));
}

// --- four-bars ---------------------------------------------------------------

namespace {
Four::Config corner() { return four_presets()[0].config; }
/// How many times a part comes in a string.
int count(const std::string &s, const std::string &part) {
  int n = 0;
  for (size_t at = s.find(part); at != std::string::npos; at = s.find(part, at + 1))
    n++;
  return n;
}
} // namespace

TEST_CASE("four-bar presets: valid, in espp.linkage/1 fields, starting at a pose in the travel") {
  for (const auto &p : four_presets()) {
    CAPTURE(p.name);
    const Four four(p.config);
    CHECK(four.is_valid());
    const auto pose = four.forward(p.q);
    REQUIRE(pose);
    CHECK(four.within_travel(*pose));
  }
  const std::string json = presets_json();
  check_numbers(json);
  CHECK(count(json, "\"type\":\"five_bar\"") == static_cast<int>(presets().size()));
  CHECK(count(json, "\"type\":\"four_bar\"") == static_cast<int>(four_presets().size()));
  CHECK(contains(json, "\"closure\":\"left\",\"tool_link\":\"rocker\""));
  CHECK(contains(json, "\"travel\":[1.041,4.607]"));
}

TEST_CASE("four-bar check_json: usable, or the reason") {
  CHECK(check_json(corner()) == "{\"valid\":true,\"reason\":\"\",\"opposite_links_equal\":false}");
  CHECK(contains(check_json(four_presets()[3].config), "\"opposite_links_equal\":true"));
  auto c = corner();
  c.rocker = 0;
  CHECK(contains(check_json(c), "every link must be longer than 0"));
  c = corner();
  c.pivot_b = c.pivot_a;
  CHECK(contains(check_json(c), "the two pivots must be apart"));
  c = corner();
  c.pivot_b = V(5, 0);
  CHECK(contains(check_json(c), "too short to join the crank to pivot B"));
  c = corner();
  c.rocker = 2;
  CHECK(contains(check_json(c), "differ too much to meet"));
  c = corner();
  c.parallel_offset = V(std::nan(""), 0);
  CHECK(contains(check_json(c), "must be numbers"));
  c = corner();
  c.travel = AngleRange<double>{2, 1};
  CHECK(contains(check_json(c), "the crank's stops"));
}

TEST_CASE("four-bar forward_json: both assemblies and the analysis, or why there is none") {
  const Four four(corner());
  const std::string ok = forward_json(four, 109.26 * deg, V(0, 500));
  check_numbers(ok);
  CHECK(contains(ok, "\"ok\":true"));
  CHECK(contains(ok, "\"other\":{\"q\":"));
  CHECK(contains(ok, "\"torque\":-42.7"));
  CHECK(contains(ok, "\"transmission\":0.98"));
  CHECK(contains(ok, "\"within_travel\":true"));
  CHECK(contains(forward_json(four, 50 * deg, V(0, 0)), "\"within_travel\":false"));
  const std::string dead = forward_json(four, 0, V(0, 0));
  CHECK(contains(dead, "\"ok\":false"));
  CHECK(contains(dead, "past a dead point"));
  CHECK(contains(forward_json(Four(Four::Config{}), 0, V(0, 0)), "not usable"));
}

TEST_CASE("four-bar inverse_json: every crank angle, and whether there is one") {
  const Four four(corner());
  const std::string one = inverse_json(four, V(0, 1), 0.15);
  check_numbers(one);
  CHECK(count(one, "\"q\":") == 1);
  CHECK(contains(one, "\"unique\":true"));
  auto free = corner();
  free.travel.reset();
  const std::string two = inverse_json(Four(free), V(0, 1), 0.15);
  CHECK(count(two, "\"q\":") == 2);
  CHECK(contains(two, "\"unique\":false"));
  CHECK(inverse_json(four, V(0, 1), 1.0) == "{\"solutions\":[],\"unique\":false}");
}

TEST_CASE("nearest: dragging the tool follows its path, inside the stops") {
  for (const auto &p : four_presets()) {
    CAPTURE(p.name);
    const Four four(p.config);
    const espp::FourBar<float> small(p.config.cast<float>());
    const auto start = four.forward(p.q);
    REQUIRE(start);
    // a point on the path a little further on, from the pose now
    const auto next = four.forward(p.q + 0.2);
    REQUIRE(next);
    const auto q = nearest(four, next->tool, p.q, 0.6);
    REQUIRE(q);
    CHECK(four.forward(*q)->tool.distance(next->tool) < 1e-9);
    const auto f = nearest(small, next->tool, p.q, 0.6);
    REQUIRE(f);
    CHECK(four.forward(*f)->tool.distance(next->tool) < 1e-6);
  }
  // pulled far above the leg, it stops at the crank's stop
  const Four leg(corner());
  const auto top = nearest(leg, V(-0.4, 1.0), 109.26 * deg, std::numbers::pi);
  REQUIRE(top);
  CHECK(*top == doctest::Approx(corner().travel->min).epsilon(1e-6));
  // and there the inverse still finds it, in float too
  const espp::FourBar<float> small(corner().cast<float>());
  for (const double y : {1.0, -1.0}) {
    CAPTURE(y);
    const auto q = nearest(leg, V(-0.4, y), 109.26 * deg, std::numbers::pi);
    REQUIRE(q);
    CHECK(leg.inverse(V(0, 1), leg.forward(*q)->tool.y()));
    const auto f = nearest(small, V(-0.4, y), 109.26 * deg, std::numbers::pi);
    REQUIRE(f);
    CHECK(small.inverse(espp::Vector2d<float>(0, 1), small.forward(*f)->tool.y()));
  }
  // nothing within reach of the search
  CHECK_FALSE(nearest(leg, V(0, 0), 0.0, 0.1));
  CHECK(nearest_json(leg, V(0, 0), 0.0, 0.1) == "{\"q\":null}");
}

TEST_CASE("nearest: where the tool passes a point twice, the crank stays on its side") {
  // the rocker swings to and fro, so every point of its arc has two crank angles
  const Four four(four_presets()[1].config);
  const espp::FourBar<float> small(four.config().cast<float>());
  const auto turn = [](double a, double b) {
    return std::abs(std::remainder(a - b, 2 * std::numbers::pi));
  };
  for (double q = -3.1; q < 3.1; q += 0.0737) {
    CAPTURE(q);
    // the tool pressed a little beside where it is
    const V at = four.forward(q)->tool + V(0.0004, -0.0003);
    const auto held = nearest(four, at, q, std::numbers::pi);
    REQUIRE(held);
    CHECK(turn(*held, q) < 0.2);
    const auto f = nearest(small, at, q, std::numbers::pi);
    REQUIRE(f);
    CHECK(turn(*f, q) < 0.2);
  }
  // dragged towards the ends of the arc (at 30.8 and -121.3 deg)
  using Drag = std::pair<double, double>;
  for (const auto &drag : {Drag(90, 33), Drag(-10, 28), Drag(-60, -118)}) {
    const double from = drag.first, to = drag.second;
    CAPTURE(from);
    double q = from * deg;
    for (int i = 1; i <= 60; i++) {
      const double want = (from + (to - from) * i / 60) * deg;
      const auto next = nearest(four, four.forward(want)->tool + V(0.0004, -0.0003), q, 0.6);
      REQUIRE(next);
      CHECK(turn(*next, q) < 0.2);
      q = *next;
    }
    CHECK(turn(q, to * deg) < 0.2);
  }
}

TEST_CASE("path_json: the tool's curve in both assemblies, null where the links cannot close") {
  const std::string json = path_json(Four(corner()), 72);
  check_numbers(json);
  CHECK(contains(json, "{\"middle\":2.824,\"points\":["));
  CHECK(contains(json, "\"other\":["));
  CHECK(contains(json, "null"));
  CHECK(contains(json, ",1]")); // inside the stops
  CHECK(contains(json, ",0]")); // past one
  // a crank that turns all the way round
  CHECK_FALSE(contains(path_json(Four(four_presets()[1].config), 72), "null"));
}
