// The linkage console's C++ side (console/linkage_console.hpp), which the
// linkage_console web app runs in WebAssembly: its JSON answers for the
// checks, forward and inverse kinematics, the reach and a four-bar's tool path;
// and for the workspace of an espp.linkage/1 file (console/workspace_console.hpp):
// reading and writing it, what is wrong with a limit, and what espp::Workspace says of
// poses and moves. (The web app's own test, web/test/linkage_console_ui_test.js, parses
// every string and checks the page against the golden poses.)

#include <algorithm>
#include <array>
#include <cmath>
#include <initializer_list>
#include <numbers>
#include <numeric>
#include <optional>
#include <string>
#include <type_traits>
#include <utility>
#include <variant>
#include <vector>

#include <doctest/doctest.h>

#include "golden_five_bar.hpp"
#include "linkage_console.hpp"

using namespace espp::linkage_console;
using espp::linkage::AngleRange;
using espp::linkage::Body;
using espp::linkage::Point;
using espp::linkage::Side;

// what the page calls (console/linkage_console_wasm.cpp)
extern "C" {
const char *lk_set(double, double, double, double, double, double, double, double, double, double,
                   int, int, int, int, double, double, int, double, double);
const char *lk_four_set(double, double, double, double, double, double, double, int, int, double,
                        double, double, double, int, double, double);
const char *lk_precision(int);
const char *lk_forward(double, double, double, double);
const char *lk_inverse(double, double, double, double);
const char *lk_reach(double, double, double, double, int, int);
const char *lk_read_file(const char *);
const char *lk_limits(int, const char *);
const char *lk_check(double, double);
const char *lk_four_check(double);
const char *lk_allowed(double, double, double, double, int, int, int);
const char *lk_allowed_joints(double, double, double, double, int, int, int);
const char *lk_four_allowed(int, int);
const char *lk_moves(double, double, double, double);
const char *lk_four_moves(double, double);
}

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
  // stops in degrees leave nothing out
  for (const auto &range : {AngleRange<double>{-60, 60}, {60, 62}, {-30, 40}}) {
    c = stem();
    c.knee_b = range;
    CHECK(contains(check_json(c), "wider than a whole turn, or over 8 turns away"));
    c.knee_a = std::exchange(c.knee_b, std::nullopt);
    CHECK(contains(check_json(c), "wider than a whole turn, or over 8 turns away"));
  }
  c.knee_a = AngleRange<double>{-std::numbers::pi, std::numbers::pi}; // all of it is none
  CHECK(contains(check_json(c), "\"valid\":true"));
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

TEST_CASE("reach_json: condition numbers, other assemblies, knee stops, unreachable") {
  const Five five(stem());
  // a 3 x 1 strip: home (configured), below the pivots (another assembly only), far away
  const std::string json = reach_json(five, V(-0.1, -0.2), V(2.0, 0.6), 3, 1);
  check_numbers(json);
  CHECK(contains(json, "\"nx\":3,\"ny\":1"));
  // single cells, centred where we want them
  auto cell = [&](const Five &f, double x, double y) {
    const std::string j = reach_json(f, V(x - 1e-3, y - 1e-3), V(x + 1e-3, y + 1e-3), 1, 1);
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
  const std::string big = reach_json(five, V(-1, -1), V(1, 1), 100000, -5);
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
      reach_json(Float(stops.cast<float>()), V(0.065, 0.2075), V(0.067, 0.2095), 1, 1);
  CHECK(contains(cell, "\"cells\":[-1]"));
}

// --- four-bars ---------------------------------------------------------------

namespace {
Four::Config corner_leg() { return four_presets()[0].config; }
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
  CHECK(check_json(corner_leg()) ==
        "{\"valid\":true,\"reason\":\"\",\"opposite_links_equal\":false}");
  CHECK(contains(check_json(four_presets()[3].config), "\"opposite_links_equal\":true"));
  auto c = corner_leg();
  c.rocker = 0;
  CHECK(contains(check_json(c), "every link must be longer than 0"));
  c = corner_leg();
  c.pivot_b = c.pivot_a;
  CHECK(contains(check_json(c), "the two pivots must be apart"));
  c = corner_leg();
  c.pivot_b = V(5, 0);
  CHECK(contains(check_json(c), "too short to join the crank to pivot B"));
  c = corner_leg();
  c.rocker = 2;
  CHECK(contains(check_json(c), "differ too much to meet"));
  c = corner_leg();
  c.parallel_offset = V(std::nan(""), 0);
  CHECK(contains(check_json(c), "must be numbers"));
  c = corner_leg();
  c.travel = AngleRange<double>{2, 1};
  CHECK(contains(check_json(c), "the crank's stops"));
  c = corner_leg();
  c.travel = AngleRange<double>{60, 264};
  CHECK(contains(check_json(c), "or over 8 turns away (a file has them in rad)"));
}

TEST_CASE("four-bar forward_json: both assemblies and the analysis, or why there is none") {
  const Four four(corner_leg());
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
  const Four four(corner_leg());
  const std::string one = inverse_json(four, V(0, 1), 0.15);
  check_numbers(one);
  CHECK(count(one, "\"q\":") == 1);
  CHECK(contains(one, "\"unique\":true"));
  auto free = corner_leg();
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
  const Four leg(corner_leg());
  const auto top = nearest(leg, V(-0.4, 1.0), 109.26 * deg, std::numbers::pi);
  REQUIRE(top);
  CHECK(*top == doctest::Approx(corner_leg().travel->min).epsilon(1e-6));
  // and there the inverse still finds it, in float too
  const espp::FourBar<float> small(corner_leg().cast<float>());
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
  const std::string json = path_json(Four(corner_leg()), 72);
  check_numbers(json);
  CHECK(contains(json, "{\"middle\":2.824,\"points\":["));
  CHECK(contains(json, "\"other\":["));
  CHECK(contains(json, "null"));
  CHECK(contains(json, ",1]")); // inside the stops
  CHECK(contains(json, ",0]")); // past one
  // a crank that turns all the way round
  CHECK_FALSE(contains(path_json(Four(four_presets()[1].config), 72), "null"));
}

// --- the workspace of a file -------------------------------------------------

namespace {
using JsonValue = detail::JsonValue;
using SeatSpace = espp::Workspace<Five>;
using LegSpace = espp::Workspace<Four>;

/// An answer, parsed.
JsonValue parsed(const std::string &json) {
  check_numbers(json);
  const auto value = detail::JsonReader::parse(json);
  REQUIRE_MESSAGE(value.has_value(), json);
  return *value;
}
/// A value of an object, or of the objects in it.
const JsonValue &member(const JsonValue &object, std::initializer_list<const char *> keys) {
  const JsonValue *value = &object;
  for (const char *key : keys) {
    value = value->find(key);
    REQUIRE_MESSAGE(value != nullptr, key);
  }
  return *value;
}
template <typename Linkage> std::string written(const Limits<Linkage> &config) {
  detail::Json j;
  workspace_object<Linkage>(j, config);
  return j.str();
}
/// One of each type of limit a file may have, for a five-bar.
Limits<Five> one_of_each() {
  using namespace espp::linkage;
  return {.limits = {{.name = "range", .rule = JointRange<double>{1, {-0.1, 1.0 / 3}}},
                     {.name = "joints",
                      .rule = JointRegion<double>{{V(0, 2), V(1, 2), V(0.5, 3)}},
                      .keep = 0.1 / 3},
                     {.name = "zone",
                      .rule = PointRegion<double>{.point = Point::KneeB,
                                                  .outline = {V(0.1, 0.2), V(1, 0.2), V(1, 1)},
                                                  .keep_out = true}},
                     {.name = "side",
                      .rule = PointSide<double>{.start = Point::PivotB,
                                                .end = Point::KneeB,
                                                .point = Point::Tool,
                                                .side = Side::Right}},
                     {.name = "gap \"a\" \\ b",
                      .rule = Clearance<double>{.a = {.body = Body::DistalB,
                                                      .outline = {V(0, 0), V(0.27, 0)},
                                                      .radius = 0.0123456789012345},
                                                .b = {.body = Body::Tool, .outline = {V(0, 0.1)}}},
                      .keep = 0.005},
                     {.name = "sines", .rule = Conditioning<double>{.holding = 0.3, .moving = 0.1}},
                     {.name = "load",
                      .rule = HoldingTorque<double>{.force = V(-1.0 / 3, 100), .max = V(30, 40)}}},
          .joint_error = V(0.01, 0.02 / 3),
          .center = V(0.5 / 3, 2.5),
          .max_step = 0.01};
}
} // namespace

TEST_CASE("the JSON reader: values, and what is not JSON") {
  using Kind = JsonValue::Kind;
  const auto value =
      detail::JsonReader::parse(" {\"a\" : [1, -2.5e-1, 0, true ,false, null], \"b\":{}, "
                                "\"c\":\"x\\n\\\"\\u00e9\\ud83d\\ude00/\"} ");
  REQUIRE(value.has_value());
  REQUIRE(value->is(Kind::Object));
  const auto &a = member(*value, {"a"});
  REQUIRE(a.items.size() == 6);
  CHECK(a.items[0].number == 1);
  CHECK(a.items[1].number == -0.25);
  CHECK(a.items[2].number == 0);
  CHECK((a.items[3].is(Kind::Boolean) && a.items[3].boolean));
  CHECK((a.items[4].is(Kind::Boolean) && !a.items[4].boolean));
  CHECK(a.items[5].is(Kind::Null));
  CHECK(member(*value, {"b"}).is(Kind::Object));
  CHECK(member(*value, {"c"}).text == "x\n\"\xc3\xa9\xf0\x9f\x98\x80/");
  // half of a pair, which a browser may write, is the character for what cannot be shown
  for (const char *text : {"\"\\ud800\"", "\"\\udc00\""})
    CHECK(detail::JsonReader::parse(text)->text == "\xef\xbf\xbd");
  CHECK(detail::JsonReader::parse("\"\\ud800\\u0041\"")->text == "\xef\xbf\xbd"
                                                                 "A");
  CHECK(value->find("d") == nullptr);
  for (const char *text :
       {"",           "{",       "}",         "[1,]",     "[1 2]", "{\"a\"}",
        "{\"a\":1,}", "{a:1}",   "01",        "1.",       ".5",    "+1",
        "-",          "1e",      "nan",       "Infinity", "1e999", "tru",
        "\"x",        "\"\\q\"", "\"\\u12\"", "\"\n\"",   "1 1",   "{\"a\":1,\"a\":2}"}) {
    CAPTURE(text);
    CHECK_FALSE(detail::JsonReader::parse(text).has_value());
  }
  std::string why;
  CHECK_FALSE(detail::JsonReader::parse("{\"a\":{\"b\":1,\"b\":1}}", &why).has_value());
  CHECK(why == "\"b\" is in it twice");
  CHECK_FALSE(detail::JsonReader::parse("[1e999]", &why).has_value());
  CHECK(why == "it has a number that is too large");
  CHECK_FALSE(
      detail::JsonReader::parse(std::string(40, '[') + std::string(40, ']'), &why).has_value());
  CHECK(why == "it has lists and objects more than 32 deep in each other");
  why.clear();
  CHECK_FALSE(detail::JsonReader::parse("{\"a\":1", &why).has_value());
  CHECK(why == "it is not JSON");
  // not so deep that it runs out of stack
  CHECK(detail::JsonReader::parse(std::string(30, '[') + std::string(30, ']')).has_value());
  CHECK_FALSE(detail::JsonReader::parse(std::string(100000, '[')).has_value());
}

TEST_CASE("workspace: what is written is read back the same, to the last digit") {
  const auto each = one_of_each();
  const std::string text = written<Five>(each);
  const auto read = read_workspace<Five>(text);
  CHECK(read.problem == "");
  CHECK(written<Five>(read.config) == text);
  REQUIRE(read.config.limits.size() == each.limits.size());
  // the values themselves, not only what they are written as
  using namespace espp::linkage;
  const auto &limits = read.config.limits;
  CHECK(std::get<JointRange<double>>(limits[0].rule).joint == 1);
  CHECK(std::get<JointRange<double>>(limits[0].rule).range.max == 1.0 / 3);
  CHECK(std::get<JointRegion<double>>(limits[1].rule).outline[2].y() == 3);
  CHECK(limits[1].keep == 0.1 / 3);
  const auto &zone = std::get<PointRegion<double>>(limits[2].rule);
  CHECK((zone.keep_out && zone.point == Point::KneeB && zone.outline[0].y() == 0.2));
  const auto &side = std::get<PointSide<double>>(limits[3].rule);
  CHECK((side.start == Point::PivotB && side.end == Point::KneeB));
  CHECK((side.point == Point::Tool && side.side == Side::Right));
  const auto &gap = std::get<Clearance<double>>(limits[4].rule);
  CHECK(limits[4].name == "gap \"a\" \\ b");
  CHECK((gap.a.body == Body::DistalB && gap.b.body == Body::Tool));
  CHECK((gap.a.radius == 0.0123456789012345 && gap.a.outline[1].x() == 0.27));
  CHECK(std::get<Conditioning<double>>(limits[5].rule).holding == 0.3);
  CHECK(std::get<Conditioning<double>>(limits[5].rule).moving == 0.1);
  const auto &load = std::get<HoldingTorque<double>>(limits[6].rule);
  CHECK((load.force.x() == -1.0 / 3 && load.force.y() == 100));
  CHECK((load.max.x() == 30 && load.max.y() == 40));
  CHECK(read.config.joint_error.y() == 0.02 / 3);
  REQUIRE(read.config.center.has_value());
  CHECK(read.config.center->x() == 0.5 / 3);
  CHECK(read.config.max_step == 0.01);

  // a four-bar's: one number for its one joint
  const Limits<Four> leg{
      .limits = {{.name = "travel", .rule = JointRange<double>{0, {1, 4}}},
                 {.name = "load", .rule = HoldingTorque<double>{V(0, 500), V(60, 0)}},
                 {.name = "gap",
                  .rule = Clearance<double>{{Body::Rocker, {V(0, 0)}, 0.01},
                                            {Body::Ground, {V(1, 1), V(2, 1), V(2, 2)}}}}},
      .joint_error = 0.01,
      .center = 2.5};
  const std::string four = written<Four>(leg);
  CHECK(contains(four, "\"joint_error\":[0.01],\"center\":[2.5]"));
  CHECK(contains(four, "\"max\":[60]"));
  const auto back = read_workspace<Four>(four);
  CHECK(back.problem == "");
  CHECK(written<Four>(back.config) == four);
  CHECK(back.config.joint_error == 0.01);
  CHECK(std::get<HoldingTorque<double>>(back.config.limits[1].rule).max.x() == 60);
}

TEST_CASE("workspace: what a file leaves out has its default, and file_json() fills it in") {
  const auto read = read_workspace<Five>(
      "{\"limits\":[{\"type\":\"point_region\",\"outline\":[[0,0],[1,0],[1,1]]},"
      "{\"type\":\"clearance\",\"a\":{\"body\":\"tool\",\"outline\":[[0,0]]},"
      "\"b\":{\"body\":\"ground\",\"outline\":[[0,0]]}}]}");
  CHECK(read.problem == "");
  const SeatSpace::Config none;
  CHECK(read.config.max_step == none.max_step);
  CHECK((read.config.joint_error.x() == 0 && read.config.joint_error.y() == 0));
  CHECK_FALSE(read.config.center.has_value());
  const auto &region = std::get<espp::linkage::PointRegion<double>>(read.config.limits.at(0).rule);
  CHECK((region.point == Point::Tool && !region.keep_out));
  CHECK(std::get<espp::linkage::Clearance<double>>(read.config.limits.at(1).rule).a.radius == 0);
  CHECK(read_workspace<Five>("{}").config.limits.empty());
  CHECK(file_json("{\"workspace\":{}}") ==
        "{\"ok\":true,\"reason\":\"\",\"workspace\":{\"limits\":[],"
        "\"joint_error\":[0,0],\"max_step\":0.0043633231}}");
  CHECK(file_json("{\"type\":\"four_bar\",\"workspace\":{}}") ==
        "{\"ok\":true,\"reason\":\"\",\"workspace\":{\"limits\":[],"
        "\"joint_error\":[0],\"max_step\":0.0043633231}}");
  for (const char *without : {"{}", "{\"workspace\":null}"})
    CHECK(file_json(without) == "{\"ok\":true,\"reason\":\"\",\"workspace\":null}");
}

TEST_CASE("workspace: every name in a file is the point or the body it says") {
  using namespace espp::linkage;
  const std::vector<std::pair<const char *, Body>> bodies{
      {"ground", Body::Ground},        {"tool", Body::Tool},
      {"proximal_a", Body::ProximalA}, {"distal_a", Body::DistalA},
      {"proximal_b", Body::ProximalB}, {"distal_b", Body::DistalB},
      {"crank", Body::Crank},          {"coupler", Body::Coupler},
      {"rocker", Body::Rocker}};
  for (const auto &[name, body] : bodies) {
    CAPTURE(name);
    const auto read = read_workspace<Five>(
        std::string("{\"limits\":[{\"type\":\"clearance\",\"a\":{\"body\":\"") + name +
        "\",\"outline\":[[0,0]]},\"b\":{\"body\":\"ground\",\"outline\":[[0,0]]}}]}");
    REQUIRE(read.problem == "");
    CHECK(std::get<Clearance<double>>(read.config.limits.at(0).rule).a.body == body);
  }
  const std::vector<std::pair<const char *, Point>> points{
      {"tool", Point::Tool},         {"joint", Point::Joint},  {"pivot_a", Point::PivotA},
      {"pivot_b", Point::PivotB},    {"knee_a", Point::KneeA}, {"knee_b", Point::KneeB},
      {"crank_pin", Point::CrankPin}};
  for (const auto &[name, point] : points) {
    CAPTURE(name);
    for (const auto &[side_text, side] : {std::pair{"left", Side::Left}, {"right", Side::Right}}) {
      const auto read = read_workspace<Four>(
          std::string("{\"limits\":[{\"type\":\"point_side\",\"start\":\"") + name +
          "\",\"end\":\"tool\",\"point\":\"joint\",\"side\":\"" + side_text + "\"}]}");
      REQUIRE(read.problem == "");
      CHECK(std::get<PointSide<double>>(read.config.limits.at(0).rule).start == point);
      CHECK(std::get<PointSide<double>>(read.config.limits.at(0).rule).side == side);
    }
  }
}

TEST_CASE("workspace: what cannot be read is refused, with where and why") {
  const auto problem = [](const std::string &text) { return read_workspace<Five>(text).problem; };
  const auto limit = [&](const std::string &fields) {
    return problem("{\"limits\":[{\"name\":\"x\"," + fields + "}]}");
  };
  CHECK(problem("{") == "it is not JSON");
  CHECK(problem("[]") == "it must be an object");
  CHECK(problem("{\"limits\":{}}") == "limits must be a list");
  CHECK(problem("{\"limit\":[]}") == "\"limit\" is not something this version knows");
  CHECK(problem("{\"joint_error\":0.1}") == "joint_error must be a list of 2 numbers");
  CHECK(problem("{\"joint_error\":[0.1]}") == "joint_error must be a list of 2 numbers");
  CHECK(problem("{\"center\":[0,\"1\"]}") == "center must be a list of 2 numbers");
  CHECK(problem("{\"max_step\":null}") == "max_step must be a number");
  CHECK(problem("{\"limits\":[7]}") == "limit 1: it must be an object");
  CHECK(problem("{\"limits\":[{}]}") == "limit 1: type is missing");
  CHECK(limit("\"type\":\"wall\"") ==
        "limit 1 (x): \"wall\" is not a type of limit this version knows");
  // a limit half understood could allow what it is there to refuse
  CHECK(limit("\"type\":\"conditioning\",\"holding\":0.5,\"parallel\":1") ==
        "limit 1 (x): \"parallel\" is not something this version knows");
  CHECK(limit("\"type\":\"point_region\",\"outline\":[[0,0],[1,0],[1,1]],\"keepout\":true") ==
        "limit 1 (x): \"keepout\" is not something this version knows");
  CHECK(limit("\"type\":\"point_region\",\"outline\":[[0,0],[1,0],[1,1]],\"keep_out\":1") ==
        "limit 1 (x): keep_out must be true or false");
  CHECK(limit("\"type\":\"point_region\"") == "limit 1 (x): outline is missing");
  CHECK(limit("\"type\":\"point_region\",\"outline\":[[0,0],[1]]") ==
        "limit 1 (x): outline must be a list of points, each [x, y]");
  CHECK(limit("\"type\":\"point_region\",\"outline\":[],\"point\":\"elbow\"") ==
        "limit 1 (x): point must be one of tool, joint, pivot_a, pivot_b, knee_a, knee_b, "
        "crank_pin");
  // each corner is looked at, and null (what JSON makes of what is no number) is no 0
  for (const char *corners : {"[[0,0],[1,null],[1,1]]", "[[0,0],[1],[1,1]]", "[[0,0],[1,0],1]"})
    CHECK(limit(std::string("\"type\":\"point_region\",\"outline\":") + corners) ==
          "limit 1 (x): outline must be a list of points, each [x, y]");
  CHECK(problem("{\"joint_error\":[0,null]}") == "joint_error must be a list of 2 numbers");
  CHECK(problem("{\"limits\":[{\"name\":7,\"type\":\"conditioning\"}]}") ==
        "limit 1: name must be a string");
  for (const char *no_number : {"true", "null", "\"0.1\"", "[1]"})
    CHECK(limit(std::string("\"type\":\"conditioning\",\"keep\":") + no_number) ==
          "limit 1 (x): keep must be a number");
  for (const char *missing : {"start", "end", "point", "side"}) {
    std::string fields = "\"type\":\"point_side\"";
    for (const auto &[key, name] :
         {std::pair{"start", "pivot_a"}, {"end", "knee_a"}, {"point", "knee_b"}, {"side", "left"}})
      if (std::string(key) != missing)
        fields += std::string(",\"") + key + "\":\"" + name + "\"";
    CHECK(limit(fields) == std::string("limit 1 (x): ") + missing + " is missing");
  }
  CHECK(limit("\"type\":\"point_side\",\"start\":\"pivot_a\",\"end\":\"knee_a\",\"point\":"
              "\"knee_b\"") == "limit 1 (x): side is missing");
  CHECK(limit("\"type\":\"joint_range\",\"range\":[0,1]") == "limit 1 (x): joint is missing");
  CHECK(limit("\"type\":\"joint_range\",\"joint\":0.5,\"range\":[0,1]") ==
        "limit 1 (x): joint must be 0 or 1");
  CHECK(limit("\"type\":\"joint_range\",\"joint\":1,\"range\":[0]") ==
        "limit 1 (x): range must be a list of 2 numbers");
  CHECK(limit("\"type\":\"clearance\",\"a\":{\"body\":\"tool\",\"outline\":[[0,0]]}") ==
        "limit 1 (x): b is missing");
  CHECK(limit("\"type\":\"clearance\",\"a\":{\"body\":\"tool\",\"outline\":[[0,0]]},\"b\":"
              "{\"body\":\"ground\",\"outline\":[[0,0]],\"width\":1}") ==
        "limit 1 (x): b: \"width\" is not something this version knows");
  CHECK(limit("\"type\":\"holding_torque\",\"force\":[0,1],\"max\":[1]") ==
        "limit 1 (x): max must be a list of 2 numbers");
  CHECK(limit("\"type\":\"conditioning\",\"keep\":\"0.1\"") ==
        "limit 1 (x): keep must be a number");
  // it says which one
  CHECK(problem("{\"limits\":[{\"type\":\"conditioning\"},{\"type\":3}]}") ==
        "limit 2: type must be a string");
  CHECK(file_json("{\"workspace\":{\"limits\":1}}") ==
        "{\"ok\":false,\"reason\":\"its workspace cannot be read: limits must be a list\","
        "\"workspace\":null}");
  // of two values with one key a browser keeps the last: here the file is refused instead
  for (const char *twice :
       {"{\"workspace\":{\"limits\":[{\"type\":\"conditioning\",\"holding\":0.6}],\"limits\":[]}}",
        "{\"workspace\":{\"limits\":[]},\"workspace\":{}}",
        "{\"workspace\":{\"limits\":[{\"type\":\"conditioning\",\"holding\":0.5,\"keep\":0.1,"
        "\"keep\":0}]}}"})
    CHECK(contains(file_json(twice), "is in it twice\",\"workspace\":null}"));
}

TEST_CASE("workspace: every preset's is usable and has its first pose in it, in float too") {
  int with_limits = 0;
  for (const auto &p : presets()) {
    CAPTURE(p.name);
    with_limits += p.limits.limits.empty() ? 0 : 1;
    const Five five(p.config);
    CHECK(contains(limits_json(five, p.limits), "{\"valid\":true,\"reason\":\"\""));
    CHECK(SeatSpace(five, p.limits).check(*five.forward(p.q)).ok());
    const espp::FiveBar<float> single(p.config.cast<float>());
    const espp::Workspace<espp::FiveBar<float>> space(single,
                                                      p.limits.cast<espp::FiveBar<float>>());
    CHECK(space.is_valid());
    CHECK(space.check(*single.forward(detail::to<float>(p.q))).ok());
  }
  CHECK(with_limits == 2);
  // the page reads them from the presets' JSON
  const auto all = parsed(presets_json());
  CHECK(member(all.items.at(0), {"linkage", "workspace", "limits"}).items.size() == 4);
  CHECK(member(all.items.at(1), {"linkage"}).find("workspace") == nullptr);
}

TEST_CASE("workspace: the STEM's preset has the limits its golden workspace has") {
  namespace range = golden_five_bar::stem_range;
  const auto limits = stem_limits().limits;
  REQUIRE(limits.size() == 4);
  const auto same = [](const std::vector<V> &a, const std::vector<V> &b) {
    return a.size() == b.size() && std::equal(a.begin(), a.end(), b.begin(), [](auto &p, auto &q) {
             return p.distance(q) < 1e-12;
           });
  };
  CHECK(same(std::get<espp::linkage::JointRegion<double>>(limits[2].rule).outline,
             range::joint_outline()));
  CHECK(same(std::get<espp::linkage::PointRegion<double>>(limits[3].rule).outline,
             range::tool_outline()));
  // the pins: each knee stays on its side of the other crank in all of the golden poses
  const Five five(stem());
  const SeatSpace pins(five, {.limits = {limits[0], limits[1]}});
  const auto golden = golden_five_bar::stem_seat();
  for (const auto &pose : golden.poses) {
    CAPTURE(pose.name);
    CHECK(pins.check(*five.forward(pose.q)).ok());
  }
}

TEST_CASE("limits_json: what is wrong with each limit, exactly when Workspace refuses it") {
  using namespace espp::linkage;
  const Five five(stem());
  const Four four(corner_leg());
  const auto why = [](const auto &machine, const auto &limit) {
    using Linkage = std::decay_t<decltype(machine)>;
    const auto json = parsed(limits_json<Linkage>(machine, {.limits = {limit}}));
    const std::string reason = member(json, {"limits"}).items.at(0).text;
    CHECK(member(json, {"valid"}).boolean == reason.empty());
    CHECK(espp::Workspace<Linkage>(machine, {.limits = {limit}}).is_valid() == reason.empty());
    return reason;
  };
  const auto of_five = [&](SeatSpace::Rule rule, double keep = 0) {
    return why(five, SeatSpace::Limit{.name = "x", .rule = std::move(rule), .keep = keep});
  };
  const auto of_four = [&](LegSpace::Rule rule) {
    return why(four, LegSpace::Limit{.name = "x", .rule = std::move(rule)});
  };
  const std::vector<V> square{V(0, 0), V(1, 0), V(1, 1), V(0, 1)};
  const std::vector<V> bow{V(0, 0), V(1, 1), V(1, 0), V(0, 1)};
  CHECK(of_five(JointRange<double>{0, {0, 1}}) == "");
  CHECK(of_five(JointRange<double>{0, {0, 1}}, -1) == "what to keep must be 0 or more");
  // what is too much has nothing else wrong with it
  const std::string much = "what to keep is over 100 times the linkage's size";
  const Part<double> on_tool{Body::Tool, {V(0, 0)}, 0.01};
  CHECK(of_five(PointRegion<double>{.outline = {V(0, 0), V(1, 0), V(0, 1)}}, 200) == much);
  CHECK(of_five(PointSide<double>{Point::PivotA, Point::KneeA, Point::KneeB, Side::Left}, 200) ==
        much);
  CHECK(of_five(Clearance<double>{on_tool, {Body::Ground, {V(0, 0)}, 0.01}}, 200) == much);
  CHECK(of_five(Clearance<double>{on_tool, {Body::Ground, {V(0, 0)}, 200}}, 0) ==
        "a radius is over 100 times the linkage's size");
  CHECK(of_five(JointRange<double>{0, {1, 0}}) ==
        "it must run from its lowest angle to its highest");
  CHECK(of_five(JointRange<double>{0, {0, 7}}) == "a whole turn or more limits nothing");
  CHECK(of_five(JointRange<double>{0, {88, 92}}) == "an angle is over 8 turns: is it in degrees?");
  CHECK(of_five(JointRegion<double>{{V(88, 100), V(92, 100), V(90, 104)}}) ==
        "an angle is over 8 turns: is it in degrees?");
  CHECK(of_four(JointRange<double>{1, {0, 1}}) == "this linkage has one joint");
  CHECK(of_five(JointRegion<double>{square}) == "");
  CHECK(of_five(JointRegion<double>{bow}) == "its outline crosses itself, or encloses no area");
  CHECK(of_five(JointRegion<double>{{V(0, 0), V(9, 0), V(9, 1)}}) ==
        "it spans a whole turn or more of a joint");
  CHECK(of_four(JointRegion<double>{square}) == "this linkage has one joint: give it a range");
  CHECK(of_five(PointRegion<double>{.outline = square}) == "");
  CHECK(of_five(PointRegion<double>{.outline = {V(0, 0), V(1, 0)}}) ==
        "its outline needs three corners or more");
  CHECK(of_five(PointRegion<double>{.point = Point::PivotA, .outline = square}) ==
        "its point never moves");
  CHECK(of_five(PointRegion<double>{.point = Point::CrankPin, .outline = square}) ==
        "this linkage has no crank_pin");
  CHECK(of_five(PointRegion<double>{.outline = {V(0, 0), V(1000, 0), V(0, 1000)}}) ==
        "a corner is over 100 times the linkage's size away");
  CHECK(of_five(PointSide<double>{Point::PivotA, Point::KneeA, Point::KneeB, Side::Left}) == "");
  CHECK(of_five(PointSide<double>{Point::PivotA, Point::KneeA, Point::KneeA, Side::Left}) ==
        "it needs three different points");
  CHECK(of_five(PointSide<double>{Point::KneeA, Point::Joint, Point::Tool, Side::Left}) ==
        "its three points are always on one link, or two in one place");
  CHECK(of_four(PointSide<double>{Point::PivotB, Point::Joint, Point::KneeB, Side::Left}) ==
        "this linkage has no knee_b");
  const Part<double> bar{Body::DistalA, {V(0, 0), V(0.2, 0)}, 0.01}, post{Body::Ground, square};
  CHECK(of_five(Clearance<double>{bar, post}) == "");
  CHECK(of_five(Clearance<double>{bar, bar}) ==
        "both parts are on one body, so the gap never changes");
  CHECK(of_five(Clearance<double>{bar, {Body::Ground, {}}}) == "part B: it has no corners");
  const Clearance<double> thin{{Body::Tool, {V(0, 0)}}, {Body::Ground, {V(0, 0), V(1, 0)}}};
  CHECK(of_five(thin) == "a point is never in a line or another point: give one a radius, or more "
                         "to keep");
  CHECK(of_five(thin, 0.001) == "");
  CHECK(of_five(Clearance<double>{{Body::Tool, bow}, post}) ==
        "part A: its outline crosses itself, or encloses no area");
  CHECK(of_five(Clearance<double>{{Body::Tool, {V(0, 0)}, -1}, post}) ==
        "a radius must be 0 or more");
  CHECK(of_five(Clearance<double>{{Body::Tool, {V(1e4, 0)}}, post}) ==
        "a corner is over 100 times the linkage's size away");
  CHECK(of_four(Clearance<double>{bar, post}) == "this linkage has no distal_a");
  CHECK(of_five(Conditioning<double>{0.5, 0}) == "");
  CHECK(of_five(Conditioning<double>{}) ==
        "both must be from 0 to less than 1, and one of them more than 0");
  CHECK(of_five(HoldingTorque<double>{V(0, 1), V(1, 1)}) == "");
  CHECK(of_five(HoldingTorque<double>{V(0, 0), V(1, 1)}) == "the force must be more than 0");
  CHECK(of_five(HoldingTorque<double>{V(0, 1), V(1, 0)}) ==
        "what each joint can hold must be more than 0");
  CHECK(of_five(std::monostate{}) == "it checks nothing");

  // what is wrong with the rest of it
  const auto rest = [&](SeatSpace::Config config, const Five &machine) {
    const auto json = parsed(limits_json(machine, config));
    CHECK_FALSE(member(json, {"valid"}).boolean);
    CHECK_FALSE(SeatSpace(machine, config).is_valid());
    return member(json, {"reason"}).text;
  };
  CHECK(rest({.joint_error = V(-1, 0)}, five) == "the joint error must be from 0 to 180 degrees");
  CHECK(rest({.joint_error = V(0, 5)}, five) == "the joint error must be from 0 to 180 degrees");
  CHECK(rest({.center = V(90, 0)}, five) == "the middle of the travel must be within 8 turns");
  CHECK(rest({.max_step = 1}, five) ==
        "the step to check moves in must be from 0.0006 to 5 degrees");
  const SeatSpace::Limit fine{.name = "x", .rule = Conditioning<double>{0.1, 0}};
  CHECK(rest({.limits = std::vector<SeatSpace::Limit>(33, fine)}, five) ==
        "there are more than 32 limits");
  auto bad = stem();
  bad.distal_a = -1;
  CHECK(rest({.limits = {fine}}, Five(bad)) == "the geometry is not usable");
  // a linkage that is too large for float, but fine in double: that is not the limits' doing
  auto large = stem().cast<float>();
  for (float *length : {&large.proximal_a, &large.distal_a, &large.proximal_b, &large.distal_b})
    *length *= 1e7F;
  large.pivot_b = large.pivot_b * 1e7F;
  using FiveF = espp::FiveBar<float>;
  CHECK(limits_json(FiveF(large),
                    {.limits = {{.name = "x", .rule = Conditioning<float>{0.1F, 0}}}}) ==
        "{\"valid\":false,\"reason\":\"the linkage's size, in its unit of length\",\"limits\":["
        "\"\"],\"middle\":[null,null],\"steps\":[null]}");
}

TEST_CASE("limits_json: the middle of each joint's travel is the one a move turns about") {
  using namespace espp::linkage;
  const auto middle = [](const auto &space) {
    return member(parsed(limits_json(space.linkage(), space.config())), {"middle"}).items;
  };
  const JointRegion<double> region{{V(0, 2), V(1, 2), V(1, 3)}};
  const std::vector<std::pair<Limits<Five>, std::array<std::optional<double>, 2>>> fives{
      {{}, {}},
      {{.limits = {{.name = "a", .rule = JointRange<double>{1, {2, 3}}},
                   {.name = "b", .rule = region},
                   {.name = "c", .rule = JointRange<double>{0, {-3, -2}}}}},
       {0.5, 2.5}},
      {{.limits = {{.name = "c", .rule = JointRange<double>{0, {-3, -2}}}}}, {-2.5, std::nullopt}},
      {{.limits = {{.name = "b", .rule = region}}, .center = V(-1, 4)}, {-1, 4}}};
  const Five five(stem());
  for (const auto &[config, want] : fives) {
    const SeatSpace space(five, config);
    const auto got = middle(space);
    const auto pose = five.forward(V(0.7, 2.5));
    REQUIRE((got.size() == 2 && pose.has_value()));
    for (size_t i = 0; i < 2; i++) {
      CAPTURE(i);
      REQUIRE(got[i].is(JsonValue::Kind::Number) == want[i].has_value());
      if (want[i])
        CHECK(got[i].number == doctest::Approx(*want[i]));
      // and what a move does: a turn on, it is brought back to within half a turn of that
      auto on = *pose;
      on.q = V(on.q.x() + 4 * std::numbers::pi, on.q.y() + 4 * std::numbers::pi);
      const double turned = space.check_move(on, on).pose.q[i];
      CHECK((std::abs(turned - on.q[i]) < 1e-9) == !want[i].has_value());
      if (want[i])
        CHECK(std::abs(turned - *want[i]) <= std::numbers::pi + 1e-9);
    }
  }
  // a four-bar's stops go before a limit, unless they are a whole turn apart
  auto leg = corner_leg();
  const Limits<Four> range{.limits = {{.name = "r", .rule = JointRange<double>{0, {1.5, 2.5}}}}};
  CHECK(middle(LegSpace(Four(leg), range)).at(0).number == doctest::Approx((1.041 + 4.607) / 2));
  leg.travel = AngleRange<double>{0, 2 * std::numbers::pi};
  CHECK(middle(LegSpace(Four(leg), range)).at(0).number == doctest::Approx(2));
  leg.travel.reset();
  CHECK(middle(LegSpace(Four(leg), range)).at(0).number == doctest::Approx(2));
  CHECK(middle(LegSpace(Four(leg), {})).at(0).is(JsonValue::Kind::Null));
}

TEST_CASE("limits_json: no more than the step can what is limited move between two poses checked") {
  using namespace espp::linkage;
  // Two poses that Workspace takes as next to each other have their joints up to 1.5 max_step
  // and the tool and the joint up to max_step of the size apart. A linkage goes through many
  // such pairs, with a part a long way out on each link.
  const auto compare = [](const auto &machine, const auto &bodies, auto &&near_pose) {
    using Linkage = std::decay_t<decltype(machine)>;
    const espp::Workspace<Linkage> frames(machine, {});
    for (const auto body : bodies) {
      CAPTURE(static_cast<int>(body));
      const std::vector<V> corners{V(-0.3, 0.1), V(0.9, 0), V(0.05, -0.4)};
      Limits<Linkage> config{.limits = {{.name = "far",
                                         .rule = Clearance<double>{{body, corners, 0.01},
                                                                   {Body::Ground, {V(0, 0)}}}}}};
      const auto json = parsed(limits_json(machine, config));
      REQUIRE(member(json, {"valid"}).boolean);
      const double step = member(json, {"steps"}).items.at(0).number;
      const double angle = 1.5 * config.max_step;
      const double length = config.max_step * espp::linkage::detail::Traits<Linkage>::size(
                                                  machine); // Workspace::jumps()
      double most = 0;
      for (int i = 0; i < 4000; i++) {
        const auto [a, b] = near_pose(i, angle);
        if (!a || !b || a->tool.distance(b->tool) > length || a->joint.distance(b->joint) > length)
          continue;
        const auto from = frames.frame(*a, body), to_there = frames.frame(*b, body);
        most = std::accumulate(
            corners.begin(), corners.end(), most, [&](double yet, const auto &corner) {
              return std::max(yet, from.to_plane(corner).distance(to_there.to_plane(corner)));
            });
      }
      CHECK(most <= step * (1 + 1e-9));
      CHECK(most > step / 40); // nor is it far too careful
    }
  };
  const Five five(stem());
  const auto five_pose = [&](int i, double by) {
    const V q((i % 80) * 4.5 * deg, (i / 80) * 7.2 * deg);
    const V on(i % 3 == 0 ? by : i % 3 == 1 ? -by : 0, i % 2 == 0 ? by : -by);
    return std::pair{five.forward(q), five.forward(q + on)};
  };
  compare(five, std::array{Body::ProximalA, Body::DistalA, Body::ProximalB, Body::DistalB},
          five_pose);
  const Four four(corner_leg());
  const auto four_pose = [&](int i, double by) {
    return std::pair{four.forward(i * 0.09 * deg), four.forward(i * 0.09 * deg + by)};
  };
  compare(four, std::array{Body::Crank, Body::Coupler, Body::Rocker}, four_pose);

  // a point's is what the tool and the joint may move, and of two parts that both move it adds up
  const auto step_of = [&](SeatSpace::Rule rule, double max_step = Limits<Five>{}.max_step) {
    const Limits<Five> config{.limits = {{.name = "x", .rule = std::move(rule)}},
                              .max_step = max_step};
    const auto got = member(parsed(limits_json(five, config)), {"steps"}).items.at(0);
    return got.is(JsonValue::Kind::Number) ? std::optional<double>(got.number) : std::nullopt;
  };
  const std::vector<V> square{V(-1, -1), V(1, -1), V(1, 1), V(-1, 1)};
  const double tool = 1.5 * Limits<Five>{}.max_step * 1.12; // (see the Workspace docs)
  CHECK(step_of(PointRegion<double>{.outline = square}).value() == doctest::Approx(tool));
  CHECK(step_of(PointRegion<double>{.outline = square}, 0.01).value() ==
        doctest::Approx(1.5 * 0.0112));
  CHECK(step_of(PointSide<double>{Point::PivotA, Point::KneeA, Point::KneeB, Side::Left}).value() ==
        doctest::Approx(tool));
  const Part<double> pin{Body::Tool, {V(0.5, 0)}, 0.01}, on_crank{Body::ProximalB, {V(0.27, 0)}},
      frame{Body::Ground, {V(0, 0), V(1, 0)}};
  CHECK(step_of(Clearance<double>{pin, frame}).value() == doctest::Approx(tool));
  CHECK(step_of(Clearance<double>{pin, on_crank}).value() ==
        doctest::Approx(tool + 1.5 * Limits<Five>{}.max_step * 0.27));
  // and there is none for angles, sines and torques
  CHECK_FALSE(step_of(JointRange<double>{0, {0, 1}}).has_value());
  CHECK_FALSE(step_of(JointRegion<double>{square}).has_value());
  CHECK_FALSE(step_of(Conditioning<double>{0.1, 0}).has_value());
  CHECK_FALSE(step_of(HoldingTorque<double>{V(0, 1), V(1, 1)}).has_value());
}

TEST_CASE("pose_json: what refuses a pose, by how much, each limit's margin and every body") {
  const Five five(stem());
  const auto config = stem_limits();
  const SeatSpace space(five, config);
  const auto in = parsed(pose_json(space, {42 * deg, 147 * deg}));
  CHECK(member(in, {"pose"}).boolean);
  CHECK(member(in, {"ok"}).boolean);
  CHECK(member(in, {"reason"}).text == "inside");
  CHECK(member(in, {"limit"}).is(JsonValue::Kind::Null));
  // home is lower than the clearance region
  const V home(14.03 * deg, 168.88 * deg);
  const auto pose = five.forward(home);
  const auto out = parsed(pose_json(space, {home.x(), home.y()}));
  const auto check = space.check(*pose);
  CHECK_FALSE(member(out, {"ok"}).boolean);
  CHECK(member(out, {"reason"}).text == "limit");
  CHECK(member(out, {"limit"}).number == 3);
  CHECK(member(out, {"text"}).text == "clearance region");
  CHECK(member(out, {"margin"}).number == doctest::Approx(check.margin));
  CHECK(check.margin < -0.03);
  const auto &margins = member(out, {"margins"}).items;
  REQUIRE(margins.size() == 4);
  const auto &refused = member(out, {"refused"}).items;
  REQUIRE(refused.size() == 4);
  for (size_t i = 0; i < margins.size(); i++) {
    CHECK(margins[i].number == doctest::Approx(space.margin(i, *pose)));
    CHECK(refused[i].boolean == (space.margin(i, *pose) < 0));
  }
  // where a link is: from knee A towards the joint
  const auto &link = member(out, {"bodies", "distal_a"}).items;
  REQUIRE(link.size() == 4);
  CHECK(link[0].number == doctest::Approx(pose->knee_a.x()));
  CHECK(link[0].number + 0.170 * link[2].number == doctest::Approx(pose->joint.x()));
  CHECK(link[1].number + 0.170 * link[3].number == doctest::Approx(pose->joint.y()));
  CHECK(member(out, {"bodies"}).keys.size() == 6);
  CHECK(member(out, {"bodies"}).find("rocker") == nullptr);
  // no pose at all
  CHECK(pose_json(space, {-150 * deg, -10 * deg}) ==
        "{\"pose\":false,\"ok\":false,\"reason\":\"no_pose\",\"limit\":null,\"margin\":0,"
        "\"text\":\"the links cannot get there, or not be followed "
        "there\",\"margins\":[null,null,null,null],"
        "\"refused\":[false,false,false,false],\"bodies\":{}}");
  // past a stop as well: a limit that would refuse it still says so
  auto stopped = stem();
  stopped.knee_a = AngleRange<double>{-1.2, 0.5};
  const SeatSpace both(
      Five(stopped),
      {.limits = {{.name = "a", .rule = espp::linkage::JointRange<double>{0, {1.0, 1.5}}},
                  {.name = "b", .rule = espp::linkage::JointRange<double>{0, {0.5, 1.5}}}}});
  const auto past_both = parsed(pose_json(both, {0.733, 2.566}));
  CHECK(member(past_both, {"reason"}).text == "stops");
  CHECK(member(past_both, {"refused"}).items.at(0).boolean);
  CHECK_FALSE(member(past_both, {"refused"}).items.at(1).boolean);
  stopped.knee_a.reset();
  stopped.knee_b = AngleRange<double>{0, 1};
  const SeatSpace by_b(Five(stopped), both.config());
  const auto past_b = parsed(pose_json(by_b, {0.733, 2.566}));
  CHECK(member(past_b, {"reason"}).text == "stops");
  CHECK(member(past_b, {"refused"}).items.at(0).boolean);

  // two parts that overlap when one is not convex: no telling how far
  const std::vector<V> corner_piece{V(-1, -1), V(1, -1),     V(1, 1),
                                    V(0.9, 1), V(0.9, -0.9), V(-1, -0.9)};
  const SeatSpace overlap(five,
                          {.limits = {{.name = "bracket",
                                       .rule = espp::linkage::Clearance<double>{
                                           {Body::Tool, {pose->tool * -1.0 + V(0, -0.95)}, 0.01},
                                           {Body::Ground, corner_piece}}}}});
  REQUIRE(overlap.is_valid());
  const auto stuck = parsed(pose_json(overlap, {home.x(), home.y()}));
  CHECK_FALSE(member(stuck, {"ok"}).boolean);
  CHECK(member(stuck, {"margins"}).items.at(0).is(JsonValue::Kind::Null));

  // a four-bar: its bodies, and past its stop
  const Four four(corner_leg());
  const LegSpace leg(four, {});
  const auto low = parsed(pose_json(leg, {109.26 * deg}));
  CHECK(member(low, {"ok"}).boolean);
  CHECK(member(low, {"bodies"}).keys.size() == 5);
  // where the links cannot close with every calibration error it is not a limit that refuses
  const LegSpace unsure(
      four, {.limits = {{.name = "wide", .rule = espp::linkage::JointRange<double>{0, {0, 6}}}},
             .joint_error = 0.5});
  bool found = false;
  for (int i = 0; i < 360 && !found; i++) {
    const auto far = four.forward(i * deg);
    if (!far || unsure.check(*far).reason != espp::linkage::Reason::NoPose)
      continue;
    found = true;
    CHECK_FALSE(member(parsed(pose_json(unsure, {i * deg})), {"refused"}).items.at(0).boolean);
  }
  const auto past = parsed(pose_json(leg, {1.0}));
  CHECK(member(past, {"reason"}).text == "stops");
  CHECK(member(past, {"margin"}).number == doctest::Approx(1.0 - 1.041));
  const LegSpace narrow(
      four, {.limits = {{.name = "t", .rule = espp::linkage::JointRange<double>{0, {1.5, 4}}}}});
  CHECK(member(parsed(pose_json(narrow, {1.0})), {"refused"}).items.at(0).boolean);
}

TEST_CASE("the grids: each cell is what the workspace says of the pose at its centre") {
  auto config = stem();
  config.knee_a = AngleRange<double>{10 * deg, 150 * deg};
  const Five five(config);
  auto limits = stem_limits();
  limits.joint_error = V(1 * deg, 1 * deg);
  const SeatSpace space(five, limits);
  const V min(-0.45, -0.6), max(0.6, 0.6);
  constexpr int nx = 91, ny = 83;
  const auto expected = [&](const std::optional<Five::Pose> &pose, const SeatSpace &by) {
    if (!pose)
      return std::optional<int>();
    const auto check = by.check(*pose);
    return std::optional<int>(check.ok()                                      ? -1
                              : check.reason == espp::linkage::Reason::Stops  ? -2
                              : check.reason == espp::linkage::Reason::NoPose ? -3
                                                                              : int(check.limit));
  };
  // every kind of answer has to come up, or this shows little
  std::array<int, 8> seen{};
  const auto compare = [&](const std::string &text, const V &low, const V &high, auto &&pose_at,
                           const SeatSpace &by) {
    const auto grid = parsed(text);
    CHECK((member(grid, {"nx"}).number == nx && member(grid, {"ny"}).number == ny));
    const auto &cells = member(grid, {"cells"}).items;
    REQUIRE(cells.size() == nx * ny);
    int wrong = 0;
    for (int i = 0; i < nx * ny; i++) {
      const V centre(low.x() + (high.x() - low.x()) * (i % nx + 0.5) / nx,
                     low.y() + (high.y() - low.y()) * (i / nx + 0.5) / ny);
      const auto want = expected(pose_at(centre), by);
      const auto &cell = cells[static_cast<size_t>(i)];
      seen[static_cast<size_t>(want.value_or(-4) + 4)]++;
      wrong +=
          want.has_value() != cell.is(JsonValue::Kind::Number) || (want && *want != cell.number);
    }
    CHECK(wrong == 0);
  };
  const auto by_tool = [&](const V &p) { return five.inverse(p); };
  const auto by_joints = [&](const V &p) { return five.forward(p); };
  compare(tool_grid_json(space, min, max, nx, ny), min, max, by_tool, space);
  const V low(-3.1, -3.1), high(3.1, 3.1);
  compare(joint_grid_json(space, low, high, nx, ny), low, high, by_joints, space);
  // one of the limits by itself, which is then the first
  for (int only : {0, 2, 3}) {
    CAPTURE(only);
    auto one = limits;
    one.limits = {limits.limits[static_cast<size_t>(only)]};
    const SeatSpace alone(five, one);
    compare(tool_grid_json(space, min, max, nx, ny, only), min, max, by_tool, alone);
    compare(joint_grid_json(space, low, high, nx, ny, only), low, high, by_joints, alone);
  }
  for (size_t which = 0; which < seen.size(); which++) {
    CAPTURE(which);
    CHECK(seen[which] > 0);
  }
  // no more cells than it may take, however many are asked for
  const auto many = parsed(tool_grid_json(space, V(0, 0.3), V(0.1, 0.4), 100000, -5));
  CHECK((member(many, {"nx"}).number == 400 && member(many, {"ny"}).number == 1));
  CHECK(member(many, {"cells"}).items.size() == 400);
  // limits that are not usable have no middle, and each says it refuses
  auto odd = limits;
  odd.joint_error = V(-1, 0);
  const auto no_use = parsed(limits_json(five, odd));
  CHECK_FALSE(member(no_use, {"valid"}).boolean);
  CHECK(member(no_use, {"middle"}).items.at(0).is(JsonValue::Kind::Null));
  CHECK(member(no_use, {"steps"}).items.at(0).is(JsonValue::Kind::Null));
  const auto each = parsed(pose_json(SeatSpace(five, odd), {42 * deg, 147 * deg}));
  for (const auto &one : member(each, {"refused"}).items)
    CHECK(one.boolean);
  // limits that are not usable refuse everything
  auto broken = limits;
  broken.limits.push_back({.name = "nothing yet"});
  const std::string none = tool_grid_json(SeatSpace(five, broken), min, max, nx, ny);
  CHECK_FALSE(contains(none, "-1,"));
  CHECK(contains(none, "-3,"));
}

TEST_CASE("crank_json: what refuses each point of a four-bar's path") {
  const Four four(corner_leg());
  const LegSpace space(
      four,
      {.limits = {
           {.name = "not all the way up", .rule = espp::linkage::JointRange<double>{0, {1.5, 4.0}}},
           {.name = "toggle",
            .rule = espp::linkage::Conditioning<double>{.holding = 0, .moving = 0.9}}}});
  REQUIRE(space.is_valid());
  constexpr int steps = 360;
  // a whole turn, about the middle of the crank's travel
  CHECK(path_angle(four, 0, steps) == doctest::Approx((1.041 + 4.607) / 2 - std::numbers::pi));
  CHECK(path_angle(four, steps, steps) == doctest::Approx((1.041 + 4.607) / 2 + std::numbers::pi));
  const auto said = parsed(crank_json(space, steps)).items;
  const auto path = member(parsed(path_json(four, steps)), {"points"}).items;
  const auto only = parsed(crank_json(space, steps, 1)).items;
  REQUIRE(said.size() == steps + 1);
  REQUIRE(path.size() == said.size());
  REQUIRE(only.size() == said.size());
  std::array<int, 5> seen{};
  for (int i = 0; i <= steps; i++) {
    const auto n = static_cast<size_t>(i);
    const auto pose = four.forward(path_angle(four, i, steps));
    REQUIRE(pose.has_value() == path[n].is(JsonValue::Kind::Array));
    REQUIRE(pose.has_value() == said[n].is(JsonValue::Kind::Number));
    if (!pose)
      continue;
    CHECK(path[n].items[0].number == doctest::Approx(pose->tool.x()));
    const auto check = space.check(*pose);
    CHECK(said[n].number == (check.ok()                                     ? -1
                             : check.reason == espp::linkage::Reason::Stops ? -2
                                                                            : int(check.limit)));
    seen[static_cast<size_t>(said[n].number + 2)]++;
    const bool in_travel = four.within_travel(*pose);
    CHECK((only[n].number == 0) == (in_travel && space.margin(1, *pose) < -1e-9));
  }
  CHECK((seen[0] > 0 && seen[1] > 0 && seen[2] > 0 && seen[3] > 0));
}

TEST_CASE("moves_json: whether a machine may go there, how far, and the way") {
  const Five five(stem());
  const SeatSpace space(five, stem_limits());
  // up and down the middle, and from corner to corner over a dent in the region
  const auto from = five.inverse(V(0.0, 0.24)), to = five.inverse(V(0.068, 0.45));
  REQUIRE((from && to));
  const auto fine = parsed(moves_json(space, {from->q.x(), from->q.y()}, {to->q.x(), to->q.y()}));
  CHECK(member(fine, {"pose"}).boolean);
  CHECK(member(fine, {"start"}).items.at(1).number == doctest::Approx(0.24));
  for (const char *way : {"joints", "line"}) {
    CAPTURE(way);
    CHECK(member(fine, {way, "ok"}).boolean);
    CHECK(member(fine, {way, "inside"}).boolean);
    CHECK(member(fine, {way, "fraction"}).number == 1);
    const auto &path = member(fine, {way, "path"}).items;
    REQUIRE(path.size() >= 2);
    CHECK(path.front().items[1].number == doctest::Approx(0.24));
    CHECK(path.back().items[1].number == doctest::Approx(0.45));
  }
  // the other way it is told where it stops, and the path still goes all the way there
  const auto dip = five.inverse(V(0.27, 0.29)), low = five.inverse(V(0.14, 0.235));
  REQUIRE((dip && low));
  REQUIRE((space.check(*dip).ok() && space.check(*low).ok()));
  const auto line = space.check_line(*dip, low->tool);
  const auto turn = space.check_move(*dip, *low);
  const auto stopped =
      parsed(moves_json(space, {dip->q.x(), dip->q.y()}, {low->q.x(), low->q.y()}));
  REQUIRE_FALSE(line.ok());
  CHECK_FALSE(member(stopped, {"line", "ok"}).boolean);
  CHECK(member(stopped, {"line", "text"}).text == "clearance region");
  CHECK(member(stopped, {"line", "limit"}).number == 3);
  CHECK(member(stopped, {"line", "fraction"}).number == doctest::Approx(line.fraction));
  CHECK(member(stopped, {"line", "tool"}).items.at(0).number ==
        doctest::Approx(line.pose.tool.x()));
  CHECK(member(stopped, {"joints", "ok"}).boolean == turn.ok());
  CHECK(member(stopped, {"joints", "fraction"}).number == doctest::Approx(turn.fraction));
  const auto &way = member(stopped, {"joints", "path"}).items;
  REQUIRE(way.size() == 61);
  CHECK(way.back().items[0].number == doctest::Approx(0.14));
  CHECK(way.back().items[1].number == doctest::Approx(0.235));
  // from below the region: only further in
  const V home(14.03 * deg, 168.88 * deg);
  const auto up = five.inverse(V(0.066, 0.22));
  const auto back = parsed(moves_json(space, {home.x(), home.y()}, {up->q.x(), up->q.y()}));
  CHECK(member(back, {"line", "ok"}).boolean);
  CHECK(member(back, {"line", "reason"}).text == "returning");
  CHECK_FALSE(member(back, {"line", "inside"}).boolean);
  const auto down = parsed(moves_json(space, {up->q.x(), up->q.y()}, {home.x(), home.y()}));
  CHECK_FALSE(member(down, {"line", "ok"}).boolean);
  CHECK(member(down, {"line", "fraction"}).number < 0.05);
  // one that cannot begin still says where it was to go, and which way
  const V lower(-20.975 * deg, 143.88 * deg);
  // (given a turn away: the motors turn about the middle of the bench study's angles)
  constexpr double a_turn = 2 * std::numbers::pi;
  const auto stuck =
      parsed(moves_json(space, {home.x(), home.y()}, {lower.x() + a_turn, lower.y() - a_turn}));
  REQUIRE(member(stuck, {"joints", "fraction"}).number == 0);
  CHECK(member(stuck, {"joints", "from"}).items.at(0).number == doctest::Approx(home.x()));
  CHECK(member(stuck, {"joints", "to"}).items.at(0).number == doctest::Approx(lower.x()));
  CHECK(member(stuck, {"joints", "to"}).items.at(1).number == doctest::Approx(lower.y()));
  CHECK(member(stuck, {"joints", "path"}).items.size() == 61);
  // the joint angles as the motors turn them: about the bench study's middle, so not over 180
  const auto over = five.inverse(V(-0.03, 0.30));
  REQUIRE(over.has_value());
  const auto turned = parsed(
      moves_json(space, {over->q.x(), over->q.y() - 2 * std::numbers::pi}, {to->q.x(), to->q.y()}));
  CHECK(std::abs(member(turned, {"joints", "from"}).items.at(1).number - 150 * deg) < 1);
  // without a middle, the shorter way from where it is, on past half a turn
  const Five open(presets().at(2).config);
  const SeatSpace unlimited(open, {});
  const auto round =
      parsed(moves_json(unlimited, {(178 - 360) * deg, -60 * deg}, {-120 * deg, -60 * deg}));
  CHECK(member(round, {"joints", "from"}).items.at(0).number == doctest::Approx(-182 * deg));
  CHECK(member(round, {"joints", "to"}).items.at(0).number == doctest::Approx(-120 * deg));
  const auto over_half =
      parsed(moves_json(unlimited, {-120 * deg, -60 * deg}, {170 * deg, -60 * deg}));
  CHECK(member(over_half, {"joints", "to"}).items.at(0).number == doctest::Approx(-190 * deg));
  // the end is taken from where the start is, some turns on
  const auto on_and_on =
      parsed(moves_json(unlimited, {(600) * deg, -60 * deg}, {250 * deg, -60 * deg}));
  CHECK(member(on_and_on, {"joints", "from"}).items.at(0).number == doctest::Approx(600 * deg));
  CHECK(member(on_and_on, {"joints", "to"}).items.at(0).number == doctest::Approx(610 * deg));
  // a middle that the angles are a turn away from
  const SeatSpace centred(open, {.center = V(-120 * deg, -60 * deg)});
  const auto brought = parsed(moves_json(centred, {240 * deg, 300 * deg}, {250 * deg, 290 * deg}));
  CHECK(member(brought, {"joints", "from"}).items.at(0).number == doctest::Approx(-120 * deg));
  CHECK(member(brought, {"joints", "to"}).items.at(0).number == doctest::Approx(-110 * deg));
  CHECK(member(brought, {"joints", "to"}).items.at(1).number == doctest::Approx(-70 * deg));
  // no pose at one of the ends
  CHECK(contains(moves_json(space, {home.x(), home.y()}, {-150 * deg, -10 * deg}),
                 "{\"pose\":false,\"start\":[0.0659"));
  CHECK(moves_json(space, {-150 * deg, -10 * deg}, {home.x(), home.y()}) ==
        "{\"pose\":false,\"start\":null}");

  // joints that are stopped on their way: how far they got, and all of the way they had to go
  const auto all_presets = presets();
  const auto &post = all_presets.at(3);
  const Five around(post.config);
  const SeatSpace bench(around, post.limits);
  const auto left = around.inverse(V(-0.13, -0.18));
  REQUIRE(left.has_value());
  const auto hit = parsed(moves_json(bench, {post.q.x(), post.q.y()}, {left->q.x(), left->q.y()}));
  const auto &swing = member(hit, {"joints"});
  CHECK(member(swing, {"text"}).text == "link A to post");
  CHECK((member(swing, {"fraction"}).number > 0.3 && member(swing, {"fraction"}).number < 0.7));
  const auto &whole = member(swing, {"path"}).items;
  CHECK(whole.back().items[0].number == doctest::Approx(-0.13));
  CHECK(whole.back().items[1].number == doctest::Approx(-0.18));
  // the tool was stopped where the way is at that share of it
  const auto near_stop = static_cast<size_t>(member(swing, {"fraction"}).number * 60);
  const auto &before = whole[near_stop].items, &after = whole[near_stop + 1].items;
  const double stopped_at = member(swing, {"tool"}).items[0].number;
  CHECK((stopped_at <= before[0].number && stopped_at >= after[0].number));

  // To an angle opposite the middle, as near either way round: the way drawn is the way it
  // was checked, so the tool was stopped on it.
  const Four turning(four_presets().at(1).config);
  const LegSpace half(
      turning, {.limits = {{.name = "t",
                            .rule = espp::linkage::JointRange<double>{0, {10 * deg, 350 * deg}}}}});
  for (int start = 20; start <= 340; start += 10) {
    CAPTURE(start);
    const auto json = parsed(moves_json(half, {start * deg}, {0.0}));
    const auto &there = member(json, {"joints"});
    const double share = member(there, {"fraction"}).number;
    const double from_a = member(there, {"from"}).items.at(0).number;
    const double to_a = member(there, {"to"}).items.at(0).number;
    const auto at_stop = turning.forward(from_a + (to_a - from_a) * share);
    REQUIRE(at_stop.has_value());
    CHECK(at_stop->tool.x() == doctest::Approx(member(there, {"tool"}).items.at(0).number));
    CHECK(at_stop->tool.y() == doctest::Approx(member(there, {"tool"}).items.at(1).number));
  }

  // One that cannot begin (it only gets further out) would still go round by the middle, the
  // longer way from 20 to 340 degrees.
  auto outward = half.config();
  outward.limits.push_back(
      {.name = "out", .rule = LegSpace::Custom([](const Four::Pose &pose) { return -pose.q; })});
  const auto none = parsed(moves_json(LegSpace(turning, outward), {20 * deg}, {-20 * deg}));
  CHECK(member(none, {"joints", "fraction"}).number == 0);
  CHECK(member(none, {"joints", "to"}).items.at(0).number == doctest::Approx(340 * deg));
  // and with no middle the shorter way from where it is
  const LegSpace no_middle(turning, {.limits = {outward.limits.back()}});
  const auto shorter = parsed(moves_json(no_middle, {170 * deg}, {-150 * deg}));
  CHECK(member(shorter, {"joints", "fraction"}).number == 0);
  CHECK(member(shorter, {"joints", "to"}).items.at(0).number == doctest::Approx(210 * deg));
  // along a line a joint may go the other way round than with the joints together
  const Five round_about({.pivot_a = V(-0.015487835090607416, 0.2837360034696758),
                          .pivot_b = V(0.033261197619140204, 0.24106415114365515),
                          .proximal_a = 0.2978416766505689,
                          .distal_a = 0.3871609860099853,
                          .proximal_b = 0.3568078273441643,
                          .distal_b = 0.4734935605898499,
                          .bend_a = espp::linkage::Bend::Cw,
                          .bend_b = espp::linkage::Bend::Ccw,
                          .closure = Side::Left});
  const auto apart =
      parsed(moves_json(SeatSpace(round_about, {}), {0.5819634 * deg, -55.5023214 * deg},
                        {-178.4393505 * deg, 71.9849804 * deg}));
  CHECK(member(apart, {"line", "ok"}).boolean);
  CHECK(member(apart, {"line", "to"}).items.at(0).number == doctest::Approx(181.5606495 * deg));
  CHECK(member(apart, {"joints", "to"}).items.at(0).number == doctest::Approx(-178.4393505 * deg));

  // a four-bar's tool has one way: no line
  const Four four(corner_leg());
  const LegSpace leg(four, {});
  const auto lift = parsed(moves_json(leg, {109.26 * deg}, {4.0}));
  CHECK(member(lift, {"joints", "ok"}).boolean);
  CHECK(member(lift, {"line"}).is(JsonValue::Kind::Null));
  CHECK(member(lift, {"joints", "path"}).items.back().items[1].number ==
        doctest::Approx(four.forward(4.0)->tool.y()));
}

TEST_CASE("workspace: the same questions in float") {
  using FiveF = espp::FiveBar<float>;
  const FiveF five(stem().cast<float>());
  const espp::Workspace<FiveF> space(five, stem_limits().cast<FiveF>());
  CHECK(contains(limits_json(five, space.config()), "{\"valid\":true"));
  CHECK(contains(pose_json(space, {42 * deg, 147 * deg}), "\"reason\":\"inside\""));
  CHECK(contains(pose_json(space, {14.03 * deg, 168.88 * deg}), "\"text\":\"clearance region\""));
  CHECK(contains(tool_grid_json(space, V(0.06, 0.3), V(0.07, 0.31), 1, 1), "\"cells\":[-1]"));
  CHECK(contains(joint_grid_json(space, V(42, 147) * deg, V(42.1, 147.1) * deg, 1, 1),
                 "\"cells\":[-1]"));
  check_numbers(moves_json(space, {42 * deg, 147 * deg}, {14.03 * deg, 168.88 * deg}));
}

TEST_CASE("what the page calls: each function asks what it says, of what was set last") {
  const auto set_stem = [] {
    return lk_set(0, 0, 0.17, 0, 0.31, 0.17, 0.27, 0.27, 0.1, 0, 0, 1, 1, 0, 0, 0, 0, 0, 0);
  };
  const std::string limits = written<Five>(stem_limits());
  const Five five_bar(stem());
  const SeatSpace space(five_bar, stem_limits());
  CHECK(lk_precision(0) == std::string("{\"precision\":\"double\"}"));
  CHECK(set_stem() == check_json(stem()));
  CHECK(lk_limits(0, limits.c_str()) == limits_json(five_bar, stem_limits()));
  CHECK(lk_check(0.7, 2.5) == pose_json(space, {0.7, 2.5}));
  CHECK(lk_moves(0.7, 2.5, 0.6, 2.7) == moves_json(space, {0.7, 2.5}, {0.6, 2.7}));
  for (int only : {-1, 1, 3}) {
    CAPTURE(only);
    CHECK(lk_allowed(-0.5, -0.4, 0.6, 0.7, 30, 20, only) ==
          tool_grid_json(space, V(-0.5, -0.4), V(0.6, 0.7), 30, 20, only));
    CHECK(lk_allowed_joints(-0.5, 1.4, 1.6, 3.7, 30, 20, only) ==
          joint_grid_json(space, V(-0.5, 1.4), V(1.6, 3.7), 30, 20, only));
  }
  // (an answer is there until the next one)
  const std::string by_region = lk_allowed_joints(-0.5, 1.4, 1.6, 3.7, 30, 20, 3);
  const std::string by_pin = lk_allowed_joints(-0.5, 1.4, 1.6, 3.7, 30, 20, 0);
  CHECK(by_region != by_pin);
  // each knee's stops are its own
  auto stopped = stem();
  stopped.knee_a = AngleRange<double>{-1, 2};
  stopped.knee_b = AngleRange<double>{-2.5, 0.5};
  lk_set(0, 0, 0.17, 0, 0.31, 0.17, 0.27, 0.27, 0.1, 0, 0, 1, 1, 1, -1, 2, 1, -2.5, 0.5);
  CHECK(lk_forward(0.7, 2.5, 0, 0) == forward_json(Five(stopped), V(0.7, 2.5), V(0, 0)));
  CHECK(lk_check(0.7, 2.5) == pose_json(SeatSpace(Five(stopped), {}), {0.7, 2.5}));
  CHECK(lk_check(0.3, 3.3) == pose_json(SeatSpace(Five(stopped), {}), {0.3, 3.3}));
  set_stem();
  lk_limits(0, limits.c_str());
  CHECK(lk_reach(-0.5, -0.4, 0.6, 0.7, 30, 20) ==
        reach_json(five_bar, V(-0.5, -0.4), V(0.6, 0.7), 30, 20));
  // the other precision has the same limits, and answers in its own
  using FiveF = espp::FiveBar<float>;
  const espp::Workspace<FiveF> single(FiveF(stem().cast<float>()), stem_limits().cast<FiveF>());
  lk_precision(1);
  CHECK(lk_check(0.7, 2.5) == pose_json(single, {0.7, 2.5}));
  lk_precision(0);
  CHECK(lk_check(0.7, 2.5) == pose_json(space, {0.7, 2.5}));
  // limits that cannot be read refuse every pose, in both: also when what could be read of them
  // limits nothing
  CHECK(contains(lk_limits(0, "{\"joint_error\":[0.1],\"limits\":[]}"), "\"valid\":false"));
  CHECK(contains(lk_check(0.7, 2.5), "\"reason\":\"invalid\""));
  CHECK(lk_limits(0, "{\"limits\":[{\"type\":\"conditioning\",\"holding\":0.1},{}]}") ==
        std::string("{\"valid\":false,\"reason\":\"limit 2: type is missing\",\"limits\":[],"
                    "\"middle\":[null,null],\"steps\":[]}"));
  for (int precision : {0, 1}) {
    lk_precision(precision);
    CHECK(contains(lk_check(0.7, 2.5), "\"ok\":false,\"reason\":\"invalid\""));
  }
  lk_precision(0);
  // another geometry has none until it is given some
  lk_limits(0, limits.c_str());
  REQUIRE(contains(lk_check(14.03 * deg, 168.88 * deg), "\"ok\":false"));
  set_stem();
  for (int precision : {1, 0}) {
    lk_precision(precision);
    CHECK(contains(lk_check(14.03 * deg, 168.88 * deg), "\"ok\":true"));
  }

  // a four-bar's, beside the five-bar's
  const auto config = corner_leg();
  const Four leg(config);
  const Limits<Four> travel{
      .limits = {{.name = "t", .rule = espp::linkage::JointRange<double>{0, {1.5, 4.0}}},
                 {.name = "s", .rule = espp::linkage::Conditioning<double>{0, 0.9}}}};
  const LegSpace legs(leg, travel);
  lk_four_set(config.pivot_a.x(), config.pivot_a.y(), config.pivot_b.x(), config.pivot_b.y(),
              config.crank, config.coupler, config.rocker, 0, 1, config.tool.x(), config.tool.y(),
              config.parallel_offset.x(), config.parallel_offset.y(), 1, 1.041, 4.607);
  CHECK(lk_limits(1, written<Four>(travel).c_str()) == limits_json(leg, travel));
  CHECK(lk_four_check(1.4) == pose_json(legs, {1.4}));
  CHECK(lk_four_moves(1.6, 4.2) == moves_json(legs, {1.6}, {4.2}));
  CHECK(lk_four_allowed(90, -1) == crank_json(legs, 90));
  CHECK(lk_four_allowed(90, 1) == crank_json(legs, 90, 1));
  const std::string by_sine = lk_four_allowed(90, 1), by_travel = lk_four_allowed(90, 0);
  CHECK(by_sine != by_travel);
  CHECK(contains(lk_check(14.03 * deg, 168.88 * deg), "\"ok\":true")); // the five-bar's are its own

  // a file's text, as it is
  CHECK(lk_read_file("{\"workspace\":{},\"workspace\":{}}") ==
        std::string("{\"ok\":false,\"reason\":\"\\\"workspace\\\" is in it twice\","
                    "\"workspace\":null}"));
}

TEST_CASE("a pose solved on a limit is on it: the page asks by the angles it was given") {
  const Five five(stem());
  const SeatSpace space(
      five,
      {.limits = {{.name = "region",
                   .rule = espp::linkage::PointRegion<double>{
                       .outline = {V(-0.1, 0.25), V(0.3, 0.25), V(0.3, 0.5), V(-0.1, 0.5)}}}}});
  int refused = 0;
  for (int i = 0; i < 200; i++) {
    const auto solved = parsed(inverse_json(five, V(-0.05 + 0.001 * i, 0.25), V(0, 0)));
    const auto &q = member(solved.items.at(0), {}).items; // its solutions
    const auto &angles = member(q.at(0), {"q"}).items;
    refused +=
        !member(parsed(pose_json(space, {angles[0].number, angles[1].number})), {"ok"}).boolean;
  }
  CHECK(refused == 0);
  const Four four(corner_leg());
  const auto forward = parsed(forward_json(four, 1.0 / 3 + 1, V(0, 0)));
  CHECK(member(forward, {"pose", "q"}).number == 1.0 / 3 + 1);
  const V beside(-0.4, 0.1);
  CHECK(member(parsed(nearest_json(four, beside, 1.5, 1)), {"q"}).number ==
        nearest(four, beside, 1.5, 1).value());
}
