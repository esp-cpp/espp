// Host tests of the linkage component (see test/EsppTest.cmake and
// test/README.md): FiveBar against golden poses of real machines, its
// properties (forward / inverse round trips on every branch, the Jacobian
// against finite differences, statics by virtual work, continuity across
// +-pi, mirrored mounts, float against double, random geometries, input that
// is not finite), regressions for the bugs found in the firmware the
// component replaces, and JointMap. From the repository root:
//
//   cmake -S test -B build/test && cmake --build build/test -j
//   ctest --test-dir build/test -L linkage --output-on-failure
//
// The golden poses are also written to golden_poses.json (next to this file)
// for the other implementations (the web console's solver, Python, the
// simulation) to check against; "golden poses: the committed file is up to
// date" fails when it is stale, and the skipped case "generate the golden
// poses file" rewrites it:
//
//   linkage_host_test --no-skip -tc="generate the golden poses file"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <numbers>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

#include <doctest/doctest.h>

#include "five_bar.hpp"
#include "format.hpp"
#include "golden_four_bar.hpp"
#include "joint_map.hpp"
#include "linkage_console.hpp"

using espp::FiveBar;
using espp::JointMap;
using espp::linkage::AngleRange;
using espp::linkage::Bend;
using espp::linkage::Side;

namespace {

constexpr double kPi = std::numbers::pi;
constexpr double deg(double d) { return d * kPi / 180.0; }

using V = espp::Vector2d<double>;
using F = espp::Vector2d<float>;
using Five = FiveBar<double>;

bool near(double a, double b, double tol) { return std::abs(a - b) <= tol; }
bool near(const V &a, const V &b, double tol) { return a.distance(b) <= tol; }
bool near_angle(double a, double b, double tol) {
  return std::abs(espp::angle_difference(a, b)) <= tol;
}

// --- golden poses ------------------------------------------------------------

struct GoldenPose {
  std::string name;
  V q;                       ///< rad
  V tool;                    ///< m
  std::optional<V> knee_a{}; ///< m
  std::optional<V> knee_b{}; ///< m
  std::optional<V> joint{};  ///< m
};

struct GoldenLinkage {
  std::string name;
  std::string source;
  Five::Config config;
  double length_tolerance{0}; ///< m: the source's rounding
  double angle_tolerance{0};  ///< rad
  std::vector<GoldenPose> poses;
};

/// The STEM seat linkage (prototype-fw STEM_V3, Geometry.md: sections 4, 5,
/// 7 and 11; analysis frame, origin at motor M1, +x toward M2, +y up). Arm A
/// is the red crank M1 -> J2 and the purple bar J2 -> J3 -> M3 (the tool, 100
/// mm past J3); arm B is the yellow crank M2 -> J1 and the green link J1 -> J3.
GoldenLinkage stem_seat() {
  return {.name = "stem_seat",
          .source = "prototype-fw STEM_V3/Geometry.md section 7 (the five edge poses)",
          .config = {.pivot_a = V(0.0, 0.0),
                     .pivot_b = V(0.170, 0.0),
                     .proximal_a = 0.310,
                     .distal_a = 0.170,
                     .proximal_b = 0.270,
                     .distal_b = 0.270,
                     .tool = V(0.100, 0.0),
                     .bend_a = Bend::Ccw,
                     .bend_b = Bend::Cw,
                     .closure = Side::Right},
          // the table's 0.01 mm and 0.01 deg rounding: 0.01 deg is 0.05 mm on a 310 mm crank
          .length_tolerance = 1e-4,
          .angle_tolerance = deg(0.02),
          .poses = {
              {"home", V(deg(14.03), deg(168.88)), V(0.066, 0.2085), V{0.30076, 0.07513},
               V{-0.09493, 0.05207}, V{0.15295, 0.15910}},
              {"full_down", V(deg(3.95), deg(178.06)), V(0.066, 0.1385), V{0.30926, 0.02136},
               V{-0.09985, 0.00913}, V{0.15610, 0.09511}},
              {"full_up", V(deg(74.67), deg(129.36)), V(0.066, 0.5685), V{0.08195, 0.29897},
               V{-0.00122, 0.20877}, V{0.07191, 0.46867}},
              {"max_forward", V(deg(-10.93), deg(118.10)), V(0.266, 0.2085), V{0.30438, -0.05876},
               V{0.04285, 0.23818}, V{0.28021, 0.10952}},
              {"max_rearward", V(deg(40.45), deg(-178.46)), V(-0.034, 0.2085), V{0.23590, 0.20113},
               V{-0.09990, -0.00728}, V{0.06596, 0.20577}},
          }};
}

/// The lift-drive base's middle 5-bar (prototype-fw base_linkage,
/// base_geometry.hpp, December 2026 CAD Rev N; CAD xy view): arm A is the
/// front crank, arm B the rear; the tool is the wheel axle, the shared joint.
GoldenLinkage base_middle() {
  return {.name = "base_middle",
          .source = "prototype-fw base_linkage/main/base_geometry.hpp (the CAD pose)",
          .config = {.pivot_a = V(-0.065, 0.2607),
                     .pivot_b = V(0.065, 0.2607),
                     .proximal_a = 0.16001,
                     .distal_a = 0.23503,
                     .proximal_b = 0.16001,
                     .distal_b = 0.23503,
                     .bend_a = Bend::Ccw,
                     .bend_b = Bend::Cw,
                     .closure = Side::Right},
          // the CAD pose's axle is given to 0.1 mm
          .length_tolerance = 1e-4,
          .angle_tolerance = deg(0.05),
          .poses = {{"cad", V(deg(198.55), deg(-18.55)), V(0.0, 0.1188)}}};
}

std::vector<GoldenLinkage> golden() { return {stem_seat(), base_middle()}; }

const char *kGoldenFile = "golden_poses.json";

std::string json_vector(const V &v) { return fmt::format("[{}, {}]", v.x(), v.y()); }
const char *json_bend(Bend b) { return b == Bend::Ccw ? "ccw" : "cw"; }
const char *json_side(Side s) { return s == Side::Left ? "left" : "right"; }

std::string golden_json() {
  std::ostringstream out;
  out << "{\n"
      << "  \"format\": \"espp.linkage.golden/1\",\n"
      << "  \"note\": \"Generated by components/linkage/test/linkage_host_test.cpp (\\\"generate "
         "the golden poses file\\\"); edit the catalogue there. SI units (m, rad); angles "
         "counter-clockwise in the linkage's plane. A pose's q gives its tool (and the other "
         "points listed) by forward kinematics, and its tool (a four-bar's: its height v) gives "
         "its q by inverse kinematics, within the linkage's tolerances.\",\n"
      << "  \"linkages\": [\n";
  const auto linkages = golden();
  for (size_t i = 0; i < linkages.size(); i++) {
    const auto &l = linkages[i];
    const auto &c = l.config;
    out << "    {\n"
        << "      \"name\": \"" << l.name << "\",\n"
        << "      \"type\": \"five_bar\",\n"
        << "      \"source\": \"" << l.source << "\",\n"
        << "      \"config\": {\n"
        << "        \"pivot_a\": " << json_vector(c.pivot_a) << ",\n"
        << "        \"pivot_b\": " << json_vector(c.pivot_b) << ",\n"
        << fmt::format("        \"proximal_a\": {},\n        \"distal_a\": {},\n", c.proximal_a,
                       c.distal_a)
        << fmt::format("        \"proximal_b\": {},\n        \"distal_b\": {},\n", c.proximal_b,
                       c.distal_b)
        << "        \"tool\": " << json_vector(c.tool) << ",\n"
        << "        \"bend_a\": \"" << json_bend(c.bend_a) << "\",\n"
        << "        \"bend_b\": \"" << json_bend(c.bend_b) << "\",\n"
        << "        \"closure\": \"" << json_side(c.closure) << "\"\n"
        << "      },\n"
        << fmt::format("      \"tolerance\": {{\"length\": {}, \"angle\": {}}},\n",
                       l.length_tolerance, l.angle_tolerance)
        << "      \"poses\": [\n";
    for (size_t j = 0; j < l.poses.size(); j++) {
      const auto &p = l.poses[j];
      out << "        {\"name\": \"" << p.name << "\", \"q\": " << json_vector(p.q)
          << ", \"tool\": " << json_vector(p.tool);
      if (p.knee_a)
        out << ", \"knee_a\": " << json_vector(*p.knee_a);
      if (p.knee_b)
        out << ", \"knee_b\": " << json_vector(*p.knee_b);
      if (p.joint)
        out << ", \"joint\": " << json_vector(*p.joint);
      out << "}" << (j + 1 < l.poses.size() ? "," : "") << "\n";
    }
    out << "      ]\n"
        << "    },\n";
  }
  {
    const auto l = golden_four_bar::corner();
    const auto &c = l.config;
    out << "    {\n"
        << "      \"name\": \"" << l.name << "\",\n"
        << "      \"type\": \"four_bar\",\n"
        << "      \"source\": \"" << l.source << "\",\n"
        << "      \"config\": {\n"
        << "        \"pivot_a\": " << json_vector(c.pivot_a) << ",\n"
        << "        \"pivot_b\": " << json_vector(c.pivot_b) << ",\n"
        << fmt::format(
               "        \"crank\": {},\n        \"coupler\": {},\n        \"rocker\": {},\n",
               c.crank, c.coupler, c.rocker)
        << "        \"closure\": \"" << json_side(c.closure) << "\",\n"
        << "        \"tool_link\": \""
        << (c.tool_link == espp::linkage::Link::Rocker ? "rocker" : "coupler") << "\",\n"
        << "        \"tool\": " << json_vector(c.tool) << ",\n"
        << "        \"parallel_offset\": " << json_vector(c.parallel_offset) << ",\n"
        << "        \"travel\": " << json_vector(V(c.travel->min, c.travel->max)) << "\n"
        << "      },\n"
        << fmt::format("      \"tolerance\": {{\"length\": {}, \"angle\": {}}},\n",
                       l.length_tolerance, l.angle_tolerance)
        << "      \"poses\": [\n";
    for (size_t j = 0; j < l.poses.size(); j++) {
      const auto &p = l.poses[j];
      out << "        {\"name\": \"" << p.name << "\", \"q\": " << fmt::format("{}", p.q)
          << ", \"tool\": " << json_vector(p.tool)
          << ", \"crank_pin\": " << json_vector(p.crank_pin)
          << ", \"joint\": " << json_vector(p.joint) << "}" << (j + 1 < l.poses.size() ? "," : "")
          << "\n";
    }
    out << "      ]\n"
        << "    }\n";
  }
  out << "  ]\n}\n";
  return out.str();
}

/// A config in float.
FiveBar<float>::Config to_float(const Five::Config &c) { return c.cast<float>(); }

/// A deterministic pseudo-random number in [lo, hi).
struct Random {
  uint64_t state{0x9e3779b97f4a7c15ull};
  double operator()(double lo, double hi) {
    state = state * 6364136223846793005ull + 1442695040888963407ull;
    return lo + (hi - lo) * static_cast<double>(state >> 11) / static_cast<double>(1ull << 53);
  }
};

/// The same geometry built in another branch.
Five::Config with_branch(Five::Config c, Bend a, Bend b, Side closure) {
  c.bend_a = a;
  c.bend_b = b;
  c.closure = closure;
  return c;
}

/// A config mirrored across the v axis (u -> -u): the same machine seen from
/// the other side, as a mirrored leg is.
Five::Config mirrored(Five::Config c) {
  auto m = [](const V &v) { return V{-v.x(), v.y()}; };
  auto flip = [](Bend b) { return b == Bend::Ccw ? Bend::Cw : Bend::Ccw; };
  c.pivot_a = m(c.pivot_a);
  c.pivot_b = m(c.pivot_b);
  c.tool = V{c.tool.x(), -c.tool.y()}; // across distal A flips with the turn
  c.bend_a = flip(c.bend_a);
  c.bend_b = flip(c.bend_b);
  c.closure = c.closure == Side::Left ? Side::Right : Side::Left;
  return c;
}

} // namespace

// --- golden ------------------------------------------------------------------

TEST_CASE("golden poses: forward kinematics reproduces each pose") {
  for (const auto &l : golden()) {
    const Five five(l.config);
    REQUIRE(five.is_valid());
    for (const auto &p : l.poses) {
      CAPTURE(l.name);
      CAPTURE(p.name);
      const auto pose = five.forward(p.q);
      REQUIRE(pose);
      CHECK(near(pose->tool, p.tool, l.length_tolerance));
      if (p.knee_a)
        CHECK(near(pose->knee_a, *p.knee_a, l.length_tolerance));
      if (p.knee_b)
        CHECK(near(pose->knee_b, *p.knee_b, l.length_tolerance));
      if (p.joint)
        CHECK(near(pose->joint, *p.joint, l.length_tolerance));
    }
  }
}

TEST_CASE("golden poses: inverse kinematics finds each pose's angles, in one branch only") {
  for (const auto &l : golden()) {
    const Five five(l.config);
    for (const auto &p : l.poses) {
      CAPTURE(l.name);
      CAPTURE(p.name);
      const auto pose = five.inverse(p.tool);
      REQUIRE(pose);
      CHECK(near_angle(pose->q.x(), p.q.x(), l.angle_tolerance));
      CHECK(near_angle(pose->q.y(), p.q.y(), l.angle_tolerance));
      const auto all = five.inverse_all(p.tool);
      CHECK(std::count_if(all.begin(), all.end(), [](const auto &s) { return s.configured; }) == 1);
    }
  }
}

TEST_CASE("golden poses: float agrees with double") {
  for (const auto &l : golden()) {
    const FiveBar<float> five(to_float(l.config));
    for (const auto &p : l.poses) {
      CAPTURE(l.name);
      CAPTURE(p.name);
      const auto pose = five.forward(F(static_cast<float>(p.q.x()), static_cast<float>(p.q.y())));
      REQUIRE(pose);
      CHECK(near(pose->tool.x(), p.tool.x(), 2 * l.length_tolerance));
      CHECK(near(pose->tool.y(), p.tool.y(), 2 * l.length_tolerance));
      const auto back =
          five.inverse(F(static_cast<float>(p.tool.x()), static_cast<float>(p.tool.y())));
      REQUIRE(back);
      CHECK(near_angle(back->q.x(), p.q.x(), 2 * l.angle_tolerance));
      CHECK(near_angle(back->q.y(), p.q.y(), 2 * l.angle_tolerance));
    }
  }
}

TEST_CASE("float: forward() reproduces inverse() over the STEM's travel and its whole reach") {
  // In float the reach tolerance (256 epsilon of the size, about 37 um for
  // the STEM) lets inverse() take a target just past the reach; its pose must
  // still be one forward() reproduces, with the tool on the reach. And the
  // joint's side of the knee line is decided to a few epsilon, so near a
  // parallel singularity inverse() does not return the other closure.
  const FiveBar<float> five(to_float(stem_seat().config));
  // the design travel: x -34 to 266 mm, y_plate 290 to 720 mm (y = y_plate - 151.5)
  int solved = 0, refused = 0;
  float worst_pose = 0, worst_target = 0;
  for (float x = -0.034f; x <= 0.2661f; x += 0.001f) {
    for (float y = 0.1385f; y <= 0.5686f; y += 0.001f) {
      const F target{x, y};
      const auto ik = five.inverse(target);
      if (!ik)
        continue;
      solved++;
      const auto fk = five.forward(ik->q);
      if (!fk) {
        refused++;
        continue;
      }
      worst_pose = std::max(worst_pose, fk->tool.distance(ik->tool));
      worst_target = std::max(worst_target, ik->tool.distance(target));
    }
  }
  CHECK(solved > 100000);
  CHECK(refused == 0);
  CHECK(worst_pose < 2e-6f);   // forward(inverse(p)) is inverse(p)
  CHECK(worst_target < 5e-5f); // and p, to the reach tolerance at the top corners
  // the whole reach, near both singularities
  solved = refused = 0;
  float worst = 0;
  for (float x = -0.65f; x <= 0.85f; x += 0.002f) {
    for (float y = -0.65f; y <= 0.85f; y += 0.002f) {
      const F target{x, y};
      const auto ik = five.inverse(target);
      if (!ik)
        continue;
      solved++;
      const auto fk = five.forward(ik->q);
      if (!fk) {
        refused++;
        continue;
      }
      worst = std::max(worst, fk->tool.distance(target));
    }
  }
  CHECK(solved > 100000);
  CHECK(refused == 0);
  CHECK(worst < 4e-4f); // 0.19 mm, at a parallel singularity
  // the regressions: just past the top of the reach, forward() refused the
  // angles inverse() returned (or put the tool 0.21 mm off) ...
  for (const F target : {F(0.0630f, 0.5766f), F(0.1375f, 0.5635f), F(0.066f, 0.576266f)}) {
    CAPTURE(target.x());
    CAPTURE(target.y());
    const auto ik = five.inverse(target);
    REQUIRE(ik);
    const auto fk = five.forward(ik->q);
    REQUIRE(fk);
    CHECK(fk->tool.distance(ik->tool) < 2e-6f);
    CHECK(fk->tool.distance(target) < 5e-5f);
  }
  // ... and near a parallel singularity it returned the other closure, 0.74 mm off
  if (const auto ik = five.inverse(F(-0.0995f, -0.0123f))) {
    const auto fk = five.forward(ik->q);
    REQUIRE(fk);
    CHECK(fk->tool.distance(ik->tool) < 2e-6f);
  }
}

TEST_CASE("a straight knee is labelled with the configured bend") {
  // float, at the top of the STEM's reach at x = 66 mm: knee A is straight to
  // within float's rounding, and was labelled cw while configured ccw
  const auto l = stem_seat();
  const FiveBar<float> five(to_float(l.config));
  const auto all = five.inverse_all(F(0.066f, 0.576266f));
  const auto configured =
      std::find_if(all.begin(), all.end(), [](const auto &s) { return s.configured; });
  REQUIRE(configured != all.end());
  CHECK(configured->bend_a == l.config.bend_a);
  CHECK(configured->bend_b == l.config.bend_b);
  CHECK(configured->closure == l.config.closure);
  // and in double every configured solution carries exactly the configured labels
  const Five d(l.config);
  for (double y = 0.12; y <= 0.58; y += 0.0005) {
    for (const auto &s : d.inverse_all(V(0.066, y))) {
      if (!s.configured)
        continue;
      CAPTURE(y);
      CHECK(s.bend_a == l.config.bend_a);
      CHECK(s.bend_b == l.config.bend_b);
      CHECK(s.closure == l.config.closure);
    }
  }
}

TEST_CASE("golden poses: STEM static holding torques (Geometry.md section 10)") {
  // 450 lbf (2001.7 N) straight down at M3, no spring; the geometry is in m,
  // so the torques come out in N m (per axis, counter-clockwise positive).
  // Expected: tau = J^T F from an independent solver (a separate forward
  // kinematics, differentiated numerically) at the exact edge positions.
  // Geometry.md quotes them "for scale" as M1 +166 to +657 and M2 -80 to -819
  // N m, up to 5 N m from these; its worst poses and signs agree.
  struct Expected {
    const char *pose;
    double a, b;
  };
  const Expected expected[] = {{"home", 428.0, -529.3},
                               {"full_down", 298.1, -388.0},
                               {"full_up", 165.2, -127.0},
                               {"max_forward", 661.9, -83.8},
                               {"max_rearward", 225.3, -822.6}};
  const auto l = stem_seat();
  const Five five(l.config);
  const V hold{0.0, 2001.7}; // the force the seat must push up with
  for (const auto &e : expected) {
    CAPTURE(e.pose);
    const auto it = std::find_if(l.poses.begin(), l.poses.end(),
                                 [&](const GoldenPose &p) { return p.name == e.pose; });
    REQUIRE(it != l.poses.end());
    const auto pose = five.inverse(it->tool);
    REQUIRE(pose);
    const auto tau = five.joint_torques(pose->q, hold);
    REQUIRE(tau);
    CHECK(near(tau->x(), e.a, 0.1));
    CHECK(near(tau->y(), e.b, 0.1));
    // within Geometry.md's ranges, give or take its rounding
    CHECK(tau->x() >= 166 - 2);
    CHECK(tau->x() <= 657 + 5);
    CHECK(tau->y() <= -80);
    CHECK(tau->y() >= -819 - 5);
  }
}

TEST_CASE("golden poses: STEM vertical reach at x = 66 mm (Geometry.md section 8)") {
  // y_plate 276.5 to 727.6 mm, so M3 y 125.0 to 576.1 mm (y_plate = y + 151.5).
  // The top is the linkage's reach. The bottom is not: there the physical
  // pins at J1 / J2 would pass through the other crank (Geometry.md section
  // 6), a limit of the STEM machine's workspace on top of its branch, which
  // carries on below it.
  const auto l = stem_seat();
  const Five five(l.config);
  auto edge = [&](double inside, double outside) {
    for (int i = 0; i < 60; i++) {
      const double mid = 0.5 * (inside + outside);
      (five.inverse(V(0.066, mid)) ? inside : outside) = mid;
    }
    return inside;
  };
  const double top = edge(0.2085, 1.0);
  CHECK(near(top, 0.5761, 2e-4));
  // the reach boundary itself: whatever inverse accepts, forward reproduces
  // (to the conditioning of a straight knee, about sqrt(epsilon) of the size)
  const auto pose = five.inverse(V(0.066, top));
  REQUIRE(pose);
  const auto again = five.forward(pose->q);
  REQUIRE(again);
  CHECK(near(again->tool, V(0.066, top), 1e-6));
  // the pin invariant, cross(J2 - M1, J1 - M1) > 0 and cross(J1 - M2, J2 - M2) < 0
  // (J2 is knee A, J1 knee B), flips between 125.5 and 124.5 mm
  auto pins_crossed = [&](double y) {
    const auto p = five.inverse(V(0.066, y));
    REQUIRE(p);
    const V m1 = l.config.pivot_a, m2 = l.config.pivot_b;
    return (p->knee_a - m1).cross(p->knee_b - m1) > 0 && (p->knee_b - m2).cross(p->knee_a - m2) < 0;
  };
  CHECK(pins_crossed(0.1255));
  CHECK_FALSE(pins_crossed(0.1245));
}

TEST_CASE("golden poses: the console's presets are these geometries") {
  // the web console starts from them, so its users see the golden machines
  const auto presets = espp::linkage_console::presets();
  const auto linkages = golden();
  for (size_t i = 0; i < linkages.size(); i++) {
    CAPTURE(linkages[i].name);
    REQUIRE(i < presets.size());
    const auto &a = presets[i].config;
    const auto &b = linkages[i].config;
    CHECK(a.pivot_a == b.pivot_a);
    CHECK(a.pivot_b == b.pivot_b);
    CHECK(a.proximal_a == b.proximal_a);
    CHECK(a.distal_a == b.distal_a);
    CHECK(a.proximal_b == b.proximal_b);
    CHECK(a.distal_b == b.distal_b);
    CHECK(a.tool == b.tool);
    CHECK(a.bend_a == b.bend_a);
    CHECK(a.bend_b == b.bend_b);
    CHECK(a.closure == b.closure);
    CHECK(near(presets[i].q.x(), linkages[i].poses[0].q.x(), 1e-12));
    CHECK(near(presets[i].q.y(), linkages[i].poses[0].q.y(), 1e-12));
  }
  const auto four = espp::linkage_console::four_presets()[0];
  const auto corner = golden_four_bar::corner();
  const auto &a = four.config;
  const auto &b = corner.config;
  CHECK(a.pivot_a == b.pivot_a);
  CHECK(a.pivot_b == b.pivot_b);
  CHECK(a.crank == b.crank);
  CHECK(a.coupler == b.coupler);
  CHECK(a.rocker == b.rocker);
  CHECK(a.closure == b.closure);
  CHECK(a.tool_link == b.tool_link);
  CHECK(near(a.tool, b.tool, 1e-12));
  CHECK(near(a.parallel_offset, b.parallel_offset, 1e-12));
  REQUIRE(a.travel);
  CHECK(a.travel->min == b.travel->min);
  CHECK(a.travel->max == b.travel->max);
  CHECK(near(four.q, corner.poses[0].q, 1e-12));
}

TEST_CASE("golden poses: the committed file is up to date") {
  std::ifstream in(kGoldenFile);
  REQUIRE_MESSAGE(in.good(), "no ", kGoldenFile,
                  " in the working directory (ctest runs the test from its source directory)");
  std::stringstream text;
  text << in.rdbuf();
  CHECK_MESSAGE(text.str() == golden_json(), kGoldenFile,
                " is stale: regenerate it (\"generate the golden poses file\")");
}

TEST_CASE("generate the golden poses file" * doctest::skip()) {
  std::ofstream out(kGoldenFile);
  REQUIRE(out.good());
  out << golden_json();
}

// --- properties --------------------------------------------------------------

TEST_CASE("forward(inverse(p)) == p and inverse(forward(q)) == q on every branch") {
  for (const auto &l : golden()) {
    CAPTURE(l.name);
    const Five any(l.config);
    int checked = 0;
    for (double x = -0.6; x <= 0.6; x += 0.025) {
      for (double y = -0.6; y <= 0.8; y += 0.025) {
        const V target{x, y};
        for (const auto &s : any.inverse_all(target)) {
          // the same geometry built in this solution's branch
          const Five five(with_branch(l.config, s.bend_a, s.bend_b, s.closure));
          const auto ik = five.inverse(target);
          REQUIRE(ik);
          const auto fk = five.forward(ik->q);
          REQUIRE(fk);
          CHECK(near(fk->tool, target, 1e-9));
          CHECK(near(fk->joint, ik->joint, 1e-9));
          const auto again = five.inverse(fk->tool);
          REQUIRE(again);
          CHECK(near_angle(again->q.x(), ik->q.x(), 1e-7));
          CHECK(near_angle(again->q.y(), ik->q.y(), 1e-7));
          checked++;
        }
      }
    }
    CHECK(checked > 500);
  }
}

TEST_CASE("forward() only returns poses of the configured branch") {
  // the pear_linkage bug: its FK skipped a check its IK made, so an
  // inward-folded measured pose read as valid
  const auto l = stem_seat();
  const Five five(l.config);
  Random rnd;
  for (int i = 0; i < 20000; i++) {
    const V q{rnd(-kPi, kPi), rnd(-kPi, kPi)};
    const auto pose = five.forward(q);
    if (!pose)
      continue;
    bool found = false;
    for (const auto &s : five.inverse_all(pose->tool)) {
      if (s.configured && near_angle(s.pose.q.x(), q.x(), 1e-6) &&
          near_angle(s.pose.q.y(), q.y(), 1e-6))
        found = true;
    }
    CAPTURE(q.x());
    CAPTURE(q.y());
    CHECK(found);
  }
}

TEST_CASE("a pose in another branch is refused by forward() and inverse()") {
  const auto l = base_middle();
  const Five five(l.config);
  const V axle = l.poses[0].tool;
  int other = 0;
  for (const auto &s : five.inverse_all(axle)) {
    if (s.configured)
      continue;
    other++;
    // forward from the other branch's angles: nothing, or a different tool position
    const auto fk = five.forward(s.pose.q);
    CHECK((!fk || !near(fk->tool, axle, 1e-6)));
  }
  CHECK(other == 3);
}

TEST_CASE("the Jacobian matches central differences") {
  for (const auto &l : golden()) {
    CAPTURE(l.name);
    const Five five(l.config);
    Random rnd;
    int checked = 0;
    for (int i = 0; i < 4000 && checked < 300; i++) {
      const V q{rnd(-kPi, kPi), rnd(-kPi, kPi)};
      const auto s = five.singularity(q);
      if (!s || s->is_singular(0.1))
        continue;
      const auto j = five.jacobian(q);
      REQUIRE(j);
      const double h = 1e-6;
      for (int k = 0; k < 2; k++) {
        V dq{0, 0};
        dq[k] = h;
        const auto plus = five.forward(q + dq);
        const auto minus = five.forward(q - dq);
        REQUIRE(plus);
        REQUIRE(minus);
        const V numeric = (plus->tool - minus->tool) / (2 * h);
        CHECK(near(numeric.x(), (*j)(0, k), 1e-5));
        CHECK(near(numeric.y(), (*j)(1, k), 1e-5));
      }
      checked++;
    }
    CHECK(checked >= 300);
  }
}

TEST_CASE("joint torques do the same work as the tool force (virtual work)") {
  const Five five(stem_seat().config);
  Random rnd;
  int checked = 0;
  for (int i = 0; i < 4000 && checked < 200; i++) {
    const V q{rnd(-kPi, kPi), rnd(-kPi, kPi)};
    const auto s = five.singularity(q);
    if (!s || s->is_singular(0.1))
      continue;
    const V force{rnd(-100, 100), rnd(-100, 100)};
    const V rate{rnd(-1, 1), rnd(-1, 1)};
    const auto tau = five.joint_torques(q, force);
    const auto j = five.jacobian(q);
    REQUIRE(tau);
    REQUIRE(j);
    const V tool_rate = (*j) * rate;
    CHECK(near(tau->dot(rate), force.dot(tool_rate), 1e-9));
    checked++;
  }
  CHECK(checked >= 200);
}

TEST_CASE("inverse kinematics is continuous across +-pi") {
  // STEM: theta2 passes +-180 deg between home and max rearward
  const Five five(stem_seat().config);
  const V from{0.066, 0.2085}, to{-0.034, 0.2085};
  auto previous = five.inverse(from);
  REQUIRE(previous);
  bool crossed = false;
  for (int i = 1; i <= 400; i++) {
    const V p = from + (to - from) * (i / 400.0);
    const auto pose = five.inverse(p);
    REQUIRE(pose);
    // a small step in the tool is a small step in both angles (modulo 2 pi)
    CHECK(std::abs(espp::angle_difference(previous->q.x(), pose->q.x())) < deg(1));
    CHECK(std::abs(espp::angle_difference(previous->q.y(), pose->q.y())) < deg(1));
    if (std::abs(pose->q.y() - previous->q.y()) > kPi)
      crossed = true;
    previous = pose;
  }
  CHECK(crossed);
}

TEST_CASE("a mirrored linkage moves as the mirror image") {
  for (const auto &l : golden()) {
    CAPTURE(l.name);
    const Five five(l.config);
    const Five mirror(mirrored(l.config));
    REQUIRE(mirror.is_valid());
    for (const auto &p : l.poses) {
      const auto pose = five.forward(p.q);
      const auto image = mirror.forward(V(kPi - p.q.x(), kPi - p.q.y()));
      REQUIRE(pose);
      REQUIRE(image);
      CHECK(near(image->tool, V{-pose->tool.x(), pose->tool.y()}, 1e-12));
      const auto back = mirror.inverse(V{-p.tool.x(), p.tool.y()});
      REQUIRE(back);
      CHECK(near_angle(back->q.x(), kPi - p.q.x(), l.angle_tolerance));
    }
  }
}

TEST_CASE("random geometries round-trip in their own branch") {
  Random rnd;
  int checked = 0;
  for (int g = 0; g < 200; g++) {
    Five::Config c{.pivot_a = V(rnd(-0.2, 0.0), rnd(-0.05, 0.05)),
                   .pivot_b = V(rnd(0.05, 0.3), rnd(-0.05, 0.05)),
                   .proximal_a = rnd(0.05, 0.4),
                   .distal_a = rnd(0.05, 0.4),
                   .proximal_b = rnd(0.05, 0.4),
                   .distal_b = rnd(0.05, 0.4),
                   .tool = V(rnd(-0.1, 0.2), rnd(-0.1, 0.1)),
                   .bend_a = rnd(0, 1) < 0.5 ? Bend::Ccw : Bend::Cw,
                   .bend_b = rnd(0, 1) < 0.5 ? Bend::Ccw : Bend::Cw,
                   .closure = rnd(0, 1) < 0.5 ? Side::Left : Side::Right};
    const Five five(c);
    if (!five.is_valid())
      continue;
    for (int i = 0; i < 50; i++) {
      const V q{rnd(-kPi, kPi), rnd(-kPi, kPi)};
      const auto pose = five.forward(q);
      if (!pose)
        continue;
      const auto s = five.singularity(q);
      REQUIRE(s);
      if (s->is_singular(1e-3))
        continue;
      const auto back = five.inverse(pose->tool);
      REQUIRE(back);
      CHECK(near_angle(back->q.x(), q.x(), 1e-7));
      CHECK(near_angle(back->q.y(), q.y(), 1e-7));
      CHECK(near(back->joint, pose->joint, 1e-9));
      checked++;
    }
  }
  CHECK(checked > 1000);
}

TEST_CASE("input that is not finite, or a bad config, gives nothing (never NaN)") {
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  const Five five(stem_seat().config);
  CHECK_FALSE(five.forward(V(nan, 0)));
  CHECK_FALSE(five.forward(V(0, inf)));
  CHECK_FALSE(five.inverse(V(nan, 0.2)));
  CHECK(five.inverse_all(V(0.1, inf)).empty());
  CHECK_FALSE(five.jacobian(V(nan, nan)));
  CHECK_FALSE(five.joint_torques(stem_seat().poses[0].q, V(nan, 0)));
  using Change = Five::Config (*)(Five::Config);
  const Change changes[] = {
      [](Five::Config c) {
        c.proximal_a = 0;
        return c;
      },
      [](Five::Config c) {
        c.distal_b = -1;
        return c;
      },
      [](Five::Config c) {
        c.pivot_b = c.pivot_a;
        return c;
      },
      [](Five::Config c) {
        c.pivot_b = V{10, 0};
        return c;
      }, // the arms cannot meet
      [](Five::Config c) {
        c.tool = V{std::numeric_limits<double>::quiet_NaN(), 0};
        return c;
      },
      [](Five::Config c) {
        c.knee_a = AngleRange<double>{1, 0};
        return c;
      },
  };
  for (const Change bad : changes) {
    const Five b(bad(stem_seat().config));
    CHECK_FALSE(b.is_valid());
    CHECK_FALSE(b.forward(V(0.2, 2.9)));
    CHECK_FALSE(b.inverse(V(0.066, 0.2085)));
    CHECK(b.inverse_all(V(0.066, 0.2085)).empty());
  }
}

TEST_CASE("knee ranges: inverse() refuses a pose outside them, forward() reports it") {
  auto c = stem_seat().config;
  const Five free(c);
  const auto home = free.inverse(V(0.066, 0.2085));
  REQUIRE(home);
  // a knee A range that ends just short of home's knee angle
  c.knee_a = AngleRange<double>{home->knee_angle_a - 1.0, home->knee_angle_a - 0.01};
  const Five limited(c);
  CHECK_FALSE(limited.inverse(V(0.066, 0.2085)));
  const auto measured = limited.forward(home->q);
  REQUIRE(measured);
  CHECK_FALSE(limited.within_knee_ranges(*measured));
  c.knee_a = AngleRange<double>{home->knee_angle_a - 1.0, home->knee_angle_a + 1.0};
  CHECK(Five(c).inverse(V(0.066, 0.2085)));
}

TEST_CASE("a query at a pose is the query at its joint angles") {
  for (const auto &l : golden()) {
    const Five five(l.config);
    for (const auto &g : l.poses) {
      CAPTURE(l.name + " " + g.name);
      const auto pose = five.forward(g.q);
      REQUIRE(pose);
      const V force(120, -340);
      const auto jq = five.jacobian(g.q), jp = five.jacobian(*pose);
      REQUIRE(jq);
      REQUIRE(jp);
      CHECK(*jp == *jq);
      CHECK(*five.inverse_jacobian(*pose) == *five.inverse_jacobian(g.q));
      CHECK(*five.joint_torques(*pose, force) == *five.joint_torques(g.q, force));
      CHECK(five.singularity(*pose).condition == five.singularity(g.q)->condition);
    }
  }
}

TEST_CASE("the inverse Jacobian undoes the Jacobian") {
  Random random;
  int checked = 0;
  for (int i = 0; i < 4000; i++) {
    CAPTURE(i);
    Five::Config c{.pivot_a = V(random(-1, 1), random(-1, 1)),
                   .pivot_b = V(random(-1, 1), random(-1, 1)),
                   .proximal_a = random(0.2, 1),
                   .distal_a = random(0.2, 1),
                   .proximal_b = random(0.2, 1),
                   .distal_b = random(0.2, 1),
                   .tool = V(random(-0.5, 0.5), random(-0.5, 0.5))};
    c = with_branch(c, random(0, 1) < 0.5 ? Bend::Ccw : Bend::Cw,
                    random(0, 1) < 0.5 ? Bend::Ccw : Bend::Cw,
                    random(0, 1) < 0.5 ? Side::Left : Side::Right);
    const Five five(c);
    const auto pose = five.forward(V(random(-kPi, kPi), random(-kPi, kPi)));
    if (!pose || five.singularity(*pose).is_singular(0.05))
      continue;
    const auto j = five.jacobian(*pose), k = five.inverse_jacobian(*pose);
    REQUIRE(j);
    REQUIRE(k);
    CHECK((*k * *j).is_near(espp::Matrix2f64::identity(), 1e-9));
    checked++;
  }
  CHECK(checked > 200);
  // where the distal links line up the Jacobian is unbounded, but the joints
  // still follow the tool: both cranks up, the distal links in one line
  // between their knees. A tool moving straight across takes both cranks with it.
  const Five wide(Five::Config{.pivot_a = V(0, 0),
                               .pivot_b = V(0.3, 0),
                               .proximal_a = 0.1,
                               .distal_a = 0.15,
                               .proximal_b = 0.1,
                               .distal_b = 0.15,
                               .bend_a = Bend::Cw,
                               .bend_b = Bend::Ccw});
  const V up{kPi / 2, kPi / 2};
  CHECK_FALSE(wide.jacobian(up));
  const auto k = wide.inverse_jacobian(up);
  REQUIRE(k);
  CHECK(near(*k * V(0.01, 0), V(-0.1, -0.1), 1e-9)); // 10 mm/s on a 100 mm crank
  // and none where an arm is straight
  const Five::Config s{.pivot_a = V(0, 0),
                       .pivot_b = V(0.2, 0),
                       .proximal_a = 0.15,
                       .distal_a = 0.25,
                       .proximal_b = 0.25,
                       .distal_b = 0.35};
  const auto stretched = Five(s).inverse(V(0, -0.4));
  REQUIRE(stretched);
  CHECK_FALSE(Five(s).inverse_jacobian(*stretched));
}

TEST_CASE("float: near the reach, inverse() keeps the configured bend") {
  // within the straight tolerance either bend matches; the configured one
  // must come back, or the crank steps as the tool nears the reach
  for (const Bend bend : {Bend::Ccw, Bend::Cw}) {
    CAPTURE(json_bend(bend));
    const FiveBar<float> five({.pivot_a = F(0, 0),
                               .pivot_b = F(0.2f, 0),
                               .proximal_a = 0.15f,
                               .distal_a = 0.25f,
                               .proximal_b = 0.25f,
                               .distal_b = 0.35f,
                               .bend_a = bend});
    int solved = 0, other_bend = 0;
    for (int i = 0; i <= 2000; i++) {
      const auto pose = five.inverse(F(0, -0.4f + 1e-6f * static_cast<float>(i) / 2000));
      if (!pose)
        continue;
      solved++;
      if (std::abs(pose->knee_angle_a) > 1e-5f && (pose->knee_angle_a > 0) != (bend == Bend::Ccw))
        other_bend++;
    }
    CHECK(solved > 1000);
    CHECK(other_bend == 0);
  }
}

TEST_CASE("float: a pose on a knee stop is inside it, forward and inverse") {
  Random random;
  const auto base = to_float(stem_seat().config);
  const FiveBar<float> free(base);
  int checked = 0;
  for (int i = 0; i < 5000; i++) {
    const F tool(static_cast<float>(random(0.05, 0.15)), static_cast<float>(random(0.2, 0.35)));
    const auto pose = free.inverse(tool);
    if (!pose)
      continue;
    CAPTURE(i);
    auto c = base;
    c.knee_a = AngleRange<float>{pose->knee_angle_a, pose->knee_angle_a + 0.5f};
    c.knee_b = AngleRange<float>{pose->knee_angle_b - 0.5f, pose->knee_angle_b};
    const FiveBar<float> stopped(c);
    CHECK(stopped.inverse(tool));
    const auto measured = stopped.forward(pose->q);
    REQUIRE(measured);
    CHECK(stopped.within_knee_ranges(*measured));
    checked++;
  }
  CHECK(checked > 1000);
}

TEST_CASE("knee ranges: a margin allows for a measured pose's settling error") {
  auto c = stem_seat().config;
  const auto home = Five(c).inverse(V(0.066, 0.2085));
  REQUIRE(home);
  c.knee_a = AngleRange<double>{home->knee_angle_a + deg(1), home->knee_angle_a + deg(60)};
  const Five five(c);
  CHECK_FALSE(five.within_knee_ranges(*home));
  CHECK(five.within_knee_ranges(*home, deg(1.5)));
  CHECK_FALSE(five.within_knee_ranges(*home, deg(0.5)));
}

TEST_CASE("arms that can never meet are not a valid linkage") {
  // arm A's joint is at least 0.9 from its pivot, arm B's at most 0.2 from
  // its own, 0.1 away
  Five::Config c{.pivot_a = V(0, 0),
                 .pivot_b = V(0.1, 0),
                 .proximal_a = 1,
                 .distal_a = 0.1,
                 .proximal_b = 0.1,
                 .distal_b = 0.1};
  CHECK_FALSE(Five(c).is_valid());
  std::swap(c.proximal_a, c.proximal_b);
  std::swap(c.distal_a, c.distal_b);
  CHECK_FALSE(Five(c).is_valid());
  c.distal_a = 0.75; // now arm A reaches out to 0.85
  CHECK(Five(c).is_valid());
}

TEST_CASE("AngleRange works across +-pi and modulo 2 pi") {
  const AngleRange<double> r{deg(170), deg(190)};
  CHECK(r.contains(deg(180)));
  CHECK(r.contains(deg(-175)));
  CHECK(r.contains(deg(185) + 4 * kPi));
  CHECK_FALSE(r.contains(deg(0)));
  CHECK(AngleRange<double>{}.contains(1.0));
  CHECK(AngleRange<double>{-10, 10}.contains(123.0));
  CHECK_FALSE(AngleRange<double>{}.contains(std::numeric_limits<double>::quiet_NaN()));
  // a margin widens it, or narrows it when negative
  CHECK_FALSE(r.contains(deg(169)));
  CHECK(r.contains(deg(169), deg(2)));
  CHECK(r.contains(deg(-169), deg(2)));
  CHECK_FALSE(r.contains(deg(171), deg(-2)));
  CHECK_FALSE(r.contains(deg(180), deg(-11)));
  CHECK_FALSE(r.contains(deg(180), std::numeric_limits<double>::quiet_NaN()));
}

TEST_CASE("float: a limit is inside its own range, turns and a motor's gearing later") {
  Random random;
  constexpr float pi = std::numbers::pi_v<float>;
  for (int i = 0; i < 5000; i++) {
    CAPTURE(i);
    const float lo = static_cast<float>(random(-3, 3));
    const AngleRange<float> r{lo, lo + static_cast<float>(random(0, 3))};
    CHECK(r.contains(r.min - 2 * pi));
    CHECK(r.contains(r.max + 2 * pi));
    const float center = static_cast<float>(random(-3, 3));
    const JointMap<float> m{.offset = static_cast<float>(random(-3, 3)),
                            .gear = 36,
                            .invert = random(0, 1) < 0.5,
                            .wrap_center = center,
                            .min = center - static_cast<float>(random(0, 2)),
                            .max = center + static_cast<float>(random(0, 2))};
    CHECK(m.contains(m.to_link(m.to_motor(m.min))));
    CHECK(m.contains(m.to_link(m.to_motor(m.max))));
    CHECK_FALSE(m.contains(m.max + 1e-3f));
  }
}

TEST_CASE("singularities") {
  const auto l = base_middle();
  const Five five(l.config);
  const auto cad = five.singularity(l.poses[0].q);
  REQUIRE(cad);
  CHECK_FALSE(cad->is_singular(0.1));
  CHECK(cad->condition >= 1.0);
  CHECK(std::isfinite(cad->condition));
  // arm B straight: the axle at full reach of the rear arm, straight below its pivot
  const double reach = l.config.proximal_b + l.config.distal_b;
  const auto straight = five.inverse(V(0.065, 0.2607 - reach));
  if (straight) {
    const auto s = five.singularity(straight->q);
    REQUIRE(s);
    CHECK(s->serial_b < 1e-3);
    CHECK(s->condition > 1e3);
  }
  // the distal links in line (the parallel singularity): both cranks straight
  // up, their knees 0.3 apart, the two 0.15 distal links just meeting between
  const Five wide(Five::Config{.pivot_a = V(0, 0),
                               .pivot_b = V(0.3, 0),
                               .proximal_a = 0.1,
                               .distal_a = 0.15,
                               .proximal_b = 0.1,
                               .distal_b = 0.15,
                               .bend_a = Bend::Cw,
                               .bend_b = Bend::Ccw});
  const V up{kPi / 2, kPi / 2};
  const auto pose = wide.forward(up);
  REQUIRE(pose);
  CHECK(near(pose->joint, V{0.15, 0.1}, 1e-12));
  const auto s = wide.singularity(up);
  REQUIRE(s);
  CHECK(s->parallel < 1e-6);
  CHECK_FALSE(wide.jacobian(up));
}

// --- JointMap ----------------------------------------------------------------

TEST_CASE("JointMap: motor and link angles round-trip, with gear and inversion") {
  const JointMap<double> m{.offset = deg(30),
                           .gear = 36,
                           .invert = true,
                           .wrap_center = deg(30),
                           .min = deg(-60),
                           .max = deg(120)};
  REQUIRE(m.is_valid());
  for (const double link : {deg(-50), deg(0), deg(30), deg(100)}) {
    const double motor = m.to_motor(link);
    CHECK(near(m.to_link(motor), link, 1e-12));
  }
  CHECK(near(m.to_motor(deg(40)), -36 * deg(10), 1e-12));
  CHECK(m.contains(deg(100)));
  CHECK_FALSE(m.contains(deg(130)));
  CHECK(m.contains(deg(100) + 2 * kPi)); // the same direction a turn later
}

TEST_CASE("JointMap: travel across +-180 deg unwraps about mid-travel") {
  // the pear_linkage / base_linkage bug: angles wrapped at +-180 about the
  // motor zero, so a joint whose travel crosses 180 deg read a turn away
  const JointMap<double> m{
      .offset = deg(180), .wrap_center = deg(180), .min = deg(100), .max = deg(260)};
  REQUIRE(m.is_valid());
  CHECK(near(m.to_motor(deg(-170)), deg(10), 1e-12)); // 190 deg, not -350
  CHECK(near(m.to_motor(deg(170)), deg(-10), 1e-12));
  CHECK(m.contains(deg(-150)));
  CHECK_FALSE(m.contains(deg(0)));
  CHECK(near(m.unwrap(deg(-100)), deg(260), 1e-12));
}

TEST_CASE("JointMap: speeds and torques, conserving power") {
  const JointMap<double> m{.offset = deg(30), .gear = 36, .invert = true, .wrap_center = deg(30)};
  // a speed is the angle's rate
  const double dt = 1e-3, link_speed = 0.4;
  CHECK(near((m.to_motor(deg(40) + link_speed * dt) - m.to_motor(deg(40))) / dt,
             m.to_motor_velocity(link_speed), 1e-9));
  CHECK(near(m.to_motor_velocity(link_speed), -14.4, 1e-12));
  CHECK(near(m.to_link_velocity(m.to_motor_velocity(link_speed)), link_speed, 1e-12));
  // 72 N m on the link takes 2 N m from the motor, the other way round
  CHECK(near(m.to_motor_torque(72), -2, 1e-12));
  CHECK(near(m.to_link_torque(-2), 72, 1e-12));
  CHECK(near(m.to_motor_torque(72) * m.to_motor_velocity(link_speed), 72 * link_speed, 1e-12));
}

TEST_CASE("JointMap: invalid maps") {
  CHECK_FALSE((JointMap<double>{.gear = 0}).is_valid());
  CHECK_FALSE((JointMap<double>{.wrap_center = 0, .min = 0.5, .max = 1}).is_valid());
  CHECK_FALSE((JointMap<double>{.min = -4, .max = 1}).is_valid());
  CHECK_FALSE(JointMap<double>{}.contains(std::numeric_limits<double>::quiet_NaN()));
}
