#pragma once

// The five-bar golden poses: linkage_host_test.cpp writes them to
// golden_poses.json and checks the solver against them; workspace_host_test.cpp
// builds the STEM seat's workspace on them.

#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>
#include <optional>
#include <string>
#include <vector>

#include "five_bar.hpp"

namespace golden_five_bar {
using V = espp::Vector2d<double>;
using Five = espp::FiveBar<double>;
using espp::linkage::Bend;
using espp::linkage::Side;

constexpr double deg(double d) { return d * std::numbers::pi / 180.0; }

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
inline GoldenLinkage stem_seat() {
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
inline GoldenLinkage base_middle() {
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

/// The STEM seat's operable range (prototype-fw STEM_V3/main/operable_range.hpp,
/// Rev E, 7 December 2026), without its tilt limits: where a bench study and a
/// collision sweep of the chair's CAD let the firmware send it.
namespace stem_range {
/// What the joints read when the encoders of the calibrated zero read 0
/// (ik_5bar.hpp, kFullDownReference).
inline constexpr double kZeroA = -11.27, kZeroB = 169.18; // deg

/// The clearance region (kRegion): where the tool may be, mm.
inline constexpr std::array<std::array<double, 2>, 36> kRegion{{
    {-40.4, 368.2}, {-41.0, 424.3}, {-39.0, 427.8}, {-37.0, 460.7}, {-28.9, 494.9}, {-14.7, 525.5},
    {0.4, 544.5},   {24.9, 560.8},  {51.3, 569.0},  {86.5, 571.0},  {99.2, 568.7},  {102.6, 561.6},
    {107.5, 558.0}, {153.4, 546.7}, {191.1, 533.1}, {221.3, 518.7}, {244.4, 506.0}, {248.5, 501.6},
    {270.8, 459.1}, {287.0, 406.7}, {289.0, 379.8}, {291.0, 376.3}, {289.0, 321.5}, {281.3, 289.2},
    {247.6, 285.0}, {209.2, 272.8}, {179.1, 258.8}, {140.4, 232.6}, {108.6, 244.9}, {88.0, 249.0},
    {52.0, 249.0},  {39.6, 247.0},  {5.5, 235.0},   {-19.9, 245.2}, {-24.9, 253.1}, {-35.0, 307.5},
}};

/// The bench study's bounds, as the firmware checks them (base_contains()): encoder
/// angles a = enc101, b = enc103, deg.
inline bool joints_allowed(double a, double b) {
  return a >= 6.0 && a <= 90.0 && b >= std::max(-47.0, 0.6 * a - 96.0) &&
         b <= std::min({12.0, 1.9 * a - 34.0, 70.0 - 1.25 * a});
}
/// The same bounds as the corners of the outline they enclose, joint angles, rad.
inline std::vector<V> joint_outline() {
  const auto corner = [](double a, double b) { return V(deg(a + kZeroA), deg(b + kZeroB)); };
  // where two of the lines meet
  const double low = (96.0 - 47.0) / 0.6, right = (96.0 + 70.0) / (0.6 + 1.25);
  return {corner(6, -47),
          corner(low, -47),
          corner(right, 0.6 * right - 96),
          corner((70.0 - 12.0) / 1.25, 12),
          corner((34.0 + 12.0) / 1.9, 12),
          corner(6, 1.9 * 6 - 34)};
}
/// The clearance region's corners, m.
inline std::vector<V> tool_outline() {
  std::vector<V> out(kRegion.size());
  std::transform(kRegion.begin(), kRegion.end(), out.begin(),
                 [](const auto &p) { return V(p[0] / 1000, p[1] / 1000); });
  return out;
}
} // namespace stem_range
} // namespace golden_five_bar
