#pragma once

// The four-bar golden poses: linkage_host_test.cpp writes them to
// golden_poses.json, four_bar_host_test.cpp checks the solver against them.

#include <cmath>
#include <numbers>
#include <string>
#include <vector>

#include "four_bar.hpp"

namespace golden_four_bar {
using V = espp::Vector2d<double>;
using Four = espp::FourBar<double>;

constexpr double deg(double d) { return d * std::numbers::pi / 180.0; }

struct Pose {
  std::string name;
  double q{0};   ///< rad
  V tool{};      ///< m
  V crank_pin{}; ///< m
  V joint{};     ///< m
};

struct Linkage {
  std::string name;
  std::string source;
  Four::Config config;
  double length_tolerance{0}; ///< m: the source's rounding
  double angle_tolerance{0};  ///< rad
  std::vector<Pose> poses;
};

/// The joints of the lift-drive base's front-left corner in the CAD pose
/// (prototype-fw base_linkage, base_geometry.hpp, December 2026 CAD Rev N; CAD
/// xy view, front = -x): a crank and a swing arm (the rocker) that carries a
/// fork, which a parallel lever keeps upright, with the wheel on the fork.
inline Four::Points corner_points() {
  return {.pivot_a = V(-0.3250, 0.1607),
          .pivot_b = V(-0.2350, 0.1107),
          .crank_pin = V(-0.3547, 0.2457),
          .joint = V(-0.2604, 0.2788),
          .tool_pin = V(-0.3935, 0.1565), // the fork's pin
          .tool = V(-0.4834, 0.1061)};    // the wheel's centre
}

/// That corner. The firmware's slider s is the crank's turn from the CAD pose,
/// + for wheel up, so q = 109.26 deg - s; the poses are its corner::solve().
inline Linkage corner() {
  auto c = Four::Config::from_points(corner_points());
  // to 0.1 um, so the file does not depend on the last digit of a hypot()
  const auto round = [](double v) { return std::round(v * 1e7) / 1e7; };
  c.crank = round(c.crank);
  c.coupler = round(c.coupler);
  c.rocker = round(c.rocker);
  c.tool = V(round(c.tool.x()), round(c.tool.y()));
  c.parallel_offset = V(round(c.parallel_offset.x()), round(c.parallel_offset.y()));
  // between its contacts: s = +49.6 deg, where the corner meets itself, and
  // -154.7 deg, where the drive link meets the swing arm
  c.travel = espp::linkage::AngleRange<double>{1.041, 4.607};
  return {
      .name = "base_corner",
      .source = "prototype-fw base_linkage/main/base_geometry.hpp (corner::solve)",
      .config = c,
      .length_tolerance = 2e-5, // rounded to 0.01 mm
      .angle_tolerance = deg(0.02),
      .poses = {
          {"cad", deg(109.260), V(-0.48340, 0.10610), V(-0.35470, 0.24570), V(-0.26040, 0.27880)},
          {"calibrated", deg(78.730), V(-0.46413, 0.14881), V(-0.30740, 0.24900),
           V(-0.21212, 0.27916)},
          {"top", deg(65.260), V(-0.45307, 0.16418), V(-0.28732, 0.24248), V(-0.19297, 0.27543)},
          {"mid_travel", deg(168.610), V(-0.48568, 0.02328), V(-0.41327, 0.17848),
           V(-0.33891, 0.24526)},
          {"bottom", deg(260.960), V(-0.42736, -0.06901), V(-0.33915, 0.07178),
           V(-0.40018, 0.15092)},
      }};
}
} // namespace golden_four_bar
