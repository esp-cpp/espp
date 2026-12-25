#pragma once

// The linkage console's C++ side: what the linkage_console web app shows,
// computed by the solvers the firmware runs, as JSON strings the page renders.
// Built into WebAssembly by build_wasm.sh (linkage_console_wasm.cpp),
// host-tested by test/linkage_console_host_test.cpp. This is the five-bars'
// (espp::FiveBar) and the presets; the four-bars' is four_bar_console.hpp, and
// workspace_console.hpp has the limits a machine puts on either.
//
//   check_json(config)           -> whether a geometry is usable, and why not
//   forward_json(five, q, force) -> the pose at two joint angles, or why there
//                                   is none, with its Jacobian, singularity
//                                   measures and the joint torques for a force
//   inverse_json(five, p, force) -> every assembly reaching a tool position,
//                                   labelled, the configured one picked and
//                                   analysed as forward_json's
//   reach_json(five, ...)        -> a grid over the plane: where the configured
//                                   assembly reaches (and how well-conditioned
//                                   it is there), where only another does
//   presets_json()               -> geometries to start from (real machines)
//
// Lengths in m, angles in rad, forces in N, torques in N m (the page shows mm
// and degrees). The solvers take FiveBar<double> (as on a PC or in a
// simulation) or FiveBar<float> (as on a microcontroller): the page lets you
// pick, since the two differ near the reach and near singularities. A geometry
// is written in the espp.linkage/1 fields (see the component's README):
// pivot_a, pivot_b, proximal_a, distal_a, proximal_b, distal_b, tool, bend_a,
// bend_b, closure, knee_a, knee_b, and the workspace.

#include <algorithm>
#include <array>
#include <cmath>
#include <concepts>
#include <limits>
#include <numbers>
#include <string>
#include <utility>
#include <vector>

#include "console_json.hpp"
#include "five_bar.hpp"
#include "four_bar_console.hpp"
#include "workspace_console.hpp"

namespace espp::linkage_console {

using Five = FiveBar<double>;

namespace detail {
// (by reference: CI's cppcheck asks for an enum parameter to be one)
inline const char *bend_name(const linkage::Bend &b) {
  return b == linkage::Bend::Ccw ? "ccw" : "cw";
}
/// The espp.linkage/1 geometry fields of a config, into an open object.
inline void geometry_fields(Json &j, const Five::Config &c) {
  j.field("pivot_a", c.pivot_a).field("pivot_b", c.pivot_b);
  j.field("proximal_a", c.proximal_a).field("distal_a", c.distal_a);
  j.field("proximal_b", c.proximal_b).field("distal_b", c.distal_b);
  j.field("tool", c.tool);
  j.field("bend_a", bend_name(c.bend_a)).field("bend_b", bend_name(c.bend_b));
  j.field("closure", side_name(c.closure));
  if (c.knee_a)
    j.field("knee_a", V(c.knee_a->min, c.knee_a->max));
  if (c.knee_b)
    j.field("knee_b", V(c.knee_b->min, c.knee_b->max));
}

/// Every point of a pose, into an open object.
template <std::floating_point T>
void pose_fields(Json &j, const FiveBar<T> &five, const typename FiveBar<T>::Pose &p) {
  // (the page asks about the pose by its joint angles: exactly, or one on a limit is off it)
  j.key("q").exact(V(p.q.x(), p.q.y())).field("knee_a", p.knee_a).field("knee_b", p.knee_b);
  j.field("joint", p.joint).field("tool", p.tool);
  j.field("knee_angle_a", p.knee_angle_a).field("knee_angle_b", p.knee_angle_b);
  j.field("within_knee_ranges", five.within_knee_ranges(p));
}

/// How a configured pose moves and loads: its Jacobian, singularity measures
/// and the joint torques for a force at the tool (null where there are none).
template <std::floating_point T>
void analysis(Json &j, const FiveBar<T> &five, const typename FiveBar<T>::Pose &pose,
              const Vector2d<T> &force) {
  j.key("analysis").begin_object();
  if (const auto jac = five.jacobian(pose)) {
    j.key("jacobian").begin_array();
    j.begin_array().value((*jac)(0, 0)).value((*jac)(0, 1)).end_array();
    j.begin_array().value((*jac)(1, 0)).value((*jac)(1, 1)).end_array();
    j.end_array();
  } else {
    j.key("jacobian").null();
  }
  const auto s = five.singularity(pose);
  j.key("singularity").begin_object();
  j.field("serial_a", s.serial_a).field("serial_b", s.serial_b);
  j.field("parallel", s.parallel).field("condition", s.condition);
  j.end_object();
  if (const auto tau = five.joint_torques(pose, force))
    j.field("torques", *tau);
  else
    j.key("torques").null();
  j.end_object();
}
} // namespace detail

/// A geometry to start from.
struct Preset {
  const char *name{""};        ///< shown in the page
  const char *description{""}; ///< where it comes from
  Five::Config config;         ///< its geometry and assembly
  V q;                         ///< a pose to show first (joint angles, rad)
  Limits<Five> limits{};       ///< what its parts, stops and drives leave of its reach
};

/// The limits of the STEM seat lift (prototype-fw STEM_V3: Geometry.md section 6 for the
/// pins, main/operable_range.hpp, Rev E, for the others), without its tilt limits.
inline Limits<Five> stem_limits() {
  using linkage::Point;
  using linkage::Side;
  constexpr double deg = std::numbers::pi / 180.0;
  // the bench study's bounds on the encoders' angles, as corners: what the joints read when
  // the encoders read 0
  const auto joints = [](double a, double b) { return V((a - 11.27) * deg, (b + 169.18) * deg); };
  // where the collision sweep of the chair's CAD found the seat clear, mm
  constexpr std::array<std::array<double, 2>, 36> clear{{
      {-40.4, 368.2}, {-41.0, 424.3}, {-39.0, 427.8}, {-37.0, 460.7}, {-28.9, 494.9},
      {-14.7, 525.5}, {0.4, 544.5},   {24.9, 560.8},  {51.3, 569.0},  {86.5, 571.0},
      {99.2, 568.7},  {102.6, 561.6}, {107.5, 558.0}, {153.4, 546.7}, {191.1, 533.1},
      {221.3, 518.7}, {244.4, 506.0}, {248.5, 501.6}, {270.8, 459.1}, {287.0, 406.7},
      {289.0, 379.8}, {291.0, 376.3}, {289.0, 321.5}, {281.3, 289.2}, {247.6, 285.0},
      {209.2, 272.8}, {179.1, 258.8}, {140.4, 232.6}, {108.6, 244.9}, {88.0, 249.0},
      {52.0, 249.0},  {39.6, 247.0},  {5.5, 235.0},   {-19.9, 245.2}, {-24.9, 253.1},
      {-35.0, 307.5},
  }};
  std::vector<V> region(clear.size());
  std::transform(clear.begin(), clear.end(), region.begin(),
                 [](const auto &p) { return V(p[0] / 1000, p[1] / 1000); });
  const double low = (96.0 - 47.0) / 0.6, right = (96.0 + 70.0) / (0.6 + 1.25);
  return {.limits = {{.name = "knee B's pin on crank A",
                      .rule = linkage::PointSide<double>{.start = Point::PivotA,
                                                         .end = Point::KneeA,
                                                         .point = Point::KneeB,
                                                         .side = Side::Left}},
                     {.name = "knee A's pin on crank B",
                      .rule = linkage::PointSide<double>{.start = Point::PivotB,
                                                         .end = Point::KneeB,
                                                         .point = Point::KneeA,
                                                         .side = Side::Right}},
                     {.name = "bench study",
                      .rule =
                          linkage::JointRegion<double>{
                              {joints(6, -47), joints(low, -47), joints(right, 0.6 * right - 96),
                               joints((70.0 - 12.0) / 1.25, 12), joints((34.0 + 12.0) / 1.9, 12),
                               joints(6, 1.9 * 6 - 34)}}},
                     {.name = "clearance region",
                      .rule = linkage::PointRegion<double>{.outline = std::move(region)}}}};
}

/// Limits of each other kind, for the textbook five-bar: a post beside its links, a bench
/// below its tool, singular poses and the torque its motors have.
inline Limits<Five> textbook_limits() {
  using linkage::Body;
  constexpr double deg = std::numbers::pi / 180.0;
  return {
      .limits = {{.name = "too near singular",
                  .rule = linkage::Conditioning<double>{.holding = 0.35, .moving = 0.2}},
                 {.name = "bench",
                  .rule = linkage::PointRegion<double>{.outline = {V(-0.5, -0.6), V(0.7, -0.6),
                                                                   V(0.7, -0.35), V(-0.5, -0.35)},
                                                       .keep_out = true}},
                 {.name = "link A to post",
                  .rule =
                      linkage::Clearance<double>{.a = {.body = Body::DistalA,
                                                       .outline = {V(0, 0), V(0.25, 0)},
                                                       .radius = 0.008},
                                                 .b = {.body = Body::Ground,
                                                       .outline = {V(-0.09, -0.35), V(-0.05, -0.35),
                                                                   V(-0.05, -0.25), V(-0.09, -0.25)}}},
                  .keep = 0.005},
                 {.name = "too heavy to hold",
                  .rule = linkage::HoldingTorque<double>{.force = V(0, 100), .max = V(15, 15)}}},
      .joint_error = V(0.5 * deg, 0.5 * deg)};
}

/// The presets: the machines the component's golden poses come from, and a
/// plain symmetric five-bar, by itself and with limits.
inline std::vector<Preset> presets() {
  using linkage::Bend;
  using linkage::Side;
  constexpr double deg = std::numbers::pi / 180.0;
  const Five::Config symmetric{.pivot_a = V(0.0, 0.0),
                               .pivot_b = V(0.200, 0.0),
                               .proximal_a = 0.150,
                               .distal_a = 0.250,
                               .proximal_b = 0.150,
                               .distal_b = 0.250,
                               .bend_a = Bend::Ccw,
                               .bend_b = Bend::Cw,
                               .closure = Side::Right};
  return {
      {"STEM seat lift",
       "prototype-fw STEM_V3 (Geometry.md): two crossed cranks, the seat 100 mm past the joint "
       "on the purple bar. Its limits are the firmware's, without its tilt limits: the pins the "
       "cranks cannot pass, a bench study of the joints and a collision sweep of the chair's CAD.",
       {.pivot_a = V(0.0, 0.0),
        .pivot_b = V(0.170, 0.0),
        .proximal_a = 0.310,
        .distal_a = 0.170,
        .proximal_b = 0.270,
        .distal_b = 0.270,
        .tool = V(0.100, 0.0),
        .bend_a = Bend::Ccw,
        .bend_b = Bend::Cw,
        .closure = Side::Right},
       V(42.0 * deg, 147.0 * deg),
       stem_limits()},
      {"Lift-drive base middle leg",
       "prototype-fw base_linkage (base_geometry.hpp, CAD Rev N): the wheel axle where the two "
       "links meet",
       {.pivot_a = V(-0.065, 0.2607),
        .pivot_b = V(0.065, 0.2607),
        .proximal_a = 0.16001,
        .distal_a = 0.23503,
        .proximal_b = 0.16001,
        .distal_b = 0.23503,
        .bend_a = Bend::Ccw,
        .bend_b = Bend::Cw,
        .closure = Side::Right},
       V(198.55 * deg, -18.55 * deg)},
      {"Symmetric five-bar",
       "a textbook example: 200 mm between the pivots, 150 mm cranks, 250 mm links, the tool at "
       "the joint, elbows out",
       symmetric, V(-120.0 * deg, -60.0 * deg)},
      {"Symmetric five-bar with limits",
       "the same with a machine around it, made up to show the kinds of limit there are: a post "
       "one link must clear, a bench under the tool, singular poses to stay away from, and motors "
       "that hold 100 N only so far out",
       symmetric, V(-120.0 * deg, -60.0 * deg), textbook_limits()},
  };
}

/// The five-bar and four-bar presets as JSON: [{name, description, linkage:
/// {espp.linkage/1}, q}], q the joint angles (one for a four-bar).
inline std::string presets_json() {
  detail::Json j;
  j.begin_array();
  for (const auto &p : presets()) {
    j.begin_object().field("name", p.name).field("description", p.description);
    j.key("linkage").begin_object();
    j.field("format", "espp.linkage/1").field("name", p.name).field("type", "five_bar");
    detail::geometry_fields(j, p.config);
    if (!p.limits.limits.empty())
      workspace_object<Five>(j.key("workspace"), p.limits);
    j.end_object();
    j.field("q", p.q).end_object();
  }
  for (const auto &p : four_presets()) {
    j.begin_object().field("name", p.name).field("description", p.description);
    j.key("linkage").begin_object();
    j.field("format", "espp.linkage/1").field("name", p.name).field("type", "four_bar");
    detail::geometry_fields(j, p.config);
    j.end_object();
    j.key("q").begin_array().value(p.q).end_array().end_object();
  }
  j.end_array();
  return j.str();
}

/// Why a geometry (a FiveBar<T>::Config) cannot be used, or an empty string
/// when it can.
template <typename Config> std::string invalid_reason(const Config &c) {
  using T = decltype(c.proximal_a);
  const auto positive = [](const T &v) { return std::isfinite(v) && v > 0; };
  const auto finite = [](const Vector2d<T> &v) {
    return std::isfinite(v.x()) && std::isfinite(v.y());
  };
  if (!positive(c.proximal_a) || !positive(c.distal_a) || !positive(c.proximal_b) ||
      !positive(c.distal_b))
    return "every link must be longer than 0";
  if (!finite(c.pivot_a) || !finite(c.pivot_b) || !finite(c.tool))
    return "the pivots and the tool must be numbers";
  if (c.knee_a && !c.knee_a->is_valid())
    return "knee A's range must run from its lowest angle to its highest";
  if (c.knee_b && !c.knee_b->is_valid())
    return "knee B's range must run from its lowest angle to its highest";
  if ((c.knee_a && detail::in_degrees(*c.knee_a)) || (c.knee_b && detail::in_degrees(*c.knee_b)))
    return "a knee's range is wider than a whole turn, or over 8 turns away (a file has it in rad)";
  const T base = c.pivot_a.distance(c.pivot_b);
  if (!(base > 0))
    return "the two pivots must be apart";
  if (base > c.proximal_a + c.distal_a + c.proximal_b + c.distal_b)
    return "the pivots are farther apart than the two arms reach";
  if (std::abs(c.proximal_a - c.distal_a) > base + c.proximal_b + c.distal_b)
    return "arm A's links differ too much for arm B to reach its joint";
  if (std::abs(c.proximal_b - c.distal_b) > base + c.proximal_a + c.distal_a)
    return "arm B's links differ too much for arm A to reach its joint";
  if (!FiveBar<T>(c).is_valid())
    return "the geometry is not usable";
  return "";
}

/// {valid, reason}: whether a geometry is usable, and why not.
inline std::string check_json(const Five::Config &config) {
  const std::string reason = invalid_reason(config);
  detail::Json j;
  j.begin_object().field("valid", reason.empty()).field("reason", reason).end_object();
  return j.str();
}

/**
 * Why the configured assembly has no pose at two joint angles: the distal
 * links cannot meet, or they close only in another assembly, named by how it
 * differs (the one that differs least).
 */
template <std::floating_point T>
std::string no_pose_reason(const FiveBar<T> &five, const Vector2d<T> &q) {
  if (!five.is_valid())
    return invalid_reason(five.config());
  const auto &config = five.config();
  int fewest = 4;
  bool knee_a = false, knee_b = false, joint = false;
  for (const bool flip_a : {false, true}) {
    for (const bool flip_b : {false, true}) {
      for (const bool flip_joint : {false, true}) {
        const int differences = int(flip_a) + int(flip_b) + int(flip_joint);
        if (differences == 0 || differences >= fewest)
          continue;
        auto c = config;
        if (flip_a)
          c.bend_a = c.bend_a == linkage::Bend::Ccw ? linkage::Bend::Cw : linkage::Bend::Ccw;
        if (flip_b)
          c.bend_b = c.bend_b == linkage::Bend::Ccw ? linkage::Bend::Cw : linkage::Bend::Ccw;
        if (flip_joint)
          c.closure = c.closure == linkage::Side::Left ? linkage::Side::Right : linkage::Side::Left;
        if (FiveBar<T>(c).forward(q)) {
          fewest = differences;
          knee_a = flip_a;
          knee_b = flip_b;
          joint = flip_joint;
        }
      }
    }
  }
  if (fewest == 4)
    return "the distal links cannot reach each other at these angles";
  std::string how = knee_a && knee_b ? "both knees bent the other way"
                    : knee_a         ? "knee A bent the other way"
                    : knee_b         ? "knee B bent the other way"
                                     : "";
  if (joint)
    how += how.empty() ? "the joint on the other side" : ", and the joint on the other side";
  return "the links close there only in another assembly (" + how + ")";
}

/**
 * The pose at two joint angles: {ok, pose, analysis} when the configured
 * assembly closes there; {ok: false, reason} when it does not (the distal
 * links cannot meet, or they close only in another assembly).
 */
template <std::floating_point T>
std::string forward_json(const FiveBar<T> &five, const V &q_in, const V &force_in) {
  const auto q = detail::to<T>(q_in);
  const auto force = detail::to<T>(force_in);
  detail::Json j;
  j.begin_object();
  const auto pose = five.forward(q);
  j.field("ok", pose.has_value());
  if (pose) {
    j.key("pose").begin_object();
    detail::pose_fields(j, five, *pose);
    j.end_object();
    detail::analysis(j, five, *pose, force);
  } else {
    j.field("reason", no_pose_reason(five, q));
  }
  j.end_object();
  return j.str();
}

/**
 * Every assembly reaching a tool position: {reachable, chosen, solutions,
 * analysis}. `solutions` lists each with its pose and labels (bend_a, bend_b,
 * closure, configured, within_knee_ranges); `chosen` is the index of the one
 * inverse() returns (configured, inside the knee ranges), or null; analysis
 * is forward_json's for it.
 */
template <std::floating_point T>
std::string inverse_json(const FiveBar<T> &five, const V &tool, const V &force) {
  detail::Json j;
  j.begin_object();
  const auto all = five.inverse_all(detail::to<T>(tool));
  int chosen = -1;
  j.key("solutions").begin_array();
  int i = 0;
  for (const auto &s : all) {
    j.begin_object();
    detail::pose_fields(j, five, s.pose);
    j.field("bend_a", detail::bend_name(s.bend_a)).field("bend_b", detail::bend_name(s.bend_b));
    j.field("closure", detail::side_name(s.closure)).field("configured", s.configured);
    j.end_object();
    if (chosen < 0 && s.configured && s.within_knee_ranges)
      chosen = i;
    i++;
  }
  j.end_array();
  j.field("reachable", chosen >= 0);
  if (chosen >= 0) {
    j.field("chosen", chosen);
    detail::analysis(j, five, all.solutions[static_cast<size_t>(chosen)].pose,
                     detail::to<T>(force));
  } else {
    j.key("chosen").null();
  }
  j.end_object();
  return j.str();
}

/**
 * The reach on a grid of cell centres, row by row from `min` (x
 * fastest): {nx, ny, min, max, cells}, each cell the Jacobian's condition
 * number where the configured assembly reaches it inside the knee ranges, -1
 * where it reaches it outside them, 0 where only another assembly does, and
 * null where none does.
 */
template <std::floating_point T>
std::string reach_json(const FiveBar<T> &five, const V &min, const V &max, int nx, int ny) {
  detail::Json j;
  nx = std::max(1, std::min(nx, 400));
  ny = std::max(1, std::min(ny, 400));
  j.begin_object().field("nx", nx).field("ny", ny).field("min", min).field("max", max);
  j.key("cells").begin_array();
  for (int r = 0; r < ny; r++) {
    const double y = min.y() + (max.y() - min.y()) * (r + 0.5) / ny;
    for (int c = 0; c < nx; c++) {
      const double x = min.x() + (max.x() - min.x()) * (c + 0.5) / nx;
      const auto all = five.inverse_all(detail::to<T>(V(x, y)));
      double cell = std::nan("");
      bool any = false;
      for (const auto &s : all) {
        any = true;
        if (!s.configured)
          continue;
        if (!s.within_knee_ranges) {
          cell = -1;
          continue;
        }
        cell = static_cast<double>(five.singularity(s.pose).condition);
        // an infinite condition number (a singular pose) still marks reach
        if (!std::isfinite(cell))
          cell = 1e9;
        break;
      }
      if (std::isnan(cell) && any)
        cell = 0;
      j.value(cell);
    }
  }
  j.end_array().end_object();
  return j.str();
}

} // namespace espp::linkage_console
