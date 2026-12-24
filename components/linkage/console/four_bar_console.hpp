#pragma once

// The linkage console's C++ side for four-bars: what the linkage_console web
// app shows, computed by espp::FourBar, as JSON strings (see
// linkage_console.hpp, which has the five-bars').
//
//   check_json(config)                -> whether a geometry is usable, and why not, and whether
//                                        it is a parallelogram or its crossed form
//   forward_json(four, q, force)      -> the pose at a crank angle with its Jacobian,
//                                        singularity measures and crank torque, and the
//                                        other way the links close there
//   inverse_json(four, axis, value)   -> every pose in the travel whose tool has a
//                                        coordinate
//   nearest(four, point, from, within) -> the crank angle that brings the tool nearest a
//                                        point (dragging the tool)
//   path_json(four, steps)            -> the curve the tool draws, in both assemblies
//
// A geometry is written in the espp.linkage/1 fields (see the component's
// README): pivot_a, pivot_b, crank, coupler, rocker, closure, tool_link, tool,
// parallel_offset, travel.

#include <algorithm>
#include <array>
#include <cmath>
#include <concepts>
#include <limits>
#include <numbers>
#include <optional>
#include <string>
#include <vector>

#include "console_json.hpp"
#include "four_bar.hpp"

namespace espp::linkage_console {

using Four = FourBar<double>;

namespace detail {
inline const char *link_name(const linkage::Link &l) {
  return l == linkage::Link::Rocker ? "rocker" : "coupler";
}

/// The espp.linkage/1 geometry fields of a config, into an open object.
inline void geometry_fields(Json &j, const Four::Config &c) {
  j.field("pivot_a", c.pivot_a).field("pivot_b", c.pivot_b);
  j.field("crank", c.crank).field("coupler", c.coupler).field("rocker", c.rocker);
  j.field("closure", side_name(c.closure)).field("tool_link", link_name(c.tool_link));
  j.field("tool", c.tool).field("parallel_offset", c.parallel_offset);
  if (c.travel)
    j.field("travel", V(c.travel->min, c.travel->max));
}

/// Every point of a pose, as an object.
template <std::floating_point T>
void pose_object(Json &j, const FourBar<T> &four, const typename FourBar<T>::Pose &p) {
  j.begin_object().key("q").exact(p.q); // (exactly: the page asks about the pose by it)
  j.field("crank_pin", p.crank_pin).field("joint", p.joint).field("tool", p.tool);
  j.field("coupler_angle", p.coupler_angle).field("rocker_angle", p.rocker_angle);
  j.field("within_travel", four.within_travel(p)).end_object();
}

/// The same geometry closed the other way.
template <std::floating_point T> FourBar<T> other_assembly(const FourBar<T> &four) {
  auto c = four.config();
  c.closure = c.closure == linkage::Side::Left ? linkage::Side::Right : linkage::Side::Left;
  return FourBar<T>(c);
}

/// The middle of the crank's travel, which angles are taken within half a turn
/// of (0 with no travel).
template <std::floating_point T> T middle(const FourBar<T> &four) {
  const auto &travel = four.config().travel;
  return travel ? (travel->min + travel->max) / 2 : T(0);
}
} // namespace detail

/// A four-bar to start from.
struct FourPreset {
  const char *name{""};        ///< shown in the page
  const char *description{""}; ///< where it comes from
  Four::Config config;         ///< its geometry and assembly
  double q{0};                 ///< a pose to show first (the crank angle, rad)
};

/// The four-bar presets: the machine the component's golden poses come from,
/// and textbook ones.
inline std::vector<FourPreset> four_presets() {
  using linkage::Link;
  using linkage::Side;
  constexpr double deg = std::numbers::pi / 180.0;
  return {
      {"Lift-drive base corner leg",
       "prototype-fw base_linkage (base_geometry.hpp, CAD Rev N), front left: a swing arm "
       "carries the wheel's fork, which a parallel lever keeps upright. The stops are where its "
       "parts touch.",
       {.pivot_a = V(-0.325, 0.1607),
        .pivot_b = V(-0.235, 0.1107),
        .crank = 0.0900394,
        .coupler = 0.0999405,
        .rocker = 0.1700081,
        .closure = Side::Left,
        .tool_link = Link::Rocker,
        .tool = V(-0.1010416, 0.1498783),
        .parallel_offset = V(-0.0899, -0.0504),
        .travel = linkage::AngleRange<double>{1.041, 4.607}},
       109.26 * deg},
      {"Crank-rocker",
       "a textbook example: the 40 mm crank turns all the way round and the rocker swings to and "
       "fro, so the tool passes a height two or four times a turn",
       {.pivot_a = V(0.0, 0.0),
        .pivot_b = V(0.100, 0.0),
        .crank = 0.040,
        .coupler = 0.120,
        .rocker = 0.090,
        .closure = Side::Left},
       60.0 * deg},
      {"Hoeken's straight line",
       "the tool is on the coupler, as far past the joint again: it runs level for half of the "
       "crank's turn, then lifts over and returns",
       {.pivot_a = V(0.0, 0.0),
        .pivot_b = V(0.100, 0.0),
        .crank = 0.050,
        .coupler = 0.125,
        .rocker = 0.125,
        .closure = Side::Left,
        .tool_link = Link::Coupler,
        .tool = V(0.125, 0.0)},
       150.0 * deg},
      {"Parallelogram leg",
       "a textbook example: 150 mm arms on pivots one above the other keep the wheel's carrier "
       "upright, and lift the wheel by the sine of the crank",
       Four::Config::parallelogram(V(0.0, 0.100), V(0.0, 0.0), 0.150, V(-0.020, -0.060)), 0.0},
  };
}

/// Why a geometry (a FourBar<T>::Config) cannot be used, or an empty string when
/// it can.
inline std::string invalid_reason(const Four::Config &c) {
  using linkage::detail::finite;
  using linkage::detail::positive;
  if (!positive(c.crank) || !positive(c.coupler) || !positive(c.rocker))
    return "every link must be longer than 0";
  if (!finite(c.pivot_a) || !finite(c.pivot_b) || !finite(c.tool) || !finite(c.parallel_offset))
    return "the pivots, the tool and its offset must be numbers";
  if (c.travel && !c.travel->is_valid())
    return "the crank's stops must run from its lowest angle to its highest";
  if (c.travel && detail::in_degrees(*c.travel))
    return "the crank's stops are more than a whole turn apart, or over 8 turns away (a file has "
           "them in rad)";
  const double base = c.pivot_a.distance(c.pivot_b);
  if (!(base > 0))
    return "the two pivots must be apart";
  if (std::abs(base - c.crank) > c.coupler + c.rocker)
    return "the coupler and the rocker are too short to join the crank to pivot B";
  if (std::abs(c.coupler - c.rocker) > base + c.crank)
    return "the coupler and the rocker differ too much to meet";
  if (!Four(c).is_valid())
    return "the geometry is not usable";
  return "";
}

/// {valid, reason, opposite_links_equal}: whether a geometry is usable, and why
/// not, and whether its closure names a form (parallelogram or crossed) instead
/// of a side.
inline std::string check_json(const Four::Config &config) {
  const std::string reason = invalid_reason(config);
  detail::Json j;
  j.begin_object().field("valid", reason.empty()).field("reason", reason);
  j.field("opposite_links_equal", config.opposite_links_equal()).end_object();
  return j.str();
}

/**
 * The pose at a crank angle: {ok, pose, other, analysis}, `other` the pose the
 * links would close in the other way (null for none) and `analysis` its
 * Jacobian (m of the tool per rad), singularity measures and the crank torque
 * for a force at the tool (null at a dead point); {ok: false, reason} where the
 * links cannot close.
 */
template <std::floating_point T>
std::string forward_json(const FourBar<T> &four, double q, const V &force) {
  detail::Json j;
  const auto pose = four.forward(static_cast<T>(q));
  j.begin_object().field("ok", pose.has_value());
  if (!pose) {
    j.field("reason", four.is_valid() ? "the crank is past a dead point, where the coupler and the "
                                        "rocker cannot reach each other"
                                      : "the geometry is not usable");
    j.end_object();
    return j.str();
  }
  j.key("pose");
  detail::pose_object(j, four, *pose);
  j.key("other");
  if (const auto other = detail::other_assembly(four).forward(static_cast<T>(q)))
    detail::pose_object(j, four, *other);
  else
    j.null();
  j.key("analysis").begin_object();
  if (const auto jacobian = four.jacobian(*pose))
    j.field("jacobian", *jacobian);
  else
    j.key("jacobian").null();
  const auto s = four.singularity(*pose);
  j.key("singularity").begin_object();
  j.field("transmission", s.transmission).field("toggle", s.toggle).end_object();
  if (const auto torque = four.joint_torque(*pose, detail::to<T>(force)))
    j.field("torque", *torque);
  else
    j.key("torque").null();
  j.end_object().end_object();
  return j.str();
}

/**
 * Every pose in the travel whose tool is at `value` along `axis`: {solutions,
 * unique}, `unique` whether FourBar::inverse() gives one (there is exactly one).
 */
template <std::floating_point T>
std::string inverse_json(const FourBar<T> &four, const V &axis, double value) {
  detail::Json j;
  const auto all = four.inverse_all(detail::to<T>(axis), static_cast<T>(value));
  j.begin_object().key("solutions").begin_array();
  for (const auto &p : all)
    detail::pose_object(j, four, p);
  j.end_array().field("unique", all.size() == 1).end_object();
  return j.str();
}

/**
 * The crank angle in the travel that brings the tool nearest a point: searched
 * for within `within` rad of `from` (pi for all of the travel, a little for a
 * drag, so the tool does not jump to another stretch of its path that passes
 * close by). Of several as near as each other it is the one closest to `from`: a
 * tool on the rocker passes each point of its arc twice a turn, and dragging it
 * must not throw the crank to the other one.
 * @return The angle, or nothing when no pose is there.
 */
template <std::floating_point T>
std::optional<T> nearest(const FourBar<T> &four, const V &point, double from, double within) {
  const auto target = detail::to<T>(point);
  constexpr T far = std::numeric_limits<T>::infinity();
  // up to the stops themselves, not the rounding within_travel() allows past them
  const auto &travel = four.config().travel;
  const auto distance = [&](T q) {
    const T turned = unwrap_angle(q, detail::middle(four));
    if (travel && !(travel->min <= turned && turned <= travel->max))
      return far;
    const auto p = four.forward(q);
    return p ? p->tool.distance(target) : far;
  };
  constexpr int kSteps = 180; // to each side
  const T step = static_cast<T>(within) / kSteps;
  const auto angle = [&](int i) { return static_cast<T>(from) + step * static_cast<T>(i); };
  std::array<T, 2 * kSteps + 3> distances; // with a far one past each end
  distances.fill(far);
  for (int i = -kSteps; i <= kSteps; i++)
    distances[i + kSteps + 1] = distance(angle(i));
  // two this close to each other are as near (a thousandth of the crank)
  const T same = four.config().crank / 1000;
  std::optional<T> best;
  T least = far;
  const auto visit = [&](int i) {
    T d = distances[i + kSteps + 1];
    if (!(d < far) || d > distances[i + kSteps] || d > distances[i + kSteps + 2])
      return; // not the bottom of a dip
    // close in on it (a pose past a stop is farther than any)
    T q = angle(i);
    for (T width = step; width > std::numeric_limits<T>::epsilon() * 4; width /= 2) {
      for (const T next : {q - width, q + width}) {
        if (const T closer = distance(next); closer < d) {
          q = next;
          d = closer;
        }
      }
    }
    if (!best || d < least - same) {
      best = q;
      least = d;
    }
  };
  visit(0);
  for (int i = 1; i <= kSteps; i++) { // outwards, so the closest to `from` first
    visit(i);
    visit(-i);
  }
  return best ? std::optional<T>(unwrap_angle(*best, detail::middle(four))) : std::nullopt;
}

/// nearest() as {q} (null for none).
template <std::floating_point T>
std::string nearest_json(const FourBar<T> &four, const V &point, double from, double within) {
  detail::Json j;
  j.begin_object();
  if (const auto q = nearest(four, point, from, within))
    j.key("q").exact(*q);
  else
    j.key("q").null();
  j.end_object();
  return j.str();
}

/// How many steps path_json() takes.
inline int path_steps(int steps) { return std::clamp(steps, 8, 2000); }
/// The crank angle of a point of path_json().
template <std::floating_point T> T path_angle(const FourBar<T> &four, int point, int steps) {
  return detail::middle(four) +
         std::numbers::pi_v<T> * (2 * static_cast<T>(point) / static_cast<T>(steps) - 1);
}

/**
 * The curve the tool draws over a turn of the crank, about the middle of its
 * travel: {middle, points, other}. Each point is [x, y, transmission, within]
 * (`within` 1 inside the travel, 0 past a stop), or null where the links cannot
 * close; `other` is the other assembly's.
 */
template <std::floating_point T> std::string path_json(const FourBar<T> &four, int steps) {
  steps = path_steps(steps);
  detail::Json j;
  j.begin_object().field("middle", detail::middle(four));
  const auto curve = [&](const char *key, const FourBar<T> &f) {
    j.key(key).begin_array();
    for (int i = 0; i <= steps; i++) {
      const auto p = f.forward(path_angle(four, i, steps));
      if (!p) {
        j.null();
        continue;
      }
      j.begin_array().value(p->tool.x()).value(p->tool.y());
      j.value(f.singularity(*p).transmission).value(f.within_travel(*p) ? 1 : 0).end_array();
    }
    j.end_array();
  };
  curve("points", four);
  curve("other", detail::other_assembly(four));
  j.end_object();
  return j.str();
}

} // namespace espp::linkage_console
