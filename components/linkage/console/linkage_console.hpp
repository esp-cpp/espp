#pragma once

// The linkage console's C++ side: what the linkage_console web app shows,
// computed by the solver the firmware runs (espp::FiveBar), as JSON strings
// the page renders. Built into WebAssembly by build_wasm.sh
// (linkage_console_wasm.cpp), host-tested by test/linkage_console_host_test.cpp.
//
//   check_json(config)           -> whether a geometry is usable, and why not
//   forward_json(five, q, force) -> the pose at two joint angles, or why there
//                                   is none, with its Jacobian, singularity
//                                   measures and the joint torques for a force
//   inverse_json(five, p, force) -> every assembly reaching a tool position,
//                                   labelled, the configured one picked and
//                                   analysed as forward_json's
//   workspace_json(five, ...)    -> a grid over the plane: where the configured
//                                   assembly reaches (and how well-conditioned
//                                   it is there), where only another does
//   presets_json()               -> geometries to start from (real machines)
//
// Lengths in m, angles in rad, forces in N, torques in N m (the page shows mm
// and degrees). A geometry is written in the espp.linkage/1 fields (see the
// component's README): pivot_a, pivot_b, proximal_a, distal_a, proximal_b,
// distal_b, tool, bend_a, bend_b, closure, knee_a, knee_b.

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <string>
#include <string_view>
#include <vector>

#include "five_bar.hpp"

namespace espp::linkage_console {

using Five = FiveBar<double>;
using V = Vector2d<double>;

namespace detail {
/// A minimal JSON writer (objects, arrays, strings, numbers, booleans).
class Json {
public:
  Json &begin_object() { return open('{'); }
  Json &end_object() { return close('}'); }
  Json &begin_array() { return open('['); }
  Json &end_array() { return close(']'); }
  Json &key(std::string_view k) {
    comma();
    string_literal(k);
    out_ += ':';
    after_key_ = true;
    return *this;
  }
  Json &value(std::string_view s) {
    comma();
    string_literal(s);
    return *this;
  }
  Json &value(const char *s) { return value(std::string_view(s)); }
  Json &value(bool b) {
    comma();
    out_ += b ? "true" : "false";
    return *this;
  }
  Json &value(int n) {
    comma();
    out_ += std::to_string(n);
    return *this;
  }
  /// A number with 10 significant digits; null when it is not finite.
  Json &value(double d) {
    comma();
    if (!std::isfinite(d)) {
      out_ += "null";
      return *this;
    }
    char buf[32];
    std::snprintf(buf, sizeof(buf), "%.10g", d);
    out_ += buf;
    return *this;
  }
  /// A point as [x, y].
  Json &value(const V &v) {
    begin_array();
    value(v.x());
    value(v.y());
    return end_array();
  }
  Json &null() {
    comma();
    out_ += "null";
    return *this;
  }
  /// Raw JSON, already formatted.
  Json &raw(std::string_view json) {
    comma();
    out_ += json;
    return *this;
  }
  template <typename T> Json &field(std::string_view k, const T &v) { return key(k).value(v); }
  const std::string &str() const { return out_; }

private:
  Json &open(char c) {
    comma();
    out_ += c;
    first_ = true;
    return *this;
  }
  Json &close(char c) {
    out_ += c;
    first_ = false;
    return *this;
  }
  void comma() {
    if (after_key_) {
      after_key_ = false;
      return;
    }
    if (!first_ && !out_.empty())
      out_ += ',';
    first_ = false;
  }
  void string_literal(std::string_view s) {
    out_ += '"';
    for (char c : s) {
      if (c == '"' || c == '\\') {
        out_ += '\\';
        out_ += c;
      } else if (static_cast<unsigned char>(c) < 0x20) {
        char buf[8];
        std::snprintf(buf, sizeof(buf), "\\u%04x", static_cast<unsigned char>(c));
        out_ += buf;
      } else {
        out_ += c;
      }
    }
    out_ += '"';
  }
  std::string out_;
  bool first_{true};
  bool after_key_{false};
};

inline const char *bend_name(linkage::Bend b) { return b == linkage::Bend::Ccw ? "ccw" : "cw"; }
inline const char *side_name(linkage::Side s) {
  return s == linkage::Side::Left ? "left" : "right";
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
inline void pose_fields(Json &j, const Five &five, const Five::Pose &p) {
  j.field("q", p.q).field("knee_a", p.knee_a).field("knee_b", p.knee_b);
  j.field("joint", p.joint).field("tool", p.tool);
  j.field("knee_angle_a", p.knee_angle_a).field("knee_angle_b", p.knee_angle_b);
  j.field("within_knee_ranges", five.within_knee_ranges(p));
}

/// How a configured pose moves and loads: its Jacobian, singularity measures
/// and the joint torques for a force at the tool (null where there are none).
inline void analysis(Json &j, const Five &five, const V &q, const V &force) {
  j.key("analysis").begin_object();
  if (const auto jac = five.jacobian(q)) {
    j.key("jacobian").begin_array();
    j.begin_array().value((*jac)(0, 0)).value((*jac)(0, 1)).end_array();
    j.begin_array().value((*jac)(1, 0)).value((*jac)(1, 1)).end_array();
    j.end_array();
  } else {
    j.key("jacobian").null();
  }
  if (const auto s = five.singularity(q)) {
    j.key("singularity").begin_object();
    j.field("serial_a", s->serial_a).field("serial_b", s->serial_b);
    j.field("parallel", s->parallel).field("condition", s->condition);
    j.end_object();
  } else {
    j.key("singularity").null();
  }
  if (const auto tau = five.joint_torques(q, force))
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
};

/// The presets: the machines the component's golden poses come from, and a
/// plain symmetric five-bar.
inline std::vector<Preset> presets() {
  using linkage::Bend;
  using linkage::Side;
  constexpr double deg = 3.14159265358979323846 / 180.0;
  return {
      {"STEM seat lift",
       "prototype-fw STEM_V3 (Geometry.md): two crossed cranks, the seat 100 mm past the joint "
       "on the purple bar",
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
       V(14.03 * deg, 168.88 * deg)},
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
       {.pivot_a = V(0.0, 0.0),
        .pivot_b = V(0.200, 0.0),
        .proximal_a = 0.150,
        .distal_a = 0.250,
        .proximal_b = 0.150,
        .distal_b = 0.250,
        .bend_a = Bend::Ccw,
        .bend_b = Bend::Cw,
        .closure = Side::Right},
       V(-120.0 * deg, -60.0 * deg)},
  };
}

/// The presets as JSON: [{name, description, linkage: {espp.linkage/1}, q}].
inline std::string presets_json() {
  detail::Json j;
  j.begin_array();
  for (const auto &p : presets()) {
    j.begin_object().field("name", p.name).field("description", p.description);
    j.key("linkage").begin_object();
    j.field("format", "espp.linkage/1").field("name", p.name).field("type", "five_bar");
    detail::geometry_fields(j, p.config);
    j.end_object();
    j.field("q", p.q).end_object();
  }
  j.end_array();
  return j.str();
}

/// Why a geometry cannot be used, or an empty string when it can.
inline std::string invalid_reason(const Five::Config &c) {
  const auto positive = [](double v) { return std::isfinite(v) && v > 0; };
  const auto finite = [](const V &v) { return std::isfinite(v.x()) && std::isfinite(v.y()); };
  if (!positive(c.proximal_a) || !positive(c.distal_a) || !positive(c.proximal_b) ||
      !positive(c.distal_b))
    return "every link must be longer than 0";
  if (!finite(c.pivot_a) || !finite(c.pivot_b) || !finite(c.tool))
    return "the pivots and the tool must be numbers";
  if (c.knee_a && !c.knee_a->is_valid())
    return "knee A's range must run from its lowest angle to its highest";
  if (c.knee_b && !c.knee_b->is_valid())
    return "knee B's range must run from its lowest angle to its highest";
  const double base = c.pivot_a.distance(c.pivot_b);
  if (!(base > 0))
    return "the two pivots must be apart";
  if (base > c.proximal_a + c.distal_a + c.proximal_b + c.distal_b)
    return "the pivots are farther apart than the two arms reach";
  if (!Five(c).is_valid())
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
 * The pose at two joint angles: {ok, pose, analysis} when the configured
 * assembly closes there; {ok: false, reason} when it does not (the distal
 * links cannot meet, or they meet only with a knee bent the other way).
 */
inline std::string forward_json(const Five &five, const V &q, const V &force) {
  detail::Json j;
  j.begin_object();
  const auto pose = five.forward(q);
  j.field("ok", pose.has_value());
  if (pose) {
    j.key("pose").begin_object();
    detail::pose_fields(j, five, *pose);
    j.end_object();
    detail::analysis(j, five, q, force);
  } else if (!five.is_valid()) {
    j.field("reason", invalid_reason(five.config()));
  } else {
    // does another assembly close at these angles?
    bool other = false;
    for (const auto a : {linkage::Bend::Ccw, linkage::Bend::Cw})
      for (const auto b : {linkage::Bend::Ccw, linkage::Bend::Cw})
        for (const auto s : {linkage::Side::Left, linkage::Side::Right}) {
          auto c = five.config();
          c.bend_a = a;
          c.bend_b = b;
          c.closure = s;
          other = other || Five(c).forward(q).has_value();
        }
    j.field("reason", other ? "the links close there only in another assembly (a knee bent the "
                              "other way)"
                            : "the distal links cannot reach each other at these angles");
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
inline std::string inverse_json(const Five &five, const V &tool, const V &force) {
  detail::Json j;
  j.begin_object();
  const auto all = five.inverse_all(tool);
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
    detail::analysis(j, five, all.solutions[static_cast<size_t>(chosen)].pose.q, force);
  } else {
    j.key("chosen").null();
  }
  j.end_object();
  return j.str();
}

/**
 * The workspace on a grid of cell centres, row by row from `min` (x
 * fastest): {nx, ny, min, max, cells}, each cell the Jacobian's condition
 * number where the configured assembly reaches it inside the knee ranges, -1
 * where it reaches it outside them, 0 where only another assembly does, and
 * null where none does.
 */
inline std::string workspace_json(const Five &five, const V &min, const V &max, int nx, int ny) {
  detail::Json j;
  nx = std::max(1, std::min(nx, 400));
  ny = std::max(1, std::min(ny, 400));
  j.begin_object().field("nx", nx).field("ny", ny).field("min", min).field("max", max);
  j.key("cells").begin_array();
  for (int r = 0; r < ny; r++) {
    const double y = min.y() + (max.y() - min.y()) * (r + 0.5) / ny;
    for (int c = 0; c < nx; c++) {
      const double x = min.x() + (max.x() - min.x()) * (c + 0.5) / nx;
      const auto all = five.inverse_all(V(x, y));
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
        const auto sing = five.singularity(s.pose.q);
        cell = sing ? sing->condition : std::numeric_limits<double>::infinity();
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
