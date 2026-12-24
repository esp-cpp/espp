// WebAssembly entry points of the linkage console (linkage_console.hpp) for
// components/linkage/web/linkage_console.html. Built by build_wasm.sh. The
// page sets a geometry with lk_set(), its machine's limits with lk_limits(), and
// picks the solver's precision with lk_precision() (double, as on a PC, or
// float, as on a microcontroller), then asks about it; each function returns a
// NUL-terminated JSON string that stays valid until the next call.

#include <string>
#include <string_view>
#include <utility>

#include "linkage_console.hpp"

namespace {
using espp::linkage_console::Five;
using espp::linkage_console::Four;
using espp::linkage_console::V;

// (names no header has: MSVC refuses a local one that hides another)
std::string page_text; // what the last call returned
const char *page_answer(std::string s) {
  page_text = std::move(s);
  return page_text.c_str();
}
bool page_float = false; // lk_precision()

/// A linkage and its limits, in both precisions.
template <template <typename> class Bar> class Machine {
public:
  using Limits = espp::linkage_console::Limits<Bar<double>>;
  /// Another geometry, with no limits yet.
  void set(const typename Bar<double>::Config &config) {
    exact_ = {Bar<double>(config), {}};
    single_ = {Bar<float>(config.template cast<float>()), {}};
  }
  /// The limits of the geometry there is.
  void set_limits(const Limits &limits) {
    exact_ = {exact_.linkage(), limits};
    single_ = {single_.linkage(), limits.template cast<Bar<float>>()};
  }
  /// Ask its workspace, in the precision lk_precision() picked.
  template <typename F> const char *ask(F &&f) const {
    return page_answer(page_float ? f(single_) : f(exact_));
  }
  /// Ask its linkage.
  template <typename F> const char *solve(F &&f) const {
    return ask([&](const auto &space) { return f(space.linkage()); });
  }

protected:
  espp::Workspace<Bar<double>> exact_{Bar<double>({}), {}};
  espp::Workspace<Bar<float>> single_{Bar<float>({}), {}};
};
Machine<espp::FiveBar> page_five; // lk_set()
Machine<espp::FourBar> page_four; // lk_four_set()

/// Give a linkage the limits of a text, if they can be read: limits_json() of them.
template <template <typename> class Bar>
const char *page_limits(Machine<Bar> &machine, const char *text) {
  auto read = espp::linkage_console::read_workspace<Bar<double>>(std::string_view(text));
  if (!read.problem.empty()) { // half of the limits would allow what the others refuse
    machine.set_limits({.limits = {{.name = "one that cannot be read"}}});
    espp::linkage_console::detail::Json j;
    j.begin_object().field("valid", false).field("reason", read.problem);
    j.key("limits").begin_array().end_array().key("middle").begin_array().null().null();
    return page_answer(j.end_array().key("steps").begin_array().end_array().end_object().str());
  }
  machine.set_limits(read.config);
  return machine.ask([](const auto &space) {
    return espp::linkage_console::limits_json(space.linkage(), space.config());
  });
}
} // namespace

extern "C" {

/// espp::linkage_console::presets_json().
const char *lk_presets() { return page_answer(espp::linkage_console::presets_json()); }

/// Set the geometry, with no limits (m, rad; bends 0 = ccw, 1 = cw; closure 0 = left, 1 =
/// right; a knee range is used when its has_ flag is 1): check_json() of it.
const char *lk_set(double pivot_ax, double pivot_ay, double pivot_bx, double pivot_by,
                   double proximal_a, double distal_a, double proximal_b, double distal_b,
                   double tool_x, double tool_y, int bend_a, int bend_b, int closure,
                   int has_knee_a, double knee_a_min, double knee_a_max, int has_knee_b,
                   double knee_b_min, double knee_b_max) {
  using espp::linkage::AngleRange;
  using espp::linkage::Bend;
  using espp::linkage::Side;
  Five::Config c{.pivot_a = V(pivot_ax, pivot_ay),
                 .pivot_b = V(pivot_bx, pivot_by),
                 .proximal_a = proximal_a,
                 .distal_a = distal_a,
                 .proximal_b = proximal_b,
                 .distal_b = distal_b,
                 .tool = V(tool_x, tool_y),
                 .bend_a = bend_a ? Bend::Cw : Bend::Ccw,
                 .bend_b = bend_b ? Bend::Cw : Bend::Ccw,
                 .closure = closure ? Side::Right : Side::Left};
  if (has_knee_a)
    c.knee_a = AngleRange<double>{knee_a_min, knee_a_max};
  if (has_knee_b)
    c.knee_b = AngleRange<double>{knee_b_min, knee_b_max};
  page_five.set(c);
  return page_answer(espp::linkage_console::check_json(c));
}

/// Solve in float (1, as a microcontroller does) or double (0, as on a PC):
/// {"precision": "float" | "double"}.
const char *lk_precision(int single) {
  page_float = single != 0;
  return page_answer(page_float ? "{\"precision\":\"float\"}" : "{\"precision\":\"double\"}");
}

/// forward_json() at joint angles (rad) with a force at the tool (N).
const char *lk_forward(double q_a, double q_b, double force_x, double force_y) {
  return page_five.solve([&](const auto &f) {
    return espp::linkage_console::forward_json(f, V(q_a, q_b), V(force_x, force_y));
  });
}

/// inverse_json() at a tool position (m) with a force at the tool (N).
const char *lk_inverse(double x, double y, double force_x, double force_y) {
  return page_five.solve([&](const auto &f) {
    return espp::linkage_console::inverse_json(f, V(x, y), V(force_x, force_y));
  });
}

/// reach_json() over a rectangle (m), nx by ny cells.
const char *lk_reach(double min_x, double min_y, double max_x, double max_y, int nx, int ny) {
  return page_five.solve([&](const auto &f) {
    return espp::linkage_console::reach_json(f, V(min_x, min_y), V(max_x, max_y), nx, ny);
  });
}

/// Set the four-bar, with no limits (m, rad; closure 0 = left, 1 = right; tool_link 0 = coupler,
/// 1 = rocker; the travel is used when has_travel is 1): check_json() of it.
const char *lk_four_set(double pivot_ax, double pivot_ay, double pivot_bx, double pivot_by,
                        double crank, double coupler, double rocker, int closure, int tool_link,
                        double tool_x, double tool_y, double offset_x, double offset_y,
                        int has_travel, double travel_min, double travel_max) {
  using espp::linkage::Link;
  using espp::linkage::Side;
  Four::Config c{.pivot_a = V(pivot_ax, pivot_ay),
                 .pivot_b = V(pivot_bx, pivot_by),
                 .crank = crank,
                 .coupler = coupler,
                 .rocker = rocker,
                 .closure = closure ? Side::Right : Side::Left,
                 .tool_link = tool_link ? Link::Rocker : Link::Coupler,
                 .tool = V(tool_x, tool_y),
                 .parallel_offset = V(offset_x, offset_y)};
  if (has_travel)
    c.travel = espp::linkage::AngleRange<double>{travel_min, travel_max};
  page_four.set(c);
  return page_answer(espp::linkage_console::check_json(c));
}

/// The four-bar's forward_json() at a crank angle (rad) with a force at the tool (N).
const char *lk_four_forward(double q, double force_x, double force_y) {
  return page_four.solve([&](const auto &f) {
    return espp::linkage_console::forward_json(f, q, V(force_x, force_y));
  });
}

/// The four-bar's inverse_json() for the tool at `value` (m) along an axis.
const char *lk_four_inverse(double axis_x, double axis_y, double value) {
  return page_four.solve([&](const auto &f) {
    return espp::linkage_console::inverse_json(f, V(axis_x, axis_y), value);
  });
}

/// nearest_json(): the crank angle within `within` rad of `from` that brings the
/// four-bar's tool nearest a point (m).
const char *lk_four_nearest(double x, double y, double from, double within) {
  return page_four.solve(
      [&](const auto &f) { return espp::linkage_console::nearest_json(f, V(x, y), from, within); });
}

/// path_json(): the curve the four-bar's tool draws, in `steps` steps.
const char *lk_four_path(int steps) {
  return page_four.solve([&](const auto &f) { return espp::linkage_console::path_json(f, steps); });
}

/// file_json(): whether an espp.linkage/1 file's text can be read, and its limits.
const char *lk_read_file(const char *text) {
  return page_answer(espp::linkage_console::file_json(text));
}

/// Give the five-bar (or the four-bar) the limits of a "workspace", as lk_read_file() gives it:
/// limits_json() of them. With a text that cannot be read every pose is refused.
const char *lk_limits(int is_four, const char *text) {
  return is_four ? page_limits(page_four, text) : page_limits(page_five, text);
}

/// pose_json() at joint angles (rad).
const char *lk_check(double q_a, double q_b) {
  return page_five.ask([&](const auto &s) {
    return espp::linkage_console::pose_json(s, {q_a, q_b});
  });
}
const char *lk_four_check(double q) {
  return page_four.ask([&](const auto &s) { return espp::linkage_console::pose_json(s, {q}); });
}

/// tool_grid_json() over a rectangle (m), nx by ny cells, for all limits (-1) or one.
const char *lk_allowed(double min_x, double min_y, double max_x, double max_y, int nx, int ny,
                       int only) {
  return page_five.ask([&](const auto &s) {
    return espp::linkage_console::tool_grid_json(s, V(min_x, min_y), V(max_x, max_y), nx, ny, only);
  });
}
/// joint_grid_json() over two ranges of joint angles (rad).
const char *lk_allowed_joints(double min_a, double min_b, double max_a, double max_b, int nx,
                              int ny, int only) {
  return page_five.ask([&](const auto &s) {
    return espp::linkage_console::joint_grid_json(s, V(min_a, min_b), V(max_a, max_b), nx, ny,
                                                  only);
  });
}
/// crank_json() along lk_four_path()'s points.
const char *lk_four_allowed(int steps, int only) {
  return page_four.ask(
      [&](const auto &s) { return espp::linkage_console::crank_json(s, steps, only); });
}

/// moves_json() between the poses at two pairs of joint angles (rad).
const char *lk_moves(double from_a, double from_b, double to_a, double to_b) {
  return page_five.ask([&](const auto &s) {
    return espp::linkage_console::moves_json(s, {from_a, from_b}, {to_a, to_b});
  });
}
const char *lk_four_moves(double from, double to) {
  return page_four.ask(
      [&](const auto &s) { return espp::linkage_console::moves_json(s, {from}, {to}); });
}

} // extern "C"
