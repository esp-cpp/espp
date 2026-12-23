// WebAssembly entry points of the linkage console (linkage_console.hpp) for
// components/linkage/web/linkage_console.html. Built by build_wasm.sh. The
// page sets a geometry with lk_set() and picks the solver's precision with
// lk_precision() (double, as on a PC, or float, as on a microcontroller),
// then asks about it; each function returns a NUL-terminated JSON string that
// stays valid until the next call.

#include <string>
#include <utility>

#include "linkage_console.hpp"

namespace {
using espp::linkage_console::Five;
using espp::linkage_console::Four;
using espp::linkage_console::V;

std::string result; // what the last call returned
const char *keep(std::string s) {
  result = std::move(s);
  return result.c_str();
}
// the geometries lk_set() and lk_four_set() set last, in both precisions
Five five{Five::Config{}};
espp::FiveBar<float> five_float{espp::FiveBar<float>::Config{}};
Four four{Four::Config{}};
espp::FourBar<float> four_float{espp::FourBar<float>::Config{}};
bool use_float = false; // lk_precision()

/// Call a solver with the precision lk_precision() picked.
template <typename F> const char *solve(F &&f) { return keep(use_float ? f(five_float) : f(five)); }
template <typename F> const char *solve_four(F &&f) {
  return keep(use_float ? f(four_float) : f(four));
}
} // namespace

extern "C" {

/// espp::linkage_console::presets_json().
const char *lk_presets() { return keep(espp::linkage_console::presets_json()); }

/// Set the geometry (m, rad; bends 0 = ccw, 1 = cw; closure 0 = left, 1 =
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
  five = Five(c);
  five_float = espp::FiveBar<float>(c.cast<float>());
  return keep(espp::linkage_console::check_json(c));
}

/// Solve in float (1, as a microcontroller does) or double (0, as on a PC):
/// {"precision": "float" | "double"}.
const char *lk_precision(int single) {
  use_float = single != 0;
  return keep(use_float ? "{\"precision\":\"float\"}" : "{\"precision\":\"double\"}");
}

/// forward_json() at joint angles (rad) with a force at the tool (N).
const char *lk_forward(double q_a, double q_b, double force_x, double force_y) {
  return solve([&](const auto &f) {
    return espp::linkage_console::forward_json(f, V(q_a, q_b), V(force_x, force_y));
  });
}

/// inverse_json() at a tool position (m) with a force at the tool (N).
const char *lk_inverse(double x, double y, double force_x, double force_y) {
  return solve([&](const auto &f) {
    return espp::linkage_console::inverse_json(f, V(x, y), V(force_x, force_y));
  });
}

/// workspace_json() over a rectangle (m), nx by ny cells.
const char *lk_workspace(double min_x, double min_y, double max_x, double max_y, int nx, int ny) {
  return solve([&](const auto &f) {
    return espp::linkage_console::workspace_json(f, V(min_x, min_y), V(max_x, max_y), nx, ny);
  });
}

/// Set the four-bar (m, rad; closure 0 = left, 1 = right; tool_link 0 = coupler,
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
  four = Four(c);
  four_float = espp::FourBar<float>(c.cast<float>());
  return keep(espp::linkage_console::check_json(c));
}

/// The four-bar's forward_json() at a crank angle (rad) with a force at the tool (N).
const char *lk_four_forward(double q, double force_x, double force_y) {
  return solve_four([&](const auto &f) {
    return espp::linkage_console::forward_json(f, q, V(force_x, force_y));
  });
}

/// The four-bar's inverse_json() for the tool at `value` (m) along an axis.
const char *lk_four_inverse(double axis_x, double axis_y, double value) {
  return solve_four([&](const auto &f) {
    return espp::linkage_console::inverse_json(f, V(axis_x, axis_y), value);
  });
}

/// nearest_json(): the crank angle within `within` rad of `from` that brings the
/// four-bar's tool nearest a point (m).
const char *lk_four_nearest(double x, double y, double from, double within) {
  return solve_four(
      [&](const auto &f) { return espp::linkage_console::nearest_json(f, V(x, y), from, within); });
}

/// path_json(): the curve the four-bar's tool draws, in `steps` steps.
const char *lk_four_path(int steps) {
  return solve_four([&](const auto &f) { return espp::linkage_console::path_json(f, steps); });
}

} // extern "C"
