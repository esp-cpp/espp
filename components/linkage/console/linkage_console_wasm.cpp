// WebAssembly entry points of the linkage console (linkage_console.hpp) for
// components/linkage/web/linkage_console.html. Built by build_wasm.sh. The
// page sets a geometry with lk_set() and picks the solver's precision with
// lk_precision() (double, as on a PC, or float, as on a microcontroller),
// then asks about it; each function returns a NUL-terminated JSON string that
// stays valid until the next call.

#include <string>

#include "linkage_console.hpp"

namespace {
using espp::linkage_console::Five;
using espp::linkage_console::V;

std::string result; // what the last call returned
const char *keep(std::string s) {
  result = std::move(s);
  return result.c_str();
}
// the geometry lk_set() set last, in both precisions
Five five{Five::Config{}};
espp::FiveBar<float> five_float{espp::FiveBar<float>::Config{}};
bool use_float = false; // lk_precision()

/// Call a solver with the precision lk_precision() picked.
template <typename F> const char *solve(F &&f) { return keep(use_float ? f(five_float) : f(five)); }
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
  five_float = espp::FiveBar<float>(espp::linkage_console::convert<float>(c));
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

} // extern "C"
