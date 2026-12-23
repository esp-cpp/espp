// Hand-written pybind11 bindings for the `linkage` component: planar
// closed-loop linkage kinematics. Header-only and dependency-free; kept out of
// the generated pybind_espp.cpp (see dispatcher_bindings.cpp) because litgen
// cannot specialize the FiveBar / JointMap templates or their nested structs.
//
// Exposes:
//   espp.linkage.Bend, espp.linkage.Side       (the assembly labels)
//   espp.linkage.Link                          (the four-bar link that carries the tool)
//   espp.linkage.AngleRange (double), AngleRangef (float)
//   espp.FiveBar (double), espp.FiveBarf (float)
//   espp.FourBar (double), espp.FourBarf (float)
//   espp.JointMap (double), espp.JointMapf (float)
//
// Double is the host's type (simulation, tools); the float variants run the
// arithmetic a microcontroller does, so python can check the firmware's
// rounding. As in planar_bindings.cpp, a point is a (x, y) tuple.

#include <optional>
#include <string>
#include <utility>
#include <vector>

#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include "format.hpp"

#include "five_bar.hpp"
#include "four_bar.hpp"
#include "joint_map.hpp"

namespace py = pybind11;

namespace {

template <typename T> using Point = std::pair<T, T>;

template <typename T> espp::Vector2d<T> to_vector(const Point<T> &p) {
  return espp::Vector2d<T>(p.first, p.second);
}
template <typename T> Point<T> to_point(const espp::Vector2d<T> &v) { return {v.x(), v.y()}; }

template <typename T>
std::optional<Point<T>> to_optional_point(const std::optional<espp::Vector2d<T>> &v) {
  if (!v)
    return std::nullopt;
  return to_point(*v);
}

// A 2x2 matrix as its rows.
template <typename T>
std::optional<std::pair<Point<T>, Point<T>>> to_rows(const std::optional<espp::Matrix2<T>> &m) {
  if (!m)
    return std::nullopt;
  return std::pair<Point<T>, Point<T>>{{(*m)(0, 0), (*m)(0, 1)}, {(*m)(1, 0), (*m)(1, 1)}};
}

// copy.copy / copy.deepcopy of a plain value type.
template <typename V, typename... Extra> void add_copy(py::class_<V, Extra...> &c) {
  c.def("__copy__", [](const V &v) { return v; })
      .def(
          "__deepcopy__", [](const V &v, py::dict) { return v; }, py::arg("memo"));
}

const char *bend_name(const espp::linkage::Bend &b) {
  return b == espp::linkage::Bend::Ccw ? "Bend.Ccw" : "Bend.Cw";
}
const char *side_name(const espp::linkage::Side &s) {
  return s == espp::linkage::Side::Left ? "Side.Left" : "Side.Right";
}

const char *link_name(const espp::linkage::Link &l) {
  return l == espp::linkage::Link::Rocker ? "Link.Rocker" : "Link.Coupler";
}

// A (x, y) member of a struct as a read / write property of tuples.
#define POINT_PROPERTY(cls, Type, member, doc)                                                     \
  cls.def_property(                                                                                \
      #member, [](const Type &o) { return to_point(o.member); },                                   \
      [](Type &o, const Point<T> &p) { o.member = to_vector(p); }, doc)

template <typename T> void bind_angle_range(py::module &lm, const char *name, const char *doc) {
  using Range = espp::linkage::AngleRange<T>;
  py::class_<Range> range(lm, name, doc);
  add_copy(range);
  range
      .def(py::init([](T min, T max) {
             return Range{min, max};
           }),
           py::kw_only(), py::arg("min") = Range{}.min, py::arg("max") = Range{}.max)
      .def_readwrite("min", &Range::min, "rad")
      .def_readwrite("max", &Range::max, "rad (>= min)")
      .def("is_valid", &Range::is_valid, "Both finite and min <= max.")
      .def("contains", &Range::contains, py::arg("angle"), py::arg("margin") = T{0},
           "Whether an angle (rad, any number of turns) is inside the range; margin (rad) is how "
           "far past either end still counts. The ends are inside, to rounding.")
      .def("depth", &Range::depth, py::arg("angle"),
           "How far inside the range an angle is, rad: the turn to the nearer end, < 0 outside; "
           "infinite for a range of a whole turn or more.")
      .def("__repr__", [name](const Range &r) {
        return fmt::format("linkage.{}(min={}, max={})", name, r.min, r.max);
      });
}

template <typename T> void bind_five_bar(py::module &m, const char *name, const char *doc) {
  using FB = espp::FiveBar<T>;
  using Config = typename FB::Config;
  using Pose = typename FB::Pose;
  using Solution = typename FB::Solution;
  using Singularity = typename FB::Singularity;
  using Bend = espp::linkage::Bend;
  using Side = espp::linkage::Side;
  using Range = espp::linkage::AngleRange<T>;

  py::class_<FB> five(m, name, doc);

  py::class_<Config> config(five, "Config",
                            "The linkage's geometry and the assembly it is built in.");
  config.def(py::init([](const Point<T> &pivot_a, const Point<T> &pivot_b, T proximal_a, T distal_a,
                         T proximal_b, T distal_b, const Point<T> &tool, Bend bend_a, Bend bend_b,
                         Side closure, const std::optional<Range> &knee_a,
                         const std::optional<Range> &knee_b) {
               Config c;
               c.pivot_a = to_vector(pivot_a);
               c.pivot_b = to_vector(pivot_b);
               c.proximal_a = proximal_a;
               c.distal_a = distal_a;
               c.proximal_b = proximal_b;
               c.distal_b = distal_b;
               c.tool = to_vector(tool);
               c.bend_a = bend_a;
               c.bend_b = bend_b;
               c.closure = closure;
               c.knee_a = knee_a;
               c.knee_b = knee_b;
               return c;
             }),
             py::kw_only(), py::arg("pivot_a") = Point<T>{0, 0},
             py::arg("pivot_b") = Point<T>{0, 0}, py::arg("proximal_a") = T{0},
             py::arg("distal_a") = T{0}, py::arg("proximal_b") = T{0}, py::arg("distal_b") = T{0},
             py::arg("tool") = Point<T>{0, 0}, py::arg("bend_a") = Config{}.bend_a,
             py::arg("bend_b") = Config{}.bend_b, py::arg("closure") = Config{}.closure,
             py::arg("knee_a") = std::optional<Range>{},
             py::arg("knee_b") = std::optional<Range>{});
  add_copy(config);
  POINT_PROPERTY(config, Config, pivot_a, "arm A's driven pivot, (u, v)");
  POINT_PROPERTY(config, Config, pivot_b, "arm B's driven pivot, (u, v)");
  config.def_readwrite("proximal_a", &Config::proximal_a, "pivot A to knee A (> 0)")
      .def_readwrite("distal_a", &Config::distal_a, "knee A to the joint (> 0)")
      .def_readwrite("proximal_b", &Config::proximal_b, "pivot B to knee B (> 0)")
      .def_readwrite("distal_b", &Config::distal_b, "knee B to the joint (> 0)");
  POINT_PROPERTY(config, Config, tool,
                 "the tool from the joint, rigid with distal A: x along it (away from knee A), y "
                 "90 degrees counter-clockwise of it; (0, 0) puts the tool on the joint");
  config
      .def_readwrite("bend_a", &Config::bend_a,
                     "which way knee A bends: the line from knee A to the tool turns this way "
                     "from proximal A")
      .def_readwrite("bend_b", &Config::bend_b,
                     "which way knee B bends: distal B turns this way from proximal B")
      .def_readwrite("closure", &Config::closure,
                     "the side of the line knee A -> knee B the joint closes on")
      .def_readwrite("knee_a", &Config::knee_a,
                     "knee A's travel (signed angle from proximal A to distal A, 0 straight); "
                     "None for no stop")
      .def_readwrite("knee_b", &Config::knee_b, "knee B's travel, as knee_a")
      .def("__repr__", [name](const Config &c) {
        return fmt::format("{}.Config(pivot_a=({}, {}), pivot_b=({}, {}), proximal_a={}, "
                           "distal_a={}, proximal_b={}, distal_b={}, tool=({}, {}), bend_a={}, "
                           "bend_b={}, closure={})",
                           name, c.pivot_a.x(), c.pivot_a.y(), c.pivot_b.x(), c.pivot_b.y(),
                           c.proximal_a, c.distal_a, c.proximal_b, c.distal_b, c.tool.x(),
                           c.tool.y(), bend_name(c.bend_a), bend_name(c.bend_b),
                           side_name(c.closure));
      });

  py::class_<Pose> pose(five, "Pose", "Every point of the linkage in one pose.");
  pose.def(py::init<>());
  add_copy(pose);
  POINT_PROPERTY(pose, Pose, q, "the joint angles (q_a, q_b), rad");
  POINT_PROPERTY(pose, Pose, knee_a, "knee A, (u, v)");
  POINT_PROPERTY(pose, Pose, knee_b, "knee B, (u, v)");
  POINT_PROPERTY(pose, Pose, joint, "the shared joint, (u, v)");
  POINT_PROPERTY(pose, Pose, tool, "the tool, (u, v)");
  pose.def_readwrite("knee_angle_a", &Pose::knee_angle_a,
                     "signed angle from proximal A to distal A, rad in [-pi, pi]")
      .def_readwrite("knee_angle_b", &Pose::knee_angle_b,
                     "signed angle from proximal B to distal B, rad in [-pi, pi]")
      .def("__repr__", [name](const Pose &p) {
        return fmt::format("{}.Pose(q=({}, {}), tool=({}, {}), joint=({}, {}), knee_a=({}, {}), "
                           "knee_b=({}, {}))",
                           name, p.q.x(), p.q.y(), p.tool.x(), p.tool.y(), p.joint.x(), p.joint.y(),
                           p.knee_a.x(), p.knee_a.y(), p.knee_b.x(), p.knee_b.y());
      });

  py::class_<Solution> solution(five, "Solution",
                                "One assembly for a tool position, with its labels.");
  add_copy(solution);
  solution.def(py::init<>())
      .def_readwrite("pose", &Solution::pose,
                     "the pose; pose.tool is where it puts the tool (the position solved for, or "
                     "just inside the reach when that was past it by no more than the rounding "
                     "tolerance)")
      .def_readwrite("bend_a", &Solution::bend_a, "which way knee A bends in it")
      .def_readwrite("bend_b", &Solution::bend_b, "which way knee B bends in it")
      .def_readwrite("closure", &Solution::closure, "the side of knee A -> knee B its joint is on")
      .def_readwrite("configured", &Solution::configured,
                     "its assembly is the configured one (bends and closure)")
      .def_readwrite("within_knee_ranges", &Solution::within_knee_ranges,
                     "its knees are inside the configured ranges")
      .def("__repr__", [name](const Solution &s) {
        return fmt::format("{}.Solution(q=({}, {}), bend_a={}, bend_b={}, closure={}, "
                           "configured={}, within_knee_ranges={})",
                           name, s.pose.q.x(), s.pose.q.y(), bend_name(s.bend_a),
                           bend_name(s.bend_b), side_name(s.closure),
                           s.configured ? "True" : "False",
                           s.within_knee_ranges ? "True" : "False");
      });

  py::class_<Singularity>(five, "Singularity", "How close a pose is to a singularity.")
      .def(py::init<>())
      .def_readwrite("serial_a", &Singularity::serial_a,
                     "|sin| of the angle between proximal A and the line from knee A to the tool "
                     "(0: arm A straight or folded, at the edge of the reach)")
      .def_readwrite("serial_b", &Singularity::serial_b,
                     "|sin| of the angle between proximal B and distal B (0: arm B straight or "
                     "folded)")
      .def_readwrite("parallel", &Singularity::parallel,
                     "|sin| of the angle between the distal links (0: they line up, and the "
                     "motors cannot resist a force across them)")
      .def_readwrite("condition", &Singularity::condition,
                     "the Jacobian's condition number: 1 isotropic, infinite at a singularity")
      .def("is_singular", &Singularity::is_singular, py::arg("tolerance"),
           "Whether any of serial_a, serial_b and parallel is within tolerance of 0.")
      .def("__repr__", [name](const Singularity &s) {
        return fmt::format("{}.Singularity(serial_a={}, serial_b={}, parallel={}, condition={})",
                           name, s.serial_a, s.serial_b, s.parallel, s.condition);
      });

  five.def(py::init<const Config &>(), py::arg("config"),
           "Kinematics for a linkage; with an invalid config (see is_valid()) every solver "
           "returns None.")
      .def(
          "config", [](const FB &f) { return f.config(); }, "The configuration.")
      .def("is_valid", &FB::is_valid,
           "Whether the configuration is usable: the lengths finite and > 0, the pivots and the "
           "tool finite, the pivots apart and close enough for the arms to meet, the knee ranges "
           "(if any) valid.")
      .def(
          "forward", [](const FB &f, const Point<T> &q) { return f.forward(to_vector(q)); },
          py::arg("q"),
          "The pose at the joint angles q = (q_a, q_b), rad; None when the distal links cannot "
          "meet there or the pose is not in the configured assembly. A pose outside the knee "
          "ranges is returned (see within_knee_ranges()).")
      .def(
          "inverse", [](const FB &f, const Point<T> &tool) { return f.inverse(to_vector(tool)); },
          py::arg("tool"),
          "The pose that puts the tool at (u, v) in the configured assembly with the knees inside "
          "their ranges (joint angles in [-pi, pi]), or None. forward(pose.q) gives the same "
          "pose back.")
      .def(
          "inverse_all",
          [](const FB &f, const Point<T> &tool) {
            const auto all = f.inverse_all(to_vector(tool));
            return std::vector<Solution>(all.begin(), all.end());
          },
          py::arg("tool"),
          "Every assembly that puts the tool at (u, v), labelled (up to four; empty when out of "
          "reach). At the reach boundary a straight knee's two bends coincide and the pose is "
          "listed once, with the configured bend.")
      .def("within_knee_ranges", &FB::within_knee_ranges, py::arg("pose"), py::arg("margin") = T{0},
           "Whether a pose's knees are inside the configured ranges (True for a knee with no "
           "range); margin (rad) is how far past a stop still counts, for a measured pose.")
      .def(
          "jacobian",
          [](const FB &f, const Point<T> &q) { return to_rows(f.jacobian(to_vector(q))); },
          py::arg("q"),
          "J as rows ((du/dq_a, du/dq_b), (dv/dq_a, dv/dq_b)), so d(tool) = J d(q); None where "
          "forward(q) has no pose or the distal links line up.")
      .def(
          "jacobian", [](const FB &f, const Pose &pose) { return to_rows(f.jacobian(pose)); },
          py::arg("pose"), "jacobian() at a pose, without solving forward() again.")
      .def(
          "inverse_jacobian",
          [](const FB &f, const Point<T> &q) { return to_rows(f.inverse_jacobian(to_vector(q))); },
          py::arg("q"),
          "K as rows ((dq_a/du, dq_a/dv), (dq_b/du, dq_b/dv)), so d(q) = K d(tool): the joint "
          "speeds for a tool velocity. None where forward(q) has no pose or an arm is straight or "
          "folded.")
      .def(
          "inverse_jacobian",
          [](const FB &f, const Pose &pose) { return to_rows(f.inverse_jacobian(pose)); },
          py::arg("pose"), "inverse_jacobian() at a pose, without solving forward() again.")
      .def(
          "joint_torques",
          [](const FB &f, const Point<T> &q, const Point<T> &force) {
            return to_optional_point(f.joint_torques(to_vector(q), to_vector(force)));
          },
          py::arg("q"), py::arg("force"),
          "The joint torques (tau_a, tau_b), counter-clockwise positive, that make the tool push "
          "with a force (tau = J^T F). To hold a weight m g pulling -v, pass force = (0, m g). "
          "None where jacobian() has none.")
      .def(
          "joint_torques",
          [](const FB &f, const Pose &pose, const Point<T> &force) {
            return to_optional_point(f.joint_torques(pose, to_vector(force)));
          },
          py::arg("pose"), py::arg("force"),
          "joint_torques() at a pose, without solving forward() again.")
      .def(
          "singularity", [](const FB &f, const Point<T> &q) { return f.singularity(to_vector(q)); },
          py::arg("q"),
          "How close the pose at q is to a singularity; None when forward(q) has none.")
      .def(
          "singularity", [](const FB &f, const Pose &pose) { return f.singularity(pose); },
          py::arg("pose"), "How close a pose is to a singularity.")
      .def("matches", &FB::matches, py::arg("pose"),
           "Whether a pose is one this machine can be in: its points where its joint angles and "
           "the links put them, in the configured assembly.");
}

template <typename T> void bind_four_bar(py::module &m, const char *name, const char *doc) {
  using FB = espp::FourBar<T>;
  using Config = typename FB::Config;
  using Pose = typename FB::Pose;
  using Singularity = typename FB::Singularity;
  using Side = espp::linkage::Side;
  using Link = espp::linkage::Link;
  using Range = espp::linkage::AngleRange<T>;

  py::class_<FB> four(m, name, doc);

  py::class_<Config> config(four, "Config",
                            "The linkage's geometry and the assembly it is built in.");
  config.def(py::init([](const Point<T> &pivot_a, const Point<T> &pivot_b, T crank, T coupler,
                         T rocker, Side closure, Link tool_link, const Point<T> &tool,
                         const Point<T> &parallel_offset, const std::optional<Range> &travel) {
               Config c;
               c.pivot_a = to_vector(pivot_a);
               c.pivot_b = to_vector(pivot_b);
               c.crank = crank;
               c.coupler = coupler;
               c.rocker = rocker;
               c.closure = closure;
               c.tool_link = tool_link;
               c.tool = to_vector(tool);
               c.parallel_offset = to_vector(parallel_offset);
               c.travel = travel;
               return c;
             }),
             py::kw_only(), py::arg("pivot_a") = Point<T>{0, 0},
             py::arg("pivot_b") = Point<T>{0, 0}, py::arg("crank") = T{0},
             py::arg("coupler") = T{0}, py::arg("rocker") = T{0},
             py::arg("closure") = Config{}.closure, py::arg("tool_link") = Config{}.tool_link,
             py::arg("tool") = Point<T>{0, 0}, py::arg("parallel_offset") = Point<T>{0, 0},
             py::arg("travel") = std::optional<Range>{});
  add_copy(config);
  config.def_static(
      "from_points",
      [](const Point<T> &pivot_a, const Point<T> &pivot_b, const Point<T> &crank_pin,
         const Point<T> &joint, const Point<T> &tool_pin, Link tool_link,
         const std::optional<Point<T>> &tool) {
        typename FB::Points p{.pivot_a = to_vector(pivot_a),
                              .pivot_b = to_vector(pivot_b),
                              .crank_pin = to_vector(crank_pin),
                              .joint = to_vector(joint),
                              .tool_pin = to_vector(tool_pin),
                              .tool_link = tool_link};
        if (tool)
          p.tool = to_vector(*tool);
        return Config::from_points(p);
      },
      py::kw_only(), py::arg("pivot_a"), py::arg("pivot_b"), py::arg("crank_pin"), py::arg("joint"),
      py::arg("tool_pin"), py::arg("tool_link") = Link::Rocker,
      py::arg("tool") = std::optional<Point<T>>{},
      "The configuration of a linkage drawn in one pose: its joints there, (u, v). tool_pin is "
      "the point of tool_link that carries the tool; tool is the tool, when a parallel link holds "
      "it off that pin. Set travel separately.");
  config
      .def_static(
          "parallelogram",
          [](const Point<T> &pivot_a, const Point<T> &pivot_b, T arm, const Point<T> &tool,
             Link tool_link) {
            return Config::parallelogram(to_vector(pivot_a), to_vector(pivot_b), arm,
                                         to_vector(tool), tool_link);
          },
          py::kw_only(), py::arg("pivot_a"), py::arg("pivot_b"), py::arg("arm"),
          py::arg("tool") = Point<T>{0, 0}, py::arg("tool_link") = Link::Coupler,
          "A parallelogram: crank and rocker are arm long, the coupler keeps the direction of "
          "pivot A -> pivot B, and it stays one all the way round. Set travel separately.")
      .def("opposite_links_equal", &Config::opposite_links_equal,
           "Whether opposite links are equal, to about a millionth of the linkage's size: a "
           "parallelogram (closure Left) or its crossed form (Right).");
  POINT_PROPERTY(config, Config, pivot_a, "the crank's fixed, driven pivot, (u, v)");
  POINT_PROPERTY(config, Config, pivot_b, "the rocker's fixed pivot, (u, v)");
  config.def_readwrite("crank", &Config::crank, "pivot A to the crank's pin (> 0)")
      .def_readwrite("coupler", &Config::coupler, "the crank's pin to the joint (> 0)")
      .def_readwrite("rocker", &Config::rocker, "pivot B to the joint (> 0)")
      .def_readwrite("closure", &Config::closure,
                     "the side of the line crank pin -> pivot B the joint is on (with opposite "
                     "links equal: Left the parallelogram, Right the crossed form)")
      .def_readwrite("tool_link", &Config::tool_link, "the link the tool is rigid with");
  POINT_PROPERTY(config, Config, tool,
                 "the tool from the joint, rigid with tool_link: x along the link (away from its "
                 "other end), y 90 degrees counter-clockwise of it; (0, 0) puts it on the joint");
  POINT_PROPERTY(config, Config, parallel_offset,
                 "added to the tool in the plane, whatever the pose: the tool on a part a "
                 "parallel link keeps at a fixed angle");
  config
      .def_readwrite("travel", &Config::travel,
                     "the crank's travel, modulo 2 pi; None for all of it")
      .def("__repr__", [name](const Config &c) {
        return fmt::format("{}.Config(pivot_a=({}, {}), pivot_b=({}, {}), crank={}, coupler={}, "
                           "rocker={}, closure={}, tool_link={}, tool=({}, {}), "
                           "parallel_offset=({}, {}))",
                           name, c.pivot_a.x(), c.pivot_a.y(), c.pivot_b.x(), c.pivot_b.y(),
                           c.crank, c.coupler, c.rocker, side_name(c.closure),
                           link_name(c.tool_link), c.tool.x(), c.tool.y(), c.parallel_offset.x(),
                           c.parallel_offset.y());
      });

  py::class_<Pose> pose(four, "Pose", "Every point of the linkage in one pose.");
  pose.def(py::init<>());
  add_copy(pose);
  pose.def_readwrite("q", &Pose::q, "the crank angle, rad");
  POINT_PROPERTY(pose, Pose, crank_pin, "where the crank meets the coupler, (u, v)");
  POINT_PROPERTY(pose, Pose, joint, "where the coupler meets the rocker, (u, v)");
  POINT_PROPERTY(pose, Pose, tool, "the tool, (u, v)");
  pose.def_readwrite("coupler_angle", &Pose::coupler_angle,
                     "direction from the crank's pin to the joint, rad in [-pi, pi]")
      .def_readwrite("rocker_angle", &Pose::rocker_angle,
                     "direction from pivot B to the joint, rad in [-pi, pi]")
      .def("__repr__", [name](const Pose &p) {
        return fmt::format("{}.Pose(q={}, tool=({}, {}), crank_pin=({}, {}), joint=({}, {}))", name,
                           p.q, p.tool.x(), p.tool.y(), p.crank_pin.x(), p.crank_pin.y(),
                           p.joint.x(), p.joint.y());
      });

  py::class_<Singularity>(four, "Singularity", "How close a pose is to a singularity.")
      .def(py::init<>())
      .def_readwrite("transmission", &Singularity::transmission,
                     "|sin| of the angle between the coupler and the rocker (0: a dead point, the "
                     "end of the crank's travel)")
      .def_readwrite("toggle", &Singularity::toggle,
                     "|sin| of the angle between the crank and the coupler (0: the rocker stops "
                     "and turns back, and a load on it needs no torque)")
      .def("is_singular", &Singularity::is_singular, py::arg("tolerance"),
           "Whether either is within tolerance of 0.")
      .def("__repr__", [name](const Singularity &s) {
        return fmt::format("{}.Singularity(transmission={}, toggle={})", name, s.transmission,
                           s.toggle);
      });

  four.def(py::init<const Config &>(), py::arg("config"),
           "Kinematics for a linkage; with an invalid config (see is_valid()) every solver "
           "returns None.")
      .def(
          "config", [](const FB &f) { return f.config(); }, "The configuration.")
      .def("is_valid", &FB::is_valid,
           "Whether the configuration is usable: the lengths finite and > 0, the points finite, "
           "the pivots apart, the links able to close at some crank angle, the travel (if any) "
           "valid.")
      .def("forward", &FB::forward, py::arg("q"),
           "The pose at a crank angle, rad; None when the links cannot close there. A pose outside "
           "the travel is returned (see within_travel()).")
      .def(
          "inverse",
          [](const FB &f, const Point<T> &axis, T value) {
            return f.inverse(to_vector(axis), value);
          },
          py::arg("axis"), py::arg("value"),
          "The pose in the travel whose tool is at value along axis: axis (0, 1) for its height. "
          "None when there is none, or more than one (see inverse_all()).")
      .def(
          "inverse_all",
          [](const FB &f, const Point<T> &axis, T value) {
            const auto all = f.inverse_all(to_vector(axis), value);
            return std::vector<Pose>(all.begin(), all.end());
          },
          py::arg("axis"), py::arg("value"),
          "Every pose in the travel whose tool is at value along axis, by crank angle.")
      .def("within_travel", &FB::within_travel, py::arg("pose"), py::arg("margin") = T{0},
           "Whether a pose's crank is inside the travel (True with none); margin (rad) is how far "
           "past a stop still counts, for a measured pose.")
      .def(
          "jacobian", [](const FB &f, T q) { return to_optional_point(f.jacobian(q)); },
          py::arg("q"),
          "(du/dq, dv/dq): the tool's velocity per rad/s of the crank; None where forward(q) has "
          "no pose or at a dead point.")
      .def(
          "jacobian",
          [](const FB &f, const Pose &pose) { return to_optional_point(f.jacobian(pose)); },
          py::arg("pose"), "jacobian() at a pose, without solving forward() again.")
      .def(
          "joint_torque",
          [](const FB &f, T q, const Point<T> &force) {
            return f.joint_torque(q, to_vector(force));
          },
          py::arg("q"), py::arg("force"),
          "The crank torque, counter-clockwise positive, that makes the tool push with a force. To "
          "hold a weight m g pulling -v, pass force = (0, m g). None where jacobian() has none.")
      .def(
          "joint_torque",
          [](const FB &f, const Pose &pose, const Point<T> &force) {
            return f.joint_torque(pose, to_vector(force));
          },
          py::arg("pose"), py::arg("force"),
          "joint_torque() at a pose, without solving forward() again.")
      .def(
          "singularity", [](const FB &f, T q) { return f.singularity(q); }, py::arg("q"),
          "How close the pose at q is to a singularity; None when forward(q) has none.")
      .def(
          "singularity", [](const FB &f, const Pose &pose) { return f.singularity(pose); },
          py::arg("pose"), "How close a pose is to a singularity.")
      .def("matches", &FB::matches, py::arg("pose"),
           "Whether a pose is one this machine can be in: its points where its joint angles and "
           "the links put them, in the configured assembly.");
}

template <typename T> void bind_joint_map(py::module &m, const char *name, const char *doc) {
  using Map = espp::JointMap<T>;
  py::class_<Map> map(m, name, doc);
  add_copy(map);
  map.def(py::init([](T offset, T gear, bool invert, T wrap_center, T min, T max) {
            return Map{offset, gear, invert, wrap_center, min, max};
          }),
          py::kw_only(), py::arg("offset") = Map{}.offset, py::arg("gear") = Map{}.gear,
          py::arg("invert") = Map{}.invert, py::arg("wrap_center") = Map{}.wrap_center,
          py::arg("min") = Map{}.min, py::arg("max") = Map{}.max)
      .def_readwrite("offset", &Map::offset, "the link angle when the motor reads 0, rad")
      .def_readwrite("gear", &Map::gear, "motor turns per link turn (> 0)")
      .def_readwrite("invert", &Map::invert,
                     "the motor's positive direction turns the link clockwise")
      .def_readwrite("wrap_center", &Map::wrap_center,
                     "mid-travel, rad: link angles are taken within pi of it")
      .def_readwrite("min", &Map::min, "the link's lowest angle, rad (wrap_center - pi or more)")
      .def_readwrite("max", &Map::max, "the link's highest angle, rad (wrap_center + pi or less)")
      .def("is_valid", &Map::is_valid,
           "Every value finite, gear > 0, and wrap_center - pi <= min <= wrap_center <= max <= "
           "wrap_center + pi.")
      .def("to_link", &Map::to_link, py::arg("motor"),
           "The link angle for a motor angle (rad, multiturn, at the motor's shaft); not wrapped.")
      .def("unwrap", &Map::unwrap, py::arg("link"), "A link angle taken within pi of wrap_center.")
      .def("to_motor", &Map::to_motor, py::arg("link"),
           "The motor angle for a link angle (any number of turns: it is unwrapped first).")
      .def("to_link_velocity", &Map::to_link_velocity, py::arg("motor"),
           "The link's speed for a motor's, rad/s.")
      .def("to_motor_velocity", &Map::to_motor_velocity, py::arg("link"),
           "The motor's speed for a link's, rad/s.")
      .def("to_link_torque", &Map::to_link_torque, py::arg("motor"),
           "The torque at the link for a motor's (N m), through a gearbox with no losses.")
      .def("to_motor_torque", &Map::to_motor_torque, py::arg("link"),
           "The motor torque that puts a torque on the link (N m), through a gearbox with no "
           "losses.")
      .def("contains", &Map::contains, py::arg("link"), py::arg("margin") = T{0},
           "Whether a link angle (any number of turns) is inside [min, max]; margin (rad) is how "
           "far past either end still counts, for a measured angle.")
      .def("__repr__", [name](const Map &j) {
        return fmt::format("{}(offset={}, gear={}, invert={}, wrap_center={}, min={}, max={})",
                           name, j.offset, j.gear, j.invert ? "True" : "False", j.wrap_center,
                           j.min, j.max);
      });
}

#undef POINT_PROPERTY

} // namespace

void py_init_linkage(py::module &m) {
  auto lm = m.def_submodule("linkage", "Assembly labels and angle ranges of the planar linkages "
                                       "(espp.FiveBar, espp.FourBar).");
  py::enum_<espp::linkage::Bend>(
      lm, "Bend",
      "Which way a knee bends: the link after it turns counter-clockwise "
      "or clockwise from the link before it.")
      .value("Ccw", espp::linkage::Bend::Ccw)
      .value("Cw", espp::linkage::Bend::Cw);
  py::enum_<espp::linkage::Side>(lm, "Side", "The side of a directed line a point is on.")
      .value("Left", espp::linkage::Side::Left)
      .value("Right", espp::linkage::Side::Right);
  py::enum_<espp::linkage::Link>(lm, "Link", "The moving links of a four-bar other than the crank.")
      .value("Coupler", espp::linkage::Link::Coupler)
      .value("Rocker", espp::linkage::Link::Rocker);
  bind_angle_range<double>(lm, "AngleRange",
                           "A range of angles taken modulo 2 pi (a range across +-pi works), in "
                           "double.");
  bind_angle_range<float>(lm, "AngleRangef", "A range of angles taken modulo 2 pi, in float.");

  bind_five_bar<double>(m, "FiveBar",
                        "Kinematics of a planar five-bar linkage, in double: two driven arms whose "
                        "distal links meet at one shared joint, with the tool on arm A's distal "
                        "link. The assembly is configuration, so forward(inverse(p)) is p.");
  bind_five_bar<float>(m, "FiveBarf",
                       "FiveBar in float: the arithmetic a microcontroller runs, to check the "
                       "firmware's rounding.");
  bind_four_bar<double>(m, "FourBar",
                        "Kinematics of a planar four-bar linkage, in double: a driven crank, a "
                        "coupler and a rocker, with the tool on the rocker or the coupler. "
                        "inverse() finds the crank angle for the tool's height, or its position "
                        "along any axis.");
  bind_four_bar<float>(m, "FourBarf",
                       "FourBar in float: the arithmetic a microcontroller runs, to check the "
                       "firmware's rounding.");
  bind_joint_map<double>(m, "JointMap",
                         "How a motor's angle maps to a linkage joint's angle and back, and the "
                         "joint's travel, in double.");
  bind_joint_map<float>(m, "JointMapf", "JointMap in float.");
}
