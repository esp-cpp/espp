// Hand-written pybind11 bindings for the `linkage` component's Workspace: the
// poses a machine built on a FiveBar or a FourBar may take. Kept out of the
// generated pybind_espp.cpp for the reasons in linkage_bindings.cpp, which
// registers the linkages themselves.
//
// Exposes:
//   espp.FiveBarWorkspace, espp.FourBarWorkspace (double)
//   espp.FiveBarWorkspacef, espp.FourBarWorkspacef (float)
//   espp.linkage.Point, Body, Reason
//   espp.linkage.Frame, Part, gap()            (double; Framef, Partf in float)
//   espp.linkage.JointRange, JointRegion, PointRegion, PointSide, Clearance,
//   Conditioning, HoldingTorque                (double; the same with an f in float)
//
// A limit's rule is one of those, or a python function of the pose.

#include <algorithm>
#include <iterator>
#include <optional>
#include <string>
#include <utility>
#include <variant>
#include <vector>

#include <pybind11/functional.h>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include "format.hpp"

#include "workspace.hpp"

namespace py = pybind11;

namespace {

template <typename T> using Pair = std::pair<T, T>;

template <typename T> espp::Vector2d<T> to_vector(const Pair<T> &p) {
  return espp::Vector2d<T>(p.first, p.second);
}
template <typename T> Pair<T> to_pair(const espp::Vector2d<T> &v) { return {v.x(), v.y()}; }

template <typename T>
std::vector<espp::Vector2d<T>> to_outline(const std::vector<Pair<T>> &points) {
  std::vector<espp::Vector2d<T>> out;
  out.reserve(points.size());
  std::transform(points.begin(), points.end(), std::back_inserter(out), to_vector<T>);
  return out;
}
template <typename T> std::vector<Pair<T>> to_pairs(const std::vector<espp::Vector2d<T>> &outline) {
  std::vector<Pair<T>> out;
  out.reserve(outline.size());
  std::transform(outline.begin(), outline.end(), std::back_inserter(out), to_pair<T>);
  return out;
}

// copy.copy / copy.deepcopy of a plain value type.
template <typename V, typename... Extra> void add_copy(py::class_<V, Extra...> &c) {
  c.def("__copy__", [](const V &v) { return v; })
      .def(
          "__deepcopy__", [](const V &v, py::dict) { return v; }, py::arg("memo"));
}

// An outline member as a read / write property of (x, y) tuples.
template <typename V, typename T>
void add_outline(py::class_<V> &c, std::vector<espp::Vector2d<T>> V::*member, const char *doc) {
  c.def_property(
      "outline", [member](const V &v) { return to_pairs(v.*member); },
      [member](V &v, const std::vector<Pair<T>> &points) { v.*member = to_outline(points); }, doc);
}

template <typename T> void bind_parts(py::module &lm, const std::string &suffix) {
  using Frame = espp::linkage::Frame<T>;
  using Part = espp::linkage::Part<T>;
  using espp::linkage::Body;
  static const std::string frame_name = "Frame" + suffix, part_name = "Part" + suffix;

  py::class_<Frame> frame(lm, frame_name.c_str(), "Where a body is in the linkage's plane.");
  add_copy(frame);
  frame
      .def(py::init([](const Pair<T> &origin, const Pair<T> &along) {
             return Frame{.origin = to_vector(origin), .along = to_vector(along)};
           }),
           py::kw_only(), py::arg("origin") = Pair<T>{0, 0}, py::arg("along") = Pair<T>{1, 0})
      .def_property(
          "origin", [](const Frame &f) { return to_pair(f.origin); },
          [](Frame &f, const Pair<T> &p) { f.origin = to_vector(p); }, "its origin, (u, v)")
      .def_property(
          "along", [](const Frame &f) { return to_pair(f.along); },
          [](Frame &f, const Pair<T> &p) { f.along = to_vector(p); },
          "its x axis, a unit vector (y is a quarter turn on)")
      .def(
          "to_plane",
          [](const Frame &f, const Pair<T> &p) { return to_pair(f.to_plane(to_vector(p))); },
          py::arg("point"), "A point of the body, in the plane.")
      .def(
          "to_body",
          [](const Frame &f, const Pair<T> &p) { return to_pair(f.to_body(to_vector(p))); },
          py::arg("point"), "A point of the plane, in the body.")
      .def("__repr__", [](const Frame &f) {
        return fmt::format("linkage.{}(origin=({}, {}), along=({}, {}))", frame_name, f.origin.x(),
                           f.origin.y(), f.along.x(), f.along.y());
      });

  py::class_<Part> part(lm, part_name.c_str(),
                        "The shape of something fixed to a link or to the ground, seen in the "
                        "linkage's plane: one point a pin, two a bar, three or more a closed "
                        "outline, convex or not, with radius added all round.");
  add_copy(part);
  add_outline<Part, T>(part, &Part::outline, "corners in its body's frame, (x, y)");
  part.def(py::init([](Body body, const std::vector<Pair<T>> &outline, T radius) {
             return Part{.body = body, .outline = to_outline(outline), .radius = radius};
           }),
           py::kw_only(), py::arg("body") = Body::Ground,
           py::arg("outline") = std::vector<Pair<T>>{}, py::arg("radius") = T{0})
      .def_readwrite("body", &Part::body, "what it is fixed to")
      .def_readwrite("radius", &Part::radius, "added all round, >= 0")
      .def("is_valid", &Part::is_valid,
           "Finite, with at least one point; an outline of three or more encloses an area.")
      .def_static(
          "from_drawing",
          [](Body body, const Frame &at, const std::vector<Pair<T>> &drawn, T radius) {
            return Part::from_drawing(body, at, to_outline(drawn), radius);
          },
          py::arg("body"), py::arg("frame"), py::arg("drawn"), py::arg("radius") = T{0},
          "A part given as drawn in one pose of the machine: frame is where its body is in that "
          "pose (a workspace's frame()), drawn its outline in the plane.")
      .def("__repr__", [](const Part &p) {
        return fmt::format("linkage.{}({} corner{}, radius={})", part_name, p.outline.size(),
                           p.outline.size() == 1 ? "" : "s", p.radius);
      });

  lm.def(
      "gap",
      [](const Part &a, const Frame &frame_a, const Part &b, const Frame &frame_b) {
        if (!a.is_valid() || !b.is_valid())
          throw py::value_error("a part that is not valid has no gap");
        return espp::linkage::gap(a, frame_a, espp::linkage::Bounds<T>::of(a), b, frame_b,
                                  espp::linkage::Bounds<T>::of(b));
      },
      py::arg("a"), py::arg("frame_a"), py::arg("b"), py::arg("frame_b"),
      "The gap between two parts, < 0 when they overlap: by how far, or -inf when there is no "
      "telling which way is out. The parts may belong to different linkages in one plane.");
}

template <typename T> void bind_rules(py::module &lm, const std::string &suffix) {
  using namespace espp::linkage;
  const auto named = [&](const char *name) { return name + suffix; };

  py::class_<JointRange<T>> range(lm, named("JointRange").c_str(),
                                  "A driven joint's travel. Margin: rad.");
  add_copy(range);
  range
      .def(py::init([](size_t joint, const AngleRange<T> &r) {
             return JointRange<T>{.joint = joint, .range = r};
           }),
           py::kw_only(), py::arg("joint") = 0, py::arg("range"))
      .def_readwrite("joint", &JointRange<T>::joint, "0 for q_a (or the crank), 1 for q_b")
      .def_readwrite("range", &JointRange<T>::range, "modulo 2 pi");

  py::class_<JointRegion<T>> joints(lm, named("JointRegion").c_str(),
                                    "The joint angles a five-bar may have together: an outline in "
                                    "the plane of (q_a, q_b). Margin: rad.");
  add_copy(joints);
  add_outline<JointRegion<T>, T>(joints, &JointRegion<T>::outline, "corners (q_a, q_b), rad");
  joints.def(py::init([](const std::vector<Pair<T>> &outline) {
               return JointRegion<T>{.outline = to_outline(outline)};
             }),
             py::kw_only(), py::arg("outline") = std::vector<Pair<T>>{});

  py::class_<PointRegion<T>> point(lm, named("PointRegion").c_str(),
                                   "Where a point of the linkage (the tool) may be, or with "
                                   "keep_out may not: an outline in the plane. Margin: length.");
  add_copy(point);
  add_outline<PointRegion<T>, T>(point, &PointRegion<T>::outline, "corners in the plane, (u, v)");
  point
      .def(py::init([](Point p, const std::vector<Pair<T>> &outline, bool keep_out) {
             return PointRegion<T>{
                 .point = p, .outline = to_outline(outline), .keep_out = keep_out};
           }),
           py::kw_only(), py::arg("point") = Point::Tool,
           py::arg("outline") = std::vector<Pair<T>>{}, py::arg("keep_out") = false)
      .def_readwrite("point", &PointRegion<T>::point, "the point kept in it")
      .def_readwrite("keep_out", &PointRegion<T>::keep_out, "keep the point outside it instead");

  py::class_<PointSide<T>> side(lm, named("PointSide").c_str(),
                                "The side of the line from one point through another that a third "
                                "stays on, for links a pin keeps from passing. Margin: length.");
  add_copy(side);
  side.def(py::init([](Point start, Point end, Point p, Side s) {
             return PointSide<T>{.start = start, .end = end, .point = p, .side = s};
           }),
           py::kw_only(), py::arg("start") = PointSide<T>{}.start,
           py::arg("end") = PointSide<T>{}.end, py::arg("point") = PointSide<T>{}.point,
           py::arg("side") = PointSide<T>{}.side)
      .def_readwrite("start", &PointSide<T>::start, "the line starts here")
      .def_readwrite("end", &PointSide<T>::end, "and goes through here, on past both")
      .def_readwrite("point", &PointSide<T>::point, "the point kept on one side of it")
      .def_readwrite("side", &PointSide<T>::side, "that side, looking from start to end");

  py::class_<Clearance<T>> clearance(lm, named("Clearance").c_str(),
                                     "Two parts that must not touch. Margin: length, the gap "
                                     "between them.");
  add_copy(clearance);
  clearance
      .def(
          py::init([](const Part<T> &a, const Part<T> &b) { return Clearance<T>{.a = a, .b = b}; }),
          py::kw_only(), py::arg("a"), py::arg("b"))
      .def_readwrite("a", &Clearance<T>::a, "one part")
      .def_readwrite("b", &Clearance<T>::b, "the other, on another body");

  py::class_<Conditioning<T>> conditioning(
      lm, named("Conditioning").c_str(),
      "How far to stay from the singular poses, as |sin| of the angle between two links (0 in "
      "line, 1 square). Margin: a sine.");
  add_copy(conditioning);
  conditioning
      .def(py::init([](T holding, T moving) {
             return Conditioning<T>{.holding = holding, .moving = moving};
           }),
           py::kw_only(), py::arg("holding") = T{0}, py::arg("moving") = T{0})
      .def_readwrite("holding", &Conditioning<T>::holding,
                     "at least this between the links that hold the joint: low, a load on the tool "
                     "can move it against the motors")
      .def_readwrite("moving", &Conditioning<T>::moving,
                     "at least this between each driven link and the next: low, a tool speed takes "
                     "a fast motor");

  py::class_<HoldingTorque<T>> torque(lm, named("HoldingTorque").c_str(),
                                      "The joint torques a load may need, held still. Margin: "
                                      "torque.");
  add_copy(torque);
  torque
      .def(py::init([](const Pair<T> &force, const Pair<T> &max) {
             return HoldingTorque<T>{.force = to_vector(force), .max = to_vector(max)};
           }),
           py::kw_only(), py::arg("force") = Pair<T>{0, 0}, py::arg("max") = Pair<T>{0, 0})
      .def_property(
          "force", [](const HoldingTorque<T> &h) { return to_pair(h.force); },
          [](HoldingTorque<T> &h, const Pair<T> &p) { h.force = to_vector(p); },
          "the force the tool applies: to hold a weight m g pulling -v, (0, m g)")
      .def_property(
          "max", [](const HoldingTorque<T> &h) { return to_pair(h.max); },
          [](HoldingTorque<T> &h, const Pair<T> &p) { h.max = to_vector(p); },
          "the most each joint can hold, > 0 (the first for a four-bar's crank)");
}

// A linkage's joint angles in python: a tuple for a five-bar, a number for a four-bar.
template <typename T> Pair<T> joints_out(const espp::Vector2d<T> &q) { return to_pair(q); }
template <std::floating_point T> T joints_out(T q) { return q; }
template <typename T> espp::Vector2d<T> joints_in(const Pair<T> &q) { return to_vector(q); }
template <std::floating_point T> T joints_in(T q) { return q; }

template <typename Linkage> void bind_workspace(py::module &m, const char *name, const char *doc) {
  using Space = espp::Workspace<Linkage>;
  using T = typename Space::Scalar;
  using Pose = typename Space::Pose;
  using Limit = typename Space::Limit;
  using Config = typename Space::Config;
  using Check = typename Space::Check;
  using Move = typename Space::Move;
  using Reason = espp::linkage::Reason;
  using Joints = decltype(joints_out(std::declval<typename Space::Joints>()));
  constexpr bool kFiveBar = std::is_same_v<Joints, Pair<T>>;

  py::class_<Space> space(m, name, doc);

  py::class_<Limit> limit(space, "Limit",
                          "One limit: a rule of espp.linkage, or a function of the pose that "
                          "returns how far inside it is (< 0 outside).");
  add_copy(limit);
  limit
      .def(py::init([](std::string called, typename Space::Rule rule, T keep) {
             return Limit{.name = std::move(called), .rule = std::move(rule), .keep = keep};
           }),
           py::kw_only(), py::arg("name"), py::arg("rule"), py::arg("keep") = T{0})
      .def_readwrite("name", &Limit::name, "what to call it when it refuses")
      .def_readwrite("rule", &Limit::rule, "what it checks")
      .def_readwrite("keep", &Limit::keep,
                     "how far inside to stay, in the rule's unit (the gap to leave)")
      .def("__repr__", [name](const Limit &l) {
        return fmt::format("{}.Limit(name='{}', keep={})", name, l.name, l.keep);
      });

  py::class_<Config> config(space, "Config", "The limits, and how to apply them.");
  add_copy(config);
  config
      .def(py::init([](std::vector<Limit> limits, const Joints &joint_error,
                       const std::optional<Joints> &center, T max_step) {
             Config c;
             c.limits = std::move(limits);
             c.joint_error = joints_in(joint_error);
             if (center)
               c.center = joints_in(*center);
             c.max_step = max_step;
             return c;
           }),
           py::kw_only(), py::arg("limits") = std::vector<Limit>{},
           py::arg("joint_error") = Joints{}, py::arg("center") = std::optional<Joints>{},
           py::arg("max_step") = Config{}.max_step)
      .def_readwrite("limits", &Config::limits,
                     "all of them must hold, checked in this order (assign a list: this is a copy)")
      .def_property(
          "joint_error", [](const Config &c) { return joints_out(c.joint_error); },
          [](Config &c, const Joints &q) { c.joint_error = joints_in(q); },
          "how far each joint's calibration may be out, rad")
      .def_property(
          "center",
          [](const Config &c) {
            return c.center ? std::optional<Joints>(joints_out(*c.center)) : std::nullopt;
          },
          [](Config &c, const std::optional<Joints> &q) {
            c.center.reset();
            if (q)
              c.center = joints_in(*q);
          },
          "the middle of each joint's travel, rad (as JointMap.wrap_center); None to take it "
          "from the limits")
      .def_readwrite("max_step", &Config::max_step,
                     "the most a joint turns between two poses checked on a move, rad");

  py::class_<Check> check(space, "Check", "A pose's answer.");
  check.def(py::init<>(), "A refusal (Reason.Invalid), until a workspace answers.")
      .def_readonly("reason", &Check::reason, "what refused it")
      .def_readonly("limit", &Check::limit, "which of the limits, for Reason.Limit")
      .def_readonly("margin", &Check::margin,
                    "how far outside it is, < 0, in that limit's unit; 0 inside or when not known")
      .def("ok", &Check::ok, "Whether it is allowed.")
      .def("__repr__", [name](const Check &c) {
        return fmt::format("{}.Check(ok={}, reason={}, limit={}, margin={})", name,
                           c.ok() ? "True" : "False", static_cast<int>(c.reason), c.limit,
                           c.margin);
      });

  py::class_<Move> move(space, "Move", "A move's answer.");
  move.def(py::init<>(), "A refusal (Reason.Invalid), until a workspace answers.")
      .def_readonly("check", &Move::check, "whether all of it is allowed, or what stops it")
      .def_readonly("fraction", &Move::fraction, "how far along it is allowed, 0 to 1")
      .def_readonly("pose", &Move::pose, "the pose there")
      .def_readonly("inside", &Move::inside,
                    "whether every pose of it is inside: False for a move that starts outside and "
                    "heads back in")
      .def("ok", &Move::ok, "Whether all of it is allowed.")
      .def("__repr__", [name](const Move &v) {
        return fmt::format("{}.Move(ok={}, fraction={}, inside={})", name,
                           v.ok() ? "True" : "False", v.fraction, v.inside ? "True" : "False");
      });

  space
      .def(py::init<const Linkage &, Config>(), py::arg("linkage"), py::arg("config"),
           "The workspace of a machine; when the limits are not usable (see is_valid()) every "
           "pose is refused.")
      .def_property_readonly("config", &Space::config, "The limits (a copy).",
                             py::return_value_policy::copy)
      .def("is_valid", &Space::is_valid, "Whether the linkage and every limit are usable.")
      .def("check", &Space::check, py::arg("pose"),
           "Whether a pose is in the workspace: ok(), or the first limit it is outside.")
      .def("margin", &Space::margin, py::arg("limit"), py::arg("pose"),
           "How far inside one limit a pose is (its keep taken off, the joint error at its worst), "
           "< 0 outside; nan when there is no such limit.")
      .def("check_move", &Space::check_move, py::arg("start"), py::arg("end"),
           "Check the way between two poses with the joints moving together. A move that starts "
           "outside a limit may go on while it never gets further out.")
      .def(
          "describe", [](const Space &s, const Check &c) { return std::string(s.describe(c)); },
          py::arg("check"), "What an answer says: the limit's name, or what else refused it.")
      .def("frame", &Space::frame, py::arg("pose"), py::arg("body"),
           "Where a body of the linkage is in a pose.");
  if constexpr (kFiveBar) {
    space
        .def(
            "inverse",
            [](const Space &s, const Pair<T> &tool) { return s.inverse(to_vector(tool)); },
            py::arg("tool"),
            "The pose that puts the tool at a position; None when the linkage cannot reach it or "
            "the workspace refuses it.")
        .def(
            "check_line",
            [](const Space &s, const Pose &start, const Pair<T> &end) {
              return s.check_line(start, to_vector(end));
            },
            py::arg("start"), py::arg("end"),
            "Check the way from a pose to a tool position along a straight line.");
  } else {
    space.def(
        "inverse",
        [](const Space &s, const Pair<T> &axis, T value) {
          return s.inverse(to_vector(axis), value);
        },
        py::arg("axis"), py::arg("value"),
        "The pose in the workspace whose tool has a coordinate along an axis; None when there is "
        "none, or more than one.");
  }
  static_assert(std::is_same_v<Reason, typename Space::Reason>);
}

} // namespace

// After py_init_linkage(), which registers the linkages, their poses and the
// espp.linkage submodule.
void py_init_workspace(py::module &m) {
  using espp::linkage::Body;
  using espp::linkage::Point;
  using espp::linkage::Reason;
  py::module lm = m.attr("linkage");
  py::enum_<Point>(lm, "Point", "A point of a linkage.")
      .value("Tool", Point::Tool)
      .value("Joint", Point::Joint)
      .value("PivotA", Point::PivotA)
      .value("PivotB", Point::PivotB)
      .value("KneeA", Point::KneeA)
      .value("KneeB", Point::KneeB)
      .value("CrankPin", Point::CrankPin);
  py::enum_<Body>(lm, "Body",
                  "What a part is fixed to: the ground, a link (its frame starts at the end nearer "
                  "the pivot, x along it), or the tool without turning with it.")
      .value("Ground", Body::Ground)
      .value("Tool", Body::Tool)
      .value("ProximalA", Body::ProximalA)
      .value("DistalA", Body::DistalA)
      .value("ProximalB", Body::ProximalB)
      .value("DistalB", Body::DistalB)
      .value("Crank", Body::Crank)
      .value("Coupler", Body::Coupler)
      .value("Rocker", Body::Rocker);
  py::enum_<Reason>(lm, "Reason", "What refused a pose.")
      .value("Inside", Reason::Inside)
      .value("Invalid", Reason::Invalid)
      .value("NoPose", Reason::NoPose)
      .value("Stops", Reason::Stops)
      .value("Limit", Reason::Limit);
  bind_parts<double>(lm, "");
  bind_parts<float>(lm, "f");
  bind_rules<double>(lm, "");
  bind_rules<float>(lm, "f");

  const char *in_float = "The workspace in float: the arithmetic a microcontroller runs.";
  bind_workspace<espp::FiveBar<double>>(
      m, "FiveBarWorkspace",
      "The poses a machine built on a FiveBar may take: every one inside all of a list of named "
      "limits. It refuses and says which limit, and never clamps.");
  bind_workspace<espp::FiveBar<float>>(m, "FiveBarWorkspacef", in_float);
  bind_workspace<espp::FourBar<double>>(
      m, "FourBarWorkspace",
      "The poses a machine built on a FourBar may take, as FiveBarWorkspace.");
  bind_workspace<espp::FourBar<float>>(m, "FourBarWorkspacef", in_float);
}
