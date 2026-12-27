// Hand-written pybind11 bindings for the `collision` component: how far apart
// convex shapes are or how deep in each other, in the plane and in space. Kept out of the generated
// pybind_espp.cpp because litgen cannot specialize its templates.
//
// Exposes, in espp.collision:
//   Frame2d, Ball2d, Capsule2d, Box2d, Hull2d, Hint2d, Distance2d   (the plane)
//   Frame3d, Ball3d, Capsule3d, Box3d, Hull3d, Hint3d, Distance3d   (space)
//   the same with f for d: in float, with the rounding of a microcontroller
//   Contact2d, Contacts2d and so on
//   Known, distance(), signed_distance(), are_apart(), contacts()
//
// Points are (x, y) or (x, y, z) tuples. Shapes and frames cannot be changed once
// made: something that moves gets a new frame. A hint is written, by all of the
// functions.

#include <algorithm>
#include <array>
#include <iterator>
#include <limits>
#include <stdexcept>
#include <string>
#include <tuple>
#include <utility>
#include <variant>
#include <vector>

#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include "format.hpp"

#include "collision.hpp"
#include "collision_contacts.hpp"

namespace py = pybind11;
namespace collision = espp::collision;

namespace {

template <collision::Vector V> struct Python;
template <typename T> struct Python<espp::Vector2d<T>> {
  using Point = std::tuple<T, T>;
  using Vector = espp::Vector2d<T>;
  static Vector from(const Point &p) { return Vector(std::get<0>(p), std::get<1>(p)); }
  static Point to(const Vector &v) { return {v.x(), v.y()}; }
  static std::string text(const Vector &v) { return fmt::format("({}, {})", v.x(), v.y()); }
};
template <typename T> struct Python<espp::Vector3d<T>> {
  using Point = std::tuple<T, T, T>;
  using Vector = espp::Vector3d<T>;
  static Vector from(const Point &p) {
    return Vector(std::get<0>(p), std::get<1>(p), std::get<2>(p));
  }
  static Point to(const Vector &v) { return {v.x(), v.y(), v.z()}; }
  static std::string text(const Vector &v) {
    return fmt::format("({}, {}, {})", v.x(), v.y(), v.z());
  }
};

// copy.copy / copy.deepcopy of a plain value type.
template <typename V> void add_copy(py::class_<V> &c) {
  c.def("__copy__", [](const V &v) { return v; })
      .def(
          "__deepcopy__", [](const V &v, py::dict) { return v; }, py::arg("memo"));
}

const char *name_of(const collision::Known &known) {
  switch (known) {
  case collision::Known::Exactly:
    return "Known.Exactly";
  case collision::Known::AtLeast:
    return "Known.AtLeast";
  case collision::Known::Overlap:
    return "Known.Overlap";
  default:
    return "Known.Nothing";
  }
}

template <typename T>
void bind_turn(py::class_<collision::Frame<espp::Vector2d<T>>> &frame, const std::string &name) {
  using P = Python<espp::Vector2d<T>>;
  using Frame = collision::Frame<espp::Vector2d<T>>;
  frame
      .def(py::init([](const typename P::Point &origin, T yaw) {
             return Frame::from({std::get<0>(origin), std::get<1>(origin), yaw});
           }),
           py::arg("origin") = typename P::Point{}, py::kw_only(), py::arg("yaw") = T(0),
           "Where the body is, and how far it is turned, rad counter-clockwise.")
      .def_property_readonly(
          "along", [](const Frame &f) { return P::to(f.along); }, "Its x axis, a unit vector")
      .def("__repr__", [name](const Frame &f) {
        return fmt::format("collision.{}({}, yaw={})", name, P::text(f.origin),
                           std::atan2(f.along.y(), f.along.x()));
      });
}
template <typename T>
void bind_turn(py::class_<collision::Frame<espp::Vector3d<T>>> &frame, const std::string &name) {
  using P = Python<espp::Vector3d<T>>;
  using Frame = collision::Frame<espp::Vector3d<T>>;
  using Four = std::tuple<T, T, T, T>;
  frame
      .def(py::init([](const typename P::Point &origin, const Four &rotation) {
             const auto &[w, x, y, z] = rotation;
             const espp::Quaternion<T> q(w, x, y, z);
             if (!(std::abs(q.norm() - 1) < T(1e-3)))
               throw std::invalid_argument("the rotation is not a unit quaternion");
             return Frame::from(P::from(origin), q.normalized());
           }),
           py::arg("origin") = typename P::Point{}, py::kw_only(),
           py::arg("rotation") = Four{T(1), T(0), T(0), T(0)},
           "Where the body is, and how it is turned: a unit quaternion (w, x, y, z).")
      .def_property_readonly(
          "axes",
          [](const Frame &f) {
            return std::make_tuple(P::to(f.axes[0]), P::to(f.axes[1]), P::to(f.axes[2]));
          },
          "Its x, y and z axes: unit vectors")
      .def("__repr__", [name](const Frame &f) {
        return fmt::format("collision.{}({}, axes=({}, {}, {}))", name, P::text(f.origin),
                           P::text(f.axes[0]), P::text(f.axes[1]), P::text(f.axes[2]));
      });
}

template <collision::Vector V> void bind(py::module &m, const std::string &suffix) {
  using T = collision::ScalarOf<V>;
  using P = Python<V>;
  using Point = typename P::Point;
  using Frame = collision::Frame<V>;
  using Ball = collision::Ball<V>;
  using Capsule = collision::Capsule<V>;
  using Box = collision::Box<V>;
  using Hull = collision::Hull<V>;
  using Hint = collision::Hint<V>;
  using Distance = collision::Distance<V>;
  using AnyShape = std::variant<const Ball *, const Capsule *, const Box *, const Hull *>;
  const auto name = [&](const char *what) { return what + suffix; };

  py::class_<Frame> frame(m, name("Frame").c_str(), "Where a body is, and which way it is turned.");
  add_copy(frame);
  bind_turn(frame, name("Frame"));
  frame
      .def_property_readonly(
          "origin", [](const Frame &f) { return P::to(f.origin); }, "Its origin")
      .def(
          "to_world", [](const Frame &f, const Point &p) { return P::to(f.to_world(P::from(p))); },
          py::arg("point"), "A point of the body, in the world.")
      .def(
          "to_body", [](const Frame &f, const Point &p) { return P::to(f.to_body(P::from(p))); },
          py::arg("point"), "A point in the world, in the body's frame.")
      .def("compose", &Frame::compose, py::arg("inner"),
           "A frame given in this one's, in the world: a body that is fixed to another.")
      .def("seen_from", &Frame::seen_from, py::arg("other"),
           "This frame, as it is seen from another one.");

  py::class_<Ball> ball(m, name("Ball").c_str(),
                        "A circle in the plane, a sphere in space; with no radius, a point.");
  add_copy(ball);
  ball.def(py::init([](const Point &center, T radius) {
             return Ball{P::from(center), radius};
           }),
           py::arg("center") = Point{}, py::kw_only(), py::arg("radius") = T(0))
      .def_property_readonly(
          "center", [](const Ball &b) { return P::to(b.center); }, "In the body's frame")
      .def_readonly("radius", &Ball::radius)
      .def("__repr__", [n = name("Ball")](const Ball &b) {
        return fmt::format("collision.{}({}, radius={})", n, P::text(b.center), b.radius);
      });

  py::class_<Capsule> capsule(m, name("Capsule").c_str(),
                              "All that is within a radius of a line: a bar with round ends.");
  add_copy(capsule);
  capsule
      .def(py::init([](const Point &start, const Point &end, T radius) {
             return Capsule{P::from(start), P::from(end), radius};
           }),
           py::arg("start"), py::arg("end"), py::kw_only(), py::arg("radius") = T(0))
      .def_property_readonly(
          "start", [](const Capsule &c) { return P::to(c.from); },
          "One end of the line, in the body's frame")
      .def_property_readonly(
          "end", [](const Capsule &c) { return P::to(c.to); }, "The other end")
      .def_readonly("radius", &Capsule::radius)
      .def("__repr__", [n = name("Capsule")](const Capsule &c) {
        return fmt::format("collision.{}({}, {}, radius={})", n, P::text(c.from), P::text(c.to),
                           c.radius);
      });

  py::class_<Box> box(m, name("Box").c_str(),
                      "A rectangle in the plane, a box in space, its sides along the body's axes.");
  add_copy(box);
  box.def(py::init([](const Point &half, const Point &center, T radius) {
            return Box{.half = P::from(half), .center = P::from(center), .radius = radius};
          }),
          py::arg("half"), py::kw_only(), py::arg("center") = Point{}, py::arg("radius") = T(0),
          "half: half of its size along each axis. radius: added all round.")
      .def_property_readonly(
          "half", [](const Box &b) { return P::to(b.half); }, "Half of its size along each axis")
      .def_property_readonly(
          "center", [](const Box &b) { return P::to(b.center); }, "In the body's frame")
      .def_readonly("radius", &Box::radius, "Added all round")
      .def("__repr__", [n = name("Box")](const Box &b) {
        return fmt::format("collision.{}({}, center={}, radius={})", n, P::text(b.half),
                           P::text(b.center), b.radius);
      });

  py::class_<Hull> hull(m, name("Hull").c_str(),
                        "The convex hull of a few points, in any order: a polygon in the plane, a "
                        "polyhedron in space.");
  add_copy(hull);
  hull.def(py::init([](const std::vector<Point> &points, T radius) {
             if (points.empty())
               throw std::invalid_argument("a hull needs a point at least");
             Hull made{.radius = radius};
             std::transform(points.begin(), points.end(), std::back_inserter(made.points), P::from);
             return made;
           }),
           py::arg("points"), py::kw_only(), py::arg("radius") = T(0),
           "points: in the body's frame, one at least. radius: added all round.")
      .def_property_readonly(
          "points",
          [](const Hull &h) {
            std::vector<Point> points;
            std::transform(h.points.begin(), h.points.end(), std::back_inserter(points), P::to);
            return points;
          },
          "The points, in the body's frame (a copy)")
      .def_readonly("radius", &Hull::radius, "Added all round")
      .def("__repr__", [n = name("Hull")](const Hull &h) {
        return fmt::format("collision.{}(<{} points>, radius={})", n, h.points.size(), h.radius);
      });

  py::class_<Hint> hint(m, name("Hint").c_str(),
                        "The direction in which two shapes were apart the last time. Keep one for "
                        "each pair, and give it to distance() or are_apart() again.");
  add_copy(hint);
  hint.def(py::init([](const Point &direction) { return Hint{P::from(direction)}; }),
           py::arg("direction") = Point{})
      .def_property_readonly(
          "direction", [](const Hint &h) { return P::to(h.direction); },
          "In the world; zero for none")
      .def("__repr__", [n = name("Hint")](const Hint &h) {
        return fmt::format("collision.{}({})", n, P::text(h.direction));
      });

  py::class_<Distance> found(m, name("Distance").c_str(), "How far apart two shapes are.");
  add_copy(found);
  found.def_readonly("known", &Distance::known, "What the distance is worth")
      .def_readonly(
          "distance", &Distance::distance,
          "Between their surfaces, and never more than it is; minus infinity when nothing is known")
      .def_property_readonly(
          "normal", [](const Distance &d) { return P::to(d.normal); },
          "From the first shape to the second, a unit vector")
      .def_property_readonly(
          "on_a", [](const Distance &d) { return P::to(d.on_a); },
          "The nearest point of the first shape, with Known.Exactly; when they overlap, the one "
          "that is furthest in the second")
      .def_property_readonly(
          "on_b", [](const Distance &d) { return P::to(d.on_b); }, "And of the second")
      .def_readonly("steps", &Distance::steps, "How many steps that took")
      .def("__repr__", [n = name("Distance")](const Distance &d) {
        return fmt::format("<collision.{}: {}, {}>", n, name_of(d.known), d.distance);
      });

  m.def(
      "distance",
      [](const AnyShape &a, const Frame &frame_a, const AnyShape &b, const Frame &frame_b, T enough,
         T tolerance, Hint *hint) {
        Hint none;
        return std::visit(
            [&](const auto *one, const auto *other) {
              return collision::distance(*one, frame_a, *other, frame_b,
                                         {.enough = enough, .tolerance = tolerance},
                                         hint != nullptr ? *hint : none);
            },
            a, b);
      },
      py::arg("a").none(false), py::arg("frame_a"), py::arg("b").none(false), py::arg("frame_b"),
      py::kw_only(), py::arg("enough") = std::numeric_limits<T>::infinity(),
      py::arg("tolerance") = T(0), py::arg("hint") = static_cast<Hint *>(nullptr),
      "How far apart two convex shapes are. Further than `enough` they need not be measured.");
  m.def(
      "signed_distance",
      [](const AnyShape &a, const Frame &frame_a, const AnyShape &b, const Frame &frame_b, T enough,
         T tolerance, Hint *hint) {
        Hint none;
        return std::visit(
            [&](const auto *one, const auto *other) {
              return collision::signed_distance(*one, frame_a, *other, frame_b,
                                                {.enough = enough, .tolerance = tolerance},
                                                hint != nullptr ? *hint : none);
            },
            a, b);
      },
      py::arg("a").none(false), py::arg("frame_a"), py::arg("b").none(false), py::arg("frame_b"),
      py::kw_only(), py::arg("enough") = std::numeric_limits<T>::infinity(),
      py::arg("tolerance") = T(0), py::arg("hint") = static_cast<Hint *>(nullptr),
      "As distance(), and when they overlap how deep, as a distance below 0: to move the second "
      "one "
      "by -distance along the normal takes them apart.");
  m.def(
      "are_apart",
      [](const AnyShape &a, const Frame &frame_a, const AnyShape &b, const Frame &frame_b, T keep,
         Hint *hint) {
        Hint none;
        return std::visit(
            [&](const auto *one, const auto *other) {
              return collision::are_apart(*one, frame_a, *other, frame_b, keep,
                                          hint != nullptr ? *hint : none);
            },
            a, b);
      },
      py::arg("a").none(false), py::arg("frame_a"), py::arg("b").none(false), py::arg("frame_b"),
      py::arg("keep") = T(0), py::kw_only(), py::arg("hint") = static_cast<Hint *>(nullptr),
      "Whether two convex shapes are `keep` apart or further.");

  using Contact = collision::Contact<V>;
  using Contacts = collision::Contacts<V>;
  py::class_<Contact> contact(m, name("Contact").c_str(), "A place where two shapes touch.");
  add_copy(contact);
  contact
      .def_property_readonly(
          "position", [](const Contact &c) { return P::to(c.position); },
          "In the world, half way between the two surfaces")
      .def_readonly(
          "distance", &Contact::distance,
          "How far they are apart there, along the normal; below 0 that deep in each other")
      .def("__repr__", [n = name("Contact")](const Contact &c) {
        return fmt::format("<collision.{}: {} at {}>", n, c.distance, P::text(c.position));
      });
  py::class_<Contacts> places(
      m, name("Contacts").c_str(),
      "Where two shapes touch: a crate on a floor does at its four corners.");
  add_copy(places);
  places.def_readonly("known", &Contacts::known, "What is known of them, as for a distance")
      .def_property_readonly(
          "normal", [](const Contacts &c) { return P::to(c.normal); },
          "From the first shape to the second, a unit vector")
      .def_property_readonly(
          "contacts", [](const Contacts &c) { return std::vector<Contact>(c.begin(), c.end()); },
          "The places; the first of them is the deepest")
      .def("__len__", [](const Contacts &c) { return c.count; })
      .def(
          "__iter__",
          [](const Contacts &c) {
            return py::make_iterator<py::return_value_policy::copy>(c.begin(), c.end());
          },
          py::keep_alive<0, 1>())
      .def("__repr__", [n = name("Contacts")](const Contacts &c) {
        return fmt::format("<collision.{}: {} places>", n, c.count);
      });
  m.def(
      "contacts",
      [](const AnyShape &a, const Frame &frame_a, const AnyShape &b, const Frame &frame_b, T within,
         Hint *hint) {
        Hint none;
        return std::visit(
            [&](const auto *one, const auto *other) {
              return collision::contacts(*one, frame_a, *other, frame_b, within,
                                         hint != nullptr ? *hint : none);
            },
            a, b);
      },
      py::arg("a").none(false), py::arg("frame_a"), py::arg("b").none(false), py::arg("frame_b"),
      py::kw_only(), py::arg("within") = T(0), py::arg("hint") = static_cast<Hint *>(nullptr),
      "All the places where two convex shapes touch, up to two in the plane and four in space, for "
      "a "
      "simulation that pushes them apart. within: how near to each other they touch already.");
}
} // namespace

void py_init_collision(py::module &m) {
  py::module c = m.def_submodule("collision", "Convex shapes, in the plane and in space, and how "
                                              "far apart they are or how deep in each other.");
  py::enum_<collision::Known>(c, "Known", "What a distance is worth.")
      .value("Nothing", collision::Known::Nothing, "Something is not finite, or has no size")
      .value("Exactly", collision::Known::Exactly, "They are that far apart, but for rounding")
      .value("AtLeast", collision::Known::AtLeast, "They are that far apart or further")
      .value("Overlap", collision::Known::Overlap,
             "Their cores overlap; how deep signed_distance() tells");
  bind<espp::Vector2d<double>>(c, "2d");
  bind<espp::Vector3d<double>>(c, "3d");
  bind<espp::Vector2d<float>>(c, "2f");
  bind<espp::Vector3d<float>>(c, "3f");
}
