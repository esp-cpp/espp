// Hand-written pybind11 bindings for the planar (2D) math of the `math`
// component -- angle helpers, poses and twists -- and the `drive_kinematics`
// component built on it. Header-only and dependency-free; kept out of the
// generated pybind_espp.cpp (see dispatcher_bindings.cpp) because litgen cannot
// specialize the BasicPose2d / BasicTwist2d / OmniDriveKinematics<N> templates
// or their nested structs.
//
// Exposes, at the top level of `espp`:
//   wrap_angle, wrap_angle_positive, angle_difference, unwrap_angle (double)
//   Pose2d (double), Pose2f (float), Twist2d (float), Twist2f64 (double)
//   DiffDriveKinematics, OmniDriveKinematics3, OmniDriveKinematics4,
//   PlanarOdometry, DiffDriveOdometry
//
// A point or direction is a (x, y) tuple: the generated bindings have no
// Vector2d<double>, and a tuple is what python code (and numpy) passes around.

#include <array>
#include <string>
#include <utility>

#include <pybind11/operators.h>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include "format.hpp"

#include "angle.hpp"
#include "diff_drive_kinematics.hpp"
#include "omni_drive_kinematics.hpp"
#include "planar_odometry.hpp"
#include "pose2d.hpp"
#include "twist2d.hpp"

namespace py = pybind11;

namespace {

template <typename T> using Point = std::pair<T, T>;

template <typename T> espp::Vector2d<T> to_vector(const Point<T> &p) {
  return espp::Vector2d<T>(p.first, p.second);
}
template <typename T> Point<T> to_point(const espp::Vector2d<T> &v) { return {v.x(), v.y()}; }

template <typename T> void bind_twist(py::module &m, const char *name, const char *doc) {
  using Twist = espp::BasicTwist2d<T>;
  py::class_<Twist>(m, name, doc)
      .def(py::init([](T vx, T vy, T wz) {
             return Twist{vx, vy, wz};
           }),
           py::arg("vx") = T{0}, py::arg("vy") = T{0}, py::arg("wz") = T{0})
      .def_readwrite("vx", &Twist::vx, "forward, m/s (or m for a displacement)")
      .def_readwrite("vy", &Twist::vy, "left, m/s (or m)")
      .def_readwrite("wz", &Twist::wz, "counter-clockwise, rad/s (or rad)")
      .def("is_finite", &Twist::is_finite, "Whether every component is finite.")
      .def("is_near", &Twist::is_near, py::arg("other"), py::arg("tolerance"),
           "Whether each component is within tolerance of other's.")
      .def(py::self == py::self)
      .def(py::self != py::self)
      .def(py::self + py::self)
      .def(py::self - py::self)
      .def(-py::self)
      .def(py::self * T())
      .def(
          "__rmul__", [](const Twist &t, T s) { return t * s; }, py::is_operator())
      .def("__copy__", [](const Twist &t) { return t; })
      .def(
          "__deepcopy__", [](const Twist &t, py::dict) { return t; }, py::arg("memo"))
      .def("__repr__", [name](const Twist &t) {
        return fmt::format("{}(vx={}, vy={}, wz={})", name, t.vx, t.vy, t.wz);
      });
}

template <typename T> void bind_pose(py::module &m, const char *name, const char *doc) {
  using Pose = espp::BasicPose2d<T>;
  using Twist = espp::BasicTwist2d<T>;
  py::class_<Pose>(m, name, doc)
      .def(py::init([](T x, T y, T yaw) {
             return Pose{x, y, yaw};
           }),
           py::arg("x") = T{0}, py::arg("y") = T{0}, py::arg("yaw") = T{0},
           "A pose; yaw is kept as given (see wrapped()).")
      .def_readwrite("x", &Pose::x, "m")
      .def_readwrite("y", &Pose::y, "m")
      .def_readwrite("yaw", &Pose::yaw, "rad, counter-clockwise from +x")
      .def_static("identity", &Pose::identity, "The pose at the origin, along +x.")
      .def_static(
          "from_translation",
          [](const Point<T> &translation, T yaw) {
            return Pose::from(to_vector(translation), yaw);
          },
          py::arg("translation"), py::arg("yaw"),
          "A pose from a (x, y) translation and a yaw (wrapped to [-pi, pi]).")
      .def(
          "translation", [](const Pose &p) { return to_point(p.translation()); },
          "The position, (x, y).")
      .def("is_finite", &Pose::is_finite, "Whether x, y and yaw are finite.")
      .def("wrapped", &Pose::wrapped, "This pose with its yaw wrapped to [-pi, pi].")
      .def(
          "transform",
          [](const Pose &p, const Point<T> &point) {
            return to_point(p.transform(to_vector(point)));
          },
          py::arg("point"),
          "A point (x, y) given in this pose's frame, in the frame the pose is in.")
      .def(
          "rotate",
          [](const Pose &p, const Point<T> &direction) {
            return to_point(p.rotate(to_vector(direction)));
          },
          py::arg("direction"), "A direction (x, y) in this pose's frame, rotated by its yaw only.")
      .def("compose", &Pose::compose, py::arg("rhs"),
           "rhs, given in this pose's frame, in the frame this pose is in (also: a * b).")
      .def(py::self * py::self)
      .def("inverse", &Pose::inverse, "The pose p with compose(p) == identity().")
      .def("between", &Pose::between, py::arg("other"), "other in this pose's frame.")
      .def_static(
          "exp", [](const Twist &d) { return Pose::exp(d); }, py::arg("d"),
          "The pose reached from the origin by moving with a constant twist for one unit of "
          "time (the SE(2) exponential: a line or an arc).")
      .def("log", &Pose::log,
           "The constant twist that reaches this pose from the origin in one unit of time.")
      .def(
          "moved_by", [](const Pose &p, const Twist &d) { return p.moved_by(d); }, py::arg("d"),
          "This pose moved by a body displacement d along an arc: compose(exp(d)).")
      .def("is_near", &Pose::is_near, py::arg("other"), py::arg("tolerance"),
           py::arg("angle_tolerance"),
           "Whether x and y are within tolerance and the yaws within angle_tolerance (wrapped).")
      .def(py::self == py::self)
      .def(py::self != py::self)
      .def("__copy__", [](const Pose &p) { return p; })
      .def(
          "__deepcopy__", [](const Pose &p, py::dict) { return p; }, py::arg("memo"))
      .def("__repr__", [name](const Pose &p) {
        return fmt::format("{}(x={}, y={}, yaw={})", name, p.x, p.y, p.yaw);
      });
}

template <size_t N> void bind_omni(py::module &m, const char *name) {
  using Omni = espp::OmniDriveKinematics<N>;
  py::class_<Omni> omni(m, name,
                        fmt::format("Kinematics of a holonomic base with {} omni / mecanum "
                                    "wheels: body velocity <-> motor speeds (least squares).",
                                    N)
                            .c_str());
  py::class_<typename Omni::Wheel>(omni, "Wheel",
                                   "One wheel: where it is, how it rolls, its motor.")
      .def(py::init([](float x, float y, float roll_direction, float radius, float gear_ratio,
                       bool invert) {
             return typename Omni::Wheel{x, y, roll_direction, radius, gear_ratio, invert};
           }),
           py::arg("x") = 0.0f, py::arg("y") = 0.0f, py::arg("roll_direction") = 0.0f,
           py::arg("radius") = 0.0f, py::arg("gear_ratio") = 1.0f, py::arg("invert") = false)
      .def_readwrite("x", &Omni::Wheel::x, "contact point, m forward of the body origin")
      .def_readwrite("y", &Omni::Wheel::y, "contact point, m left of the body origin")
      .def_readwrite("roll_direction", &Omni::Wheel::roll_direction,
                     "rad: the direction it drives its contact point, CCW from +x")
      .def_readwrite("radius", &Omni::Wheel::radius, "m (> 0)")
      .def_readwrite("gear_ratio", &Omni::Wheel::gear_ratio, "motor turns per wheel turn (> 0)")
      .def_readwrite("invert", &Omni::Wheel::invert,
                     "the motor's positive direction drives the wheel backward");
  py::class_<typename Omni::Config>(omni, "Config", "The wheels and the motors' speed limit.")
      .def(py::init([](const std::array<typename Omni::Wheel, N> &wheels, float max_motor_speed) {
             return typename Omni::Config{wheels, max_motor_speed};
           }),
           py::arg("wheels"), py::arg("max_motor_speed") = 0.0f)
      .def_readwrite("wheels", &Omni::Config::wheels)
      .def_readwrite("max_motor_speed", &Omni::Config::max_motor_speed,
                     "rad/s at the motor shafts; 0 for no limit");
  py::class_<typename Omni::Estimate>(
      omni, "Estimate", "The body velocity fit to the motor speeds, and its residual.")
      .def(py::init<>())
      .def_readwrite("twist", &Omni::Estimate::twist)
      .def_readwrite("residual", &Omni::Estimate::residual,
                     "RMS of what the fit does not explain, m/s at the wheels (slip)");
  omni.def(py::init<const typename Omni::Config &>(), py::arg("config"))
      .def("is_valid", &Omni::is_valid, "Whether every wheel is finite with radius and gear > 0.")
      .def("is_full_rank", &Omni::is_full_rank,
           "Whether the wheels determine all three of vx, vy and wz.")
      .def("config", &Omni::config, "The configuration.")
      .def("motor_speeds", &Omni::motor_speeds, py::arg("velocity"),
           "The motor speeds (rad/s at the shafts) for a body velocity (inverse kinematics).")
      .def("estimate", &Omni::estimate, py::arg("motors"),
           "The body velocity that best explains the motor speeds, with its residual.")
      .def("twist", &Omni::twist, py::arg("motors"),
           "The body velocity for the motor speeds (forward kinematics, least squares).")
      .def("displacement", &Omni::displacement, py::arg("deltas"),
           "The body displacement over a step from each motor's turn (rad at its shaft).")
      .def_static("desaturate", &Omni::desaturate, py::arg("motors"), py::arg("max_speed"),
                  "Scale the motor speeds down together so none passes max_speed.");
}

} // namespace

void py_init_planar(py::module &m) {
  m.def("wrap_angle", &espp::wrap_angle<double>, py::arg("angle"),
        "An angle wrapped to [-pi, pi].");
  m.def("wrap_angle_positive", &espp::wrap_angle_positive<double>, py::arg("angle"),
        "An angle wrapped to [0, 2 pi).");
  m.def("angle_difference", &espp::angle_difference<double>, py::arg("from_angle"),
        py::arg("to_angle"), "The shortest turn from one angle to another, in [-pi, pi].");
  m.def("unwrap_angle", &espp::unwrap_angle<double>, py::arg("angle"), py::arg("reference"),
        "The angle, moved by whole turns to within pi of the reference (continuous tracking).");

  bind_twist<float>(m, "Twist2d", "A planar body velocity (or displacement), in float.");
  bind_twist<double>(m, "Twist2f64", "A planar body velocity (or displacement), in double.");
  bind_pose<double>(m, "Pose2d", "A planar pose (x, y, yaw), in double.");
  bind_pose<float>(m, "Pose2f", "A planar pose (x, y, yaw), in float.");

  // DiffDriveKinematics
  using Diff = espp::DiffDriveKinematics;
  py::class_<Diff> diff(m, "DiffDriveKinematics",
                        "Kinematics of a differential-drive base: body velocity <-> the two "
                        "motors' speeds.");
  py::class_<Diff::Config>(diff, "Config", "The base's geometry and how its motors are mounted.")
      .def(py::init([](float wheel_radius, float track_width, float gear_ratio, bool invert_left,
                       bool invert_right, float max_motor_speed) {
             return Diff::Config{wheel_radius, track_width,  gear_ratio,
                                 invert_left,  invert_right, max_motor_speed};
           }),
           py::arg("wheel_radius") = 0.0f, py::arg("track_width") = 0.0f,
           py::arg("gear_ratio") = 1.0f, py::arg("invert_left") = false,
           py::arg("invert_right") = false, py::arg("max_motor_speed") = 0.0f)
      .def_readwrite("wheel_radius", &Diff::Config::wheel_radius, "m (> 0)")
      .def_readwrite("track_width", &Diff::Config::track_width,
                     "distance between the wheels' contact points, m (> 0)")
      .def_readwrite("gear_ratio", &Diff::Config::gear_ratio, "motor turns per wheel turn (> 0)")
      .def_readwrite("invert_left", &Diff::Config::invert_left)
      .def_readwrite("invert_right", &Diff::Config::invert_right)
      .def_readwrite("max_motor_speed", &Diff::Config::max_motor_speed,
                     "rad/s at the motor shafts; 0 for no limit");
  py::class_<Diff::MotorSpeeds>(diff, "MotorSpeeds", "The two motors' speeds, rad/s at the shafts.")
      .def(py::init([](float left, float right) {
             return Diff::MotorSpeeds{left, right};
           }),
           py::arg("left") = 0.0f, py::arg("right") = 0.0f)
      .def_readwrite("left", &Diff::MotorSpeeds::left)
      .def_readwrite("right", &Diff::MotorSpeeds::right)
      .def(py::self == py::self)
      .def(py::self != py::self)
      .def("__repr__", [](const Diff::MotorSpeeds &s) {
        return fmt::format("DiffDriveKinematics.MotorSpeeds(left={}, right={})", s.left, s.right);
      });
  diff.def(py::init<const Diff::Config &>(), py::arg("config"))
      .def("is_valid", &Diff::is_valid, "Whether radius, track width and gear ratio are > 0.")
      .def("config", &Diff::config, "The configuration.")
      .def("motor_speeds", &Diff::motor_speeds, py::arg("velocity"),
           "The motor speeds for a body velocity (vy ignored), scaled down together to "
           "max_motor_speed.")
      .def("twist", &Diff::twist, py::arg("motors"), "The body velocity for two motor speeds.")
      .def("displacement", &Diff::displacement, py::arg("left_delta"), py::arg("right_delta"),
           "The body displacement over a step from each motor's turn (rad at its shaft).")
      .def_static("desaturate", &Diff::desaturate, py::arg("motors"), py::arg("max_speed"),
                  "Scale two motor speeds down together so neither passes max_speed.");

  bind_omni<3>(m, "OmniDriveKinematics3");
  bind_omni<4>(m, "OmniDriveKinematics4");

  // PlanarOdometry
  using Odom = espp::PlanarOdometry;
  py::class_<Odom>(m, "PlanarOdometry",
                   "A planar pose integrated from body-frame motion, each step exactly as an arc.")
      .def(py::init<>())
      .def(py::init<const espp::Pose2d &>(), py::arg("start"))
      .def(
          "pose", [](const Odom &o) { return o.pose(); }, "The pose now.")
      .def("reset", &Odom::reset, py::arg("start") = espp::Pose2d{},
           "Start again from a pose (its yaw wrapped).")
      .def(
          "move_by", [](Odom &o, const espp::Twist2d &d) { return o.move_by(d); }, py::arg("d"),
          "Move by a body displacement (m, m, rad); returns the new pose.")
      .def(
          "move_by", [](Odom &o, const espp::Twist2f64 &d) { return o.move_by(d); }, py::arg("d"),
          "Move by a body displacement in double; returns the new pose.")
      .def(
          "integrate",
          [](Odom &o, const espp::Twist2d &velocity, double dt) {
            return o.integrate(velocity, dt);
          },
          py::arg("velocity"), py::arg("dt"),
          "Move at a body velocity for dt seconds; returns the new pose.");

  // DiffDriveOdometry
  using DiffOdom = espp::DiffDriveOdometry;
  py::class_<DiffOdom> diff_odom(m, "DiffDriveOdometry",
                                 "Odometry for a differential-drive base from its two motors' "
                                 "multiturn angles.");
  py::class_<DiffOdom::Config>(diff_odom, "Config")
      .def(py::init([](const Diff::Config &kinematics, double max_step_angle) {
             return DiffOdom::Config{kinematics, max_step_angle};
           }),
           py::arg("kinematics"), py::arg("max_step_angle") = 0.0)
      .def_readwrite("kinematics", &DiffOdom::Config::kinematics)
      .def_readwrite("max_step_angle", &DiffOdom::Config::max_step_angle,
                     "the most a motor may turn between two updates, rad (0: no limit)");
  diff_odom.def(py::init<const DiffOdom::Config &>(), py::arg("config"))
      .def(py::init([](const Diff::Config &kinematics) { return DiffOdom(kinematics); }),
           py::arg("kinematics"))
      .def(
          "update", [](DiffOdom &o, double left, double right) { return o.update(left, right); },
          py::arg("left"), py::arg("right"),
          "Advance to new motor angles (rad, multiturn); returns the pose.")
      .def("resync", &DiffOdom::resync,
           "Forget the recorded angles (keeping the pose): the next update only records them.")
      .def("velocity", &DiffOdom::velocity, py::arg("motors"),
           "The body velocity for two motor speeds.")
      .def(
          "pose", [](const DiffOdom &o) { return o.pose(); }, "The pose.")
      .def("reset", &DiffOdom::reset, py::arg("start") = espp::Pose2d{},
           "Start again from a pose (the recorded angles are kept).")
      .def(
          "kinematics", [](const DiffOdom &o) { return o.kinematics(); }, "The kinematics.");
}
