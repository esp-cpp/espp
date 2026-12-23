#pragma once

// What a Workspace needs to know about each linkage, under one set of names. Not
// an interface of its own.

#include <algorithm>
#include <array>
#include <cmath>
#include <concepts>
#include <cstddef>
#include <limits>
#include <optional>

#include "detail/linkage_math.hpp"
#include "five_bar.hpp"
#include "four_bar.hpp"
#include "linkage_parts.hpp"
#include "vector2d.hpp"

namespace espp {
namespace linkage {
namespace detail {
template <typename Linkage> struct Traits;

/// Where a body the linkage does not have is: nowhere.
template <std::floating_point T> Frame<T> no_frame() {
  constexpr T nan = std::numeric_limits<T>::quiet_NaN();
  return {.origin = Vector2d<T>{nan, nan}, .along = Vector2d<T>{nan, nan}};
}

/// A body from one point toward another, `length` apart.
template <std::floating_point T>
Frame<T> link_frame(const Vector2d<T> &from, const Vector2d<T> &to, T length) {
  return {.origin = from, .along = (to - from) / length};
}

template <std::floating_point T> struct Traits<FiveBar<T>> {
  using Linkage = FiveBar<T>;
  using Scalar = T;
  using Vector = Vector2d<T>;
  using Pose = typename Linkage::Pose;
  using Joints = Vector; ///< (q_a, q_b)
  static constexpr size_t kJoints = 2;

  static bool finite(const Pose &p) {
    return detail::finite(p.q) && detail::finite(p.knee_a) && detail::finite(p.knee_b) &&
           detail::finite(p.joint) && detail::finite(p.tool) && std::isfinite(p.knee_angle_a) &&
           std::isfinite(p.knee_angle_b);
  }
  static T joint(const Joints &q, size_t i) { return q[i]; }
  static Joints joints(const std::array<T, kJoints> &q) { return Joints{q[0], q[1]}; }

  static bool has(Point p) { return p != Point::CrankPin; }
  static bool has(Body b) {
    return b != Body::Crank && b != Body::Coupler && b != Body::Rocker && b <= Body::Rocker;
  }

  /// Whether which side of a line a point is on can change: no two of the three are
  /// always in one place, and they are not all on one link.
  static bool can_change_side(const Linkage &five, Point start, Point end, Point point) {
    const auto &c = five.config();
    const bool on_joint = c.tool.magnitude() <= length_tolerance(size(five));
    const auto place = [&](Point p) { return p == Point::Tool && on_joint ? Point::Joint : p; };
    const auto on_distal_a = [](Point p) {
      return p == Point::KneeA || p == Point::Joint || p == Point::Tool;
    };
    const Point a = place(start), b = place(end), p = place(point);
    return a != b && a != p && b != p && !(on_distal_a(a) && on_distal_a(b) && on_distal_a(p));
  }

  static Vector point(const Linkage &five, const Pose &pose, Point p) {
    switch (p) {
    case Point::Joint:
      return pose.joint;
    case Point::PivotA:
      return five.config().pivot_a;
    case Point::PivotB:
      return five.config().pivot_b;
    case Point::KneeA:
      return pose.knee_a;
    case Point::KneeB:
      return pose.knee_b;
    default:
      return pose.tool;
    }
  }

  static Frame<T> frame(const Linkage &five, const Pose &pose, Body body) {
    const auto &c = five.config();
    switch (body) {
    case Body::Tool:
      return {.origin = pose.tool};
    case Body::ProximalA:
      return link_frame(c.pivot_a, pose.knee_a, c.proximal_a);
    case Body::DistalA:
      return link_frame(pose.knee_a, pose.joint, c.distal_a);
    case Body::ProximalB:
      return link_frame(c.pivot_b, pose.knee_b, c.proximal_b);
    case Body::DistalB:
      return link_frame(pose.knee_b, pose.joint, c.distal_b);
    case Body::Ground:
      return {};
    default:
      return no_frame<T>();
    }
  }

  /// The knee ranges: how far inside the nearer stop.
  static T stops(const Linkage &five, const Pose &pose) {
    const auto &c = five.config();
    T margin = std::numeric_limits<T>::infinity();
    if (c.knee_a)
      margin = std::min(margin, c.knee_a->depth(pose.knee_angle_a));
    if (c.knee_b)
      margin = std::min(margin, c.knee_b->depth(pose.knee_angle_b));
    return margin;
  }
  /// The middle of a joint's travel, where the linkage's own configuration gives it.
  static std::optional<T> middle(const Linkage &, size_t) { return std::nullopt; }

  /// |sin| between the links that hold the joint, and the driven links and the next:
  /// FiveBar::singularity()'s, without the condition number it also works out.
  static std::array<T, 2> sines(const Linkage &five, const Pose &pose) {
    const auto &c = five.config();
    const Vector to_a = pose.knee_a - c.pivot_a, to_b = pose.knee_b - c.pivot_b;
    const Vector from_a = pose.joint - pose.knee_a, from_b = pose.joint - pose.knee_b;
    const Vector to_tool = pose.tool - pose.knee_a;
    const T serial_a = std::abs(to_a.cross(to_tool)) / (c.proximal_a * to_tool.magnitude());
    const T serial_b = std::abs(to_b.cross(from_b)) / (c.proximal_b * c.distal_b);
    return {std::abs(from_a.cross(from_b)) / (c.distal_a * c.distal_b),
            std::min(serial_a, serial_b)};
  }
  static std::optional<std::array<T, kJoints>> torques(const Linkage &five, const Pose &pose,
                                                       const Vector &force) {
    const auto tau = five.joint_torques(pose, force);
    if (!tau)
      return std::nullopt;
    return std::array<T, kJoints>{tau->x(), tau->y()};
  }
  /// The linkage's size, for rounding and step lengths.
  static T size(const Linkage &five) {
    const auto &c = five.config();
    return c.proximal_a + c.distal_a + c.proximal_b + c.distal_b + c.tool.magnitude();
  }
  /// The configured assembly with the tool here, its knees where they may be.
  static std::optional<Pose> solve(const Linkage &five, const Vector &tool) {
    const auto all = five.inverse_all(tool);
    const auto found =
        std::find_if(all.begin(), all.end(), [](const auto &s) { return s.configured; });
    if (found == all.end())
      return std::nullopt;
    return found->pose;
  }
};

template <std::floating_point T> struct Traits<FourBar<T>> {
  using Linkage = FourBar<T>;
  using Scalar = T;
  using Vector = Vector2d<T>;
  using Pose = typename Linkage::Pose;
  using Joints = T; ///< the crank
  static constexpr size_t kJoints = 1;

  static bool finite(const Pose &p) {
    return std::isfinite(p.q) && detail::finite(p.crank_pin) && detail::finite(p.joint) &&
           detail::finite(p.tool);
  }
  static T joint(const Joints &q, size_t) { return q; }
  static Joints joints(const std::array<T, kJoints> &q) { return q[0]; }

  static bool has(Point p) {
    return p != Point::KneeA && p != Point::KneeB && p <= Point::CrankPin;
  }
  static bool has(Body b) {
    return b == Body::Ground || b == Body::Tool || b == Body::Crank || b == Body::Coupler ||
           b == Body::Rocker;
  }

  static bool can_change_side(const Linkage &four, Point start, Point end, Point point) {
    const auto &c = four.config();
    const T same = length_tolerance(size(four));
    const bool on_link = c.parallel_offset.magnitude() <= same; // else a parallel link holds it
    const auto place = [&](Point p) {
      return p == Point::Tool && on_link && c.tool.magnitude() <= same ? Point::Joint : p;
    };
    const auto on_tool_link = [&](Point p) {
      return p == Point::Joint || (p == Point::Tool && on_link) ||
             p == (c.tool_link == Link::Rocker ? Point::PivotB : Point::CrankPin);
    };
    const Point a = place(start), b = place(end), p = place(point);
    return a != b && a != p && b != p && !(on_tool_link(a) && on_tool_link(b) && on_tool_link(p));
  }

  static Vector point(const Linkage &four, const Pose &pose, Point p) {
    switch (p) {
    case Point::Joint:
      return pose.joint;
    case Point::PivotA:
      return four.config().pivot_a;
    case Point::PivotB:
      return four.config().pivot_b;
    case Point::CrankPin:
      return pose.crank_pin;
    default:
      return pose.tool;
    }
  }

  static Frame<T> frame(const Linkage &four, const Pose &pose, Body body) {
    const auto &c = four.config();
    switch (body) {
    case Body::Tool:
      return {.origin = pose.tool};
    case Body::Crank:
      return link_frame(c.pivot_a, pose.crank_pin, c.crank);
    case Body::Coupler:
      return link_frame(pose.crank_pin, pose.joint, c.coupler);
    case Body::Rocker:
      return link_frame(c.pivot_b, pose.joint, c.rocker);
    case Body::Ground:
      return {};
    default:
      return no_frame<T>();
    }
  }

  /// The crank's travel.
  static T stops(const Linkage &four, const Pose &pose) {
    const auto &travel = four.config().travel;
    return travel ? travel->depth(pose.q) : std::numeric_limits<T>::infinity();
  }
  static std::optional<T> middle(const Linkage &four, size_t) {
    const auto &travel = four.config().travel;
    if (!travel || travel->whole_turn()) // no stops, so no middle
      return std::nullopt;
    return (travel->min + travel->max) / 2;
  }

  static std::array<T, 2> sines(const Linkage &four, const Pose &pose) {
    const auto s = four.singularity(pose);
    return {s.transmission, s.toggle};
  }
  static std::optional<std::array<T, kJoints>> torques(const Linkage &four, const Pose &pose,
                                                       const Vector &force) {
    const auto tau = four.joint_torque(pose, force);
    if (!tau)
      return std::nullopt;
    return std::array<T, kJoints>{*tau};
  }
  static T size(const Linkage &four) {
    const auto &c = four.config();
    return c.crank + c.coupler + c.rocker + c.pivot_a.distance(c.pivot_b) + c.tool.magnitude();
  }
};
} // namespace detail
} // namespace linkage
} // namespace espp
