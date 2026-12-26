#pragma once

// The linkage console's C++ side for workspaces: the limits a machine's parts,
// stops and drives put on its linkage, read from and written to the "workspace"
// of an espp.linkage/1 file (see the component's README), and what
// espp::Workspace says about poses and moves, as JSON strings (see
// linkage_console.hpp).
//
//   read_workspace<Linkage>(json)  -> the limits a file has, or why they cannot be read
//   file_json(text)                -> whether a file can be read, and its limits with every
//                                     default filled in
//   limits_json(linkage, config)   -> whether the limits are usable, and what is wrong
//                                     with each that is not
//   pose_json(space, q)            -> what the workspace says of a pose, how far inside
//                                     each limit it is, and where every body is
//   tool_grid_json(space, ...)     -> what refuses the configured assembly's poses, on a
//                                     grid over the plane
//   joint_grid_json(space, ...)    -> the same on a grid over a five-bar's two joints
//   crank_json(space, steps)       -> the same along path_json()'s crank angles
//   moves_json(space, from, to)    -> whether a machine may go from one pose to another,
//                                     its joints moving together or its tool in a line
//
// Lengths in m, angles in rad, torques in N m.

#include <algorithm>
#include <array>
#include <cmath>
#include <concepts>
#include <cstddef>
#include <numbers>
#include <numeric>
#include <optional>
#include <string>
#include <string_view>
#include <type_traits>
#include <utility>
#include <variant>
#include <vector>

#include "console_json.hpp"
#include "four_bar_console.hpp"
#include "json_reader.hpp"
#include "workspace.hpp"

namespace espp::linkage_console {

/// A workspace's limits, as a file has them: in double.
template <typename Linkage> using Limits = typename Workspace<Linkage>::Config;

namespace detail {
/// What the files call the points and bodies, in the order of the enums.
inline constexpr std::array<const char *, 7> kPointNames{"tool",   "joint",  "pivot_a",  "pivot_b",
                                                         "knee_a", "knee_b", "crank_pin"};
inline constexpr std::array<const char *, 9> kBodyNames{"ground",   "tool",       "proximal_a",
                                                        "distal_a", "proximal_b", "distal_b",
                                                        "crank",    "coupler",    "rocker"};
inline constexpr std::array<const char *, 2> kSideNames{"left", "right"};

template <typename Linkage> constexpr size_t kJoints = linkage::detail::Traits<Linkage>::kJoints;
template <typename Linkage> constexpr bool kTwoJoints = kJoints<Linkage> == 2;

/// One number for each joint, as a file has them, from and to what the linkage takes.
template <typename Linkage>
std::array<double, kJoints<Linkage>> joint_numbers(const typename Workspace<Linkage>::Joints &q) {
  std::array<double, kJoints<Linkage>> out{};
  for (size_t i = 0; i < out.size(); i++)
    out[i] = static_cast<double>(linkage::detail::Traits<Linkage>::joint(q, i));
  return out;
}
template <typename Linkage>
typename Workspace<Linkage>::Joints joints_from(const std::array<double, kJoints<Linkage>> &q) {
  std::array<typename Workspace<Linkage>::Scalar, kJoints<Linkage>> out{};
  std::transform(q.begin(), q.end(), out.begin(), [](double angle) {
    return static_cast<typename Workspace<Linkage>::Scalar>(angle);
  });
  return linkage::detail::Traits<Linkage>::joints(out);
}

/**
 * Reads what an object of a file has, one key at a time, and keeps the first
 * thing that is wrong. A key that nothing asked for is wrong as well: a limit that
 * is only half understood could allow what it was written to refuse.
 */
class Fields {
public:
  /// \p where starts what is said, and \p problem is where that goes.
  Fields(const JsonValue &object, std::string where, std::string &problem)
      : object_(object)
      , where_(std::move(where))
      , problem_(problem) {
    if (!object.is(JsonValue::Kind::Object))
      wrong("it must be an object");
  }

  bool has(const char *key) const { return object_.find(key) != nullptr; }
  /// The value of a key, or nullptr: what is wrong if it has to be there.
  const JsonValue *take(const char *key, bool needed) {
    asked_.push_back(key);
    const JsonValue *v = object_.find(key);
    if (v == nullptr && needed)
      wrong(std::string(key) + " is missing");
    return v;
  }

  void string(const char *key, std::string &out, bool needed = false) {
    if (const JsonValue *v = take(key, needed)) {
      if (v->is(JsonValue::Kind::String))
        out = v->text;
      else
        wrong(std::string(key) + " must be a string");
    }
  }
  void boolean(const char *key, bool &out) {
    if (const JsonValue *v = take(key, false)) {
      if (v->is(JsonValue::Kind::Boolean))
        out = v->boolean;
      else
        wrong(std::string(key) + " must be true or false");
    }
  }
  void number(const char *key, double &out, bool needed = false) {
    if (const JsonValue *v = take(key, needed)) {
      if (v->is(JsonValue::Kind::Number))
        out = v->number;
      else
        wrong(std::string(key) + " must be a number");
    }
  }
  /// A list of N numbers.
  template <size_t N>
  bool numbers(const char *key, std::array<double, N> &out, bool needed = false) {
    const JsonValue *v = take(key, needed);
    if (v == nullptr)
      return false;
    if (all_numbers(*v, out))
      return true;
    wrong(std::string(key) + " must be a list of " + std::to_string(N) +
          (N == 1 ? " number" : " numbers"));
    return false;
  }
  void point(const char *key, V &out, bool needed = false) {
    std::array<double, 2> xy{};
    if (numbers(key, xy, needed))
      out = V(xy[0], xy[1]);
  }
  /// One of the names, as the enum's value of the same index.
  template <typename Enum, size_t N>
  void choice(const char *key, const std::array<const char *, N> &names, Enum &out,
              bool needed = false) {
    const JsonValue *v = take(key, needed);
    if (v == nullptr)
      return;
    const auto found =
        std::find_if(names.begin(), names.end(), [&](const char *name) { return v->text == name; });
    if (!v->is(JsonValue::Kind::String) || found == names.end())
      wrong(std::string(key) + " must be one of " + listed(names));
    else
      out = static_cast<Enum>(found - names.begin());
  }
  /// A list of points.
  void outline(const char *key, std::vector<V> &out) {
    const JsonValue *v = take(key, true);
    if (v == nullptr)
      return;
    bool good = v->is(JsonValue::Kind::Array);
    out.clear();
    for (const auto &corner : v->items) {
      std::array<double, 2> xy{};
      good = good && all_numbers(corner, xy);
      out.emplace_back(xy[0], xy[1]);
    }
    if (!good)
      wrong(std::string(key) + " must be a list of points, each [x, y]");
  }

  void wrong(const std::string &what) {
    if (problem_.empty())
      problem_ = where_ + what;
  }
  /// All was asked for: anything else is wrong.
  void done() {
    for (const auto &key : object_.keys) {
      if (std::find(asked_.begin(), asked_.end(), key) == asked_.end())
        wrong("\"" + key + "\" is not something this version knows");
    }
  }

protected:
  template <size_t N> static bool all_numbers(const JsonValue &v, std::array<double, N> &out) {
    if (!v.is(JsonValue::Kind::Array) || v.items.size() != N)
      return false;
    bool all = true;
    for (size_t i = 0; i < N; i++) {
      all = all && v.items[i].is(JsonValue::Kind::Number);
      out[i] = v.items[i].number;
    }
    return all;
  }
  template <size_t N> static std::string listed(const std::array<const char *, N> &names) {
    std::string all;
    for (const char *name : names)
      all += (all.empty() ? "" : ", ") + std::string(name);
    return all;
  }

  const JsonValue &object_;
  std::string where_;
  std::string &problem_;
  std::vector<std::string> asked_{};
};

/// A part of a Clearance.
inline linkage::Part<double> read_part(Fields &limit, const char *key, const std::string &where,
                                       std::string &problem) {
  linkage::Part<double> part;
  if (const JsonValue *v = limit.take(key, true)) {
    Fields f(*v, where + key + ": ", problem);
    f.choice("body", kBodyNames, part.body, true);
    f.outline("outline", part.outline);
    f.number("radius", part.radius);
    f.done();
  }
  return part;
}

/// The rule of a limit, by its type.
template <typename Linkage>
typename Workspace<Linkage>::Rule read_rule(Fields &f, const std::string &type,
                                            const std::string &where, std::string &problem) {
  if (type == "joint_range") {
    linkage::JointRange<double> rule;
    double joint = 0;
    f.number("joint", joint, true);
    if (joint == 0 || joint == 1)
      rule.joint = static_cast<size_t>(joint);
    else
      f.wrong("joint must be 0 or 1");
    std::array<double, 2> range{};
    if (f.numbers("range", range, true))
      rule.range = {range[0], range[1]};
    return rule;
  }
  if (type == "joint_region") {
    linkage::JointRegion<double> rule;
    f.outline("outline", rule.outline);
    return rule;
  }
  if (type == "point_region") {
    linkage::PointRegion<double> rule;
    f.choice("point", kPointNames, rule.point);
    f.outline("outline", rule.outline);
    f.boolean("keep_out", rule.keep_out);
    return rule;
  }
  if (type == "point_side") {
    linkage::PointSide<double> rule;
    f.choice("start", kPointNames, rule.start, true);
    f.choice("end", kPointNames, rule.end, true);
    f.choice("point", kPointNames, rule.point, true);
    f.choice("side", kSideNames, rule.side, true);
    return rule;
  }
  if (type == "clearance") {
    linkage::Clearance<double> rule;
    rule.a = read_part(f, "a", where, problem);
    rule.b = read_part(f, "b", where, problem);
    return rule;
  }
  if (type == "conditioning") {
    linkage::Conditioning<double> rule;
    f.number("holding", rule.holding);
    f.number("moving", rule.moving);
    return rule;
  }
  if (type == "holding_torque") {
    linkage::HoldingTorque<double> rule;
    f.point("force", rule.force, true);
    std::array<double, kJoints<Linkage>> max{};
    f.numbers("max", max, true);
    if constexpr (kTwoJoints<Linkage>)
      rule.max = V(max[0], max[1]);
    else
      rule.max = V(max[0], 0);
    return rule;
  }
  f.wrong("\"" + type + "\" is not a type of limit this version knows");
  return std::monostate{};
}

/// An outline of a file, exactly.
inline void outline_field(Json &j, const std::vector<V> &outline) {
  j.key("outline").begin_array();
  for (const auto &corner : outline)
    j.exact(corner);
  j.end_array();
}
inline void part_field(Json &j, const char *key, const linkage::Part<double> &part) {
  j.key(key).begin_object().field("body", kBodyNames.at(static_cast<size_t>(part.body)));
  outline_field(j, part.outline);
  j.key("radius").exact(part.radius).end_object();
}

/// A limit's type and what it takes, into an open object; nothing for a function.
template <typename Linkage>
void rule_fields(Json &j, const typename Workspace<Linkage>::Rule &any) {
  const auto point = [](const linkage::Point &p) { return kPointNames.at(static_cast<size_t>(p)); };
  std::visit(
      [&](const auto &rule) {
        using Rule = std::decay_t<decltype(rule)>;
        if constexpr (std::is_same_v<Rule, linkage::JointRange<double>>) {
          j.field("type", "joint_range").field("joint", static_cast<int>(rule.joint));
          j.key("range").exact(V(rule.range.min, rule.range.max));
        } else if constexpr (std::is_same_v<Rule, linkage::JointRegion<double>>) {
          outline_field(j.field("type", "joint_region"), rule.outline);
        } else if constexpr (std::is_same_v<Rule, linkage::PointRegion<double>>) {
          j.field("type", "point_region").field("point", point(rule.point));
          outline_field(j, rule.outline);
          j.field("keep_out", rule.keep_out);
        } else if constexpr (std::is_same_v<Rule, linkage::PointSide<double>>) {
          j.field("type", "point_side").field("start", point(rule.start));
          j.field("end", point(rule.end)).field("point", point(rule.point));
          j.field("side", side_name(rule.side));
        } else if constexpr (std::is_same_v<Rule, linkage::Clearance<double>>) {
          part_field(j.field("type", "clearance"), "a", rule.a);
          part_field(j, "b", rule.b);
        } else if constexpr (std::is_same_v<Rule, linkage::Conditioning<double>>) {
          j.field("type", "conditioning").key("holding").exact(rule.holding);
          j.key("moving").exact(rule.moving);
        } else if constexpr (std::is_same_v<Rule, linkage::HoldingTorque<double>>) {
          j.field("type", "holding_torque").key("force").exact(rule.force);
          j.key("max").begin_array().exact(rule.max.x());
          if constexpr (kTwoJoints<Linkage>)
            j.exact(rule.max.y());
          j.end_array();
        }
      },
      any);
}

/// One number for each joint, exactly.
template <typename Linkage>
void joints_field(Json &j, const char *key, const typename Workspace<Linkage>::Joints &q) {
  j.key(key).begin_array();
  for (const double angle : joint_numbers<Linkage>(q))
    j.exact(angle);
  j.end_array();
}
} // namespace detail

/// What read_workspace() gave.
template <typename Linkage> struct ReadLimits {
  Limits<Linkage> config{};
  std::string problem{}; ///< why it cannot be read; empty when it can
};

/**
 * The "workspace" of an espp.linkage/1 file. Everything in it has to be known and
 * of its kind, or it is not read; whether the limits then make sense on a linkage is
 * limits_json()'s to say.
 */
template <typename Linkage> ReadLimits<Linkage> read_workspace(const detail::JsonValue &json) {
  ReadLimits<Linkage> out;
  detail::Fields f(json, "", out.problem);
  const detail::JsonValue *limits = f.take("limits", false);
  std::array<double, detail::kJoints<Linkage>> joints{};
  if (f.numbers("joint_error", joints))
    out.config.joint_error = detail::joints_from<Linkage>(joints);
  if (f.numbers("center", joints))
    out.config.center = detail::joints_from<Linkage>(joints);
  f.number("max_step", out.config.max_step);
  f.done();
  if (limits == nullptr)
    return out;
  if (!limits->is(detail::JsonValue::Kind::Array)) {
    f.wrong("limits must be a list");
    return out;
  }
  for (const auto &item : limits->items) {
    auto &limit = out.config.limits.emplace_back();
    const auto *name = item.find("name");
    const std::string where =
        "limit " + std::to_string(out.config.limits.size()) +
        (name != nullptr && !name->text.empty() ? " (" + name->text + ")" : "") + ": ";
    detail::Fields one(item, where, out.problem);
    one.string("name", limit.name);
    one.number("keep", limit.keep);
    std::string type;
    one.string("type", type, true);
    if (out.problem.empty())
      limit.rule = detail::read_rule<Linkage>(one, type, where, out.problem);
    one.done();
    if (!out.problem.empty())
      break;
  }
  return out;
}

/// read_workspace() of a text.
template <typename Linkage> ReadLimits<Linkage> read_workspace(std::string_view text) {
  std::string problem;
  if (const auto json = detail::JsonReader::parse(text, &problem))
    return read_workspace<Linkage>(*json);
  return {.problem = problem};
}

/// Write limits as the "workspace" of an espp.linkage/1 file, an object.
template <typename Linkage> void workspace_object(detail::Json &j, const Limits<Linkage> &config) {
  j.begin_object().key("limits").begin_array();
  for (const auto &limit : config.limits) {
    j.begin_object().field("name", limit.name);
    detail::rule_fields<Linkage>(j, limit.rule);
    j.key("keep").exact(limit.keep).end_object();
  }
  j.end_array();
  detail::joints_field<Linkage>(j, "joint_error", config.joint_error);
  if (config.center)
    detail::joints_field<Linkage>(j, "center", *config.center);
  j.key("max_step").exact(config.max_step).end_object();
}

/**
 * Whether an espp.linkage/1 file can be read, and its limits: {ok, reason, workspace}, the
 * workspace with every default filled in, or null when it has none. It has to be the file's
 * own text: a browser's JSON.parse() drops one of two values that have the same key, and
 * with it maybe a limit. (The geometry's fields are the page's to read.)
 */
inline std::string file_json(std::string_view text) {
  std::string problem, workspace;
  const auto file = detail::JsonReader::parse(text, &problem);
  const auto *limits = file ? file->find("workspace") : nullptr;
  if (limits != nullptr && !limits->is(detail::JsonValue::Kind::Null)) {
    const auto read = [&](const auto &found) {
      problem = found.problem.empty() ? "" : "its workspace cannot be read: " + found.problem;
      return found.problem.empty();
    };
    detail::Json j;
    const auto *type = file->find("type");
    if (type != nullptr && type->text == "four_bar") {
      if (const auto found = read_workspace<Four>(*limits); read(found))
        workspace_object<Four>(j, found.config);
    } else if (const auto found = read_workspace<FiveBar<double>>(*limits); read(found)) {
      workspace_object<FiveBar<double>>(j, found.config);
    }
    workspace = j.str();
  }
  detail::Json j;
  j.begin_object().field("ok", problem.empty()).field("reason", problem).key("workspace");
  if (workspace.empty())
    j.null();
  else
    j.raw(workspace);
  j.end_object();
  return j.str();
}

namespace detail {
/// Why an outline is not one, or an empty string.
template <std::floating_point T>
std::string outline_reason(const std::vector<Vector2d<T>> &outline, size_t corners) {
  if (outline.size() < corners)
    return corners > 1 ? "its outline needs three corners or more" : "it has no corners";
  if (!linkage::detail::usable_outline(outline, corners))
    return "its outline crosses itself, or encloses no area";
  return "";
}

/// Why a rule limits nothing on a linkage, or an empty string for something else.
template <typename Linkage> struct RuleReason {
  using Traits = linkage::detail::Traits<Linkage>;
  using T = typename Traits::Scalar;
  const Linkage &machine;

  explicit RuleReason(const Linkage &linkage)
      : machine(linkage) {}

  static std::string not_there(const char *what) {
    return std::string("this linkage has no ") + what;
  }
  bool too_far(const std::vector<Vector2d<T>> &outline, const Vector2d<T> &from) const {
    const T furthest = Workspace<Linkage>::kFarthest * Traits::size(machine);
    return std::any_of(outline.begin(), outline.end(),
                       [&](const auto &p) { return p.distance(from) > furthest; });
  }
  static constexpr const char *kTooFar = "a corner is over 100 times the linkage's size away";
  static constexpr const char *kDegrees = "an angle is over 8 turns: is it in degrees?";
  static bool in_rad(const T &angle) {
    return std::abs(angle) <= Workspace<Linkage>::kLargestAngle;
  }

  std::string operator()(const std::monostate &) const { return "it checks nothing"; }
  std::string operator()(const typename Workspace<Linkage>::Custom &) const {
    return "a file cannot have a function";
  }
  std::string operator()(const linkage::JointRange<T> &rule) const {
    if (rule.joint >= Traits::kJoints)
      return "this linkage has one joint";
    if (!in_rad(rule.range.min) || !in_rad(rule.range.max))
      return kDegrees;
    if (!rule.range.is_valid())
      return "it must run from its lowest angle to its highest";
    return rule.range.whole_turn() ? "a whole turn or more limits nothing" : "";
  }
  std::string operator()(const linkage::JointRegion<T> &rule) const {
    if constexpr (Traits::kJoints != 2) {
      return "this linkage has one joint: give it a range";
    } else {
      if (!std::all_of(rule.outline.begin(), rule.outline.end(),
                       [](const auto &q) { return in_rad(q.x()) && in_rad(q.y()); }))
        return kDegrees;
      const std::string why = outline_reason(rule.outline, 3);
      return why.empty() ? "it spans a whole turn or more of a joint" : why;
    }
  }
  std::string operator()(const linkage::PointRegion<T> &rule) const {
    if (!Traits::has(rule.point))
      return not_there(kPointNames.at(static_cast<size_t>(rule.point)));
    if (Traits::stays(machine, rule.point))
      return "its point never moves";
    const std::string why = outline_reason(rule.outline, 3);
    return why.empty() && too_far(rule.outline, machine.config().pivot_a) ? kTooFar : why;
  }
  std::string operator()(const linkage::PointSide<T> &rule) const {
    for (const auto &p : {rule.start, rule.end, rule.point}) {
      if (!Traits::has(p))
        return not_there(kPointNames.at(static_cast<size_t>(p)));
    }
    return rule.is_valid() ? "its three points are always on one link, or two in one place"
                           : "it needs three different points";
  }
  std::string operator()(const linkage::Clearance<T> &rule) const {
    for (const auto *part : {&rule.a, &rule.b}) {
      if (!Traits::has(part->body))
        return not_there(kBodyNames.at(static_cast<size_t>(part->body)));
      const std::string why = outline_reason(part->outline, 1);
      if (!why.empty())
        return (part == &rule.a ? "part A: " : "part B: ") + why;
      if (!part->is_valid())
        return "a radius must be 0 or more";
      if (part->radius > Workspace<Linkage>::kFarthest * Traits::size(machine))
        return "a radius is over 100 times the linkage's size";
      if (too_far(part->outline,
                  part->body == linkage::Body::Ground ? machine.config().pivot_a : Vector2d<T>()))
        return kTooFar;
    }
    if (rule.a.body == rule.b.body)
      return "both parts are on one body, so the gap never changes";
    // nothing else is wrong with it
    return "a point is never in a line or another point: give one a radius, or more to keep";
  }
  std::string operator()(const linkage::Conditioning<T> &) const {
    return "both must be from 0 to less than 1, and one of them more than 0";
  }
  std::string operator()(const linkage::HoldingTorque<T> &rule) const {
    if (!std::isfinite(rule.force.magnitude_squared()))
      return "the force is too large";
    return rule.force.magnitude_squared() > 0 ? "what each joint can hold must be more than 0"
                                              : "the force must be more than 0";
  }
};

/// What is wrong with a limit on a linkage, as espp::Workspace judges it by itself; an
/// empty string when it is usable.
template <typename Linkage>
std::string limit_reason(const Linkage &machine, const typename Workspace<Linkage>::Limit &limit) {
  if (Workspace<Linkage>(machine, {.limits = {limit}}).is_valid())
    return "";
  if (!(std::isfinite(limit.keep) && limit.keep >= 0))
    return "what to keep must be 0 or more";
  using T = typename linkage::detail::Traits<Linkage>::Scalar;
  if ((std::holds_alternative<linkage::PointRegion<T>>(limit.rule) ||
       std::holds_alternative<linkage::PointSide<T>>(limit.rule) ||
       std::holds_alternative<linkage::Clearance<T>>(limit.rule)) &&
      limit.keep > Workspace<Linkage>::kFarthest * linkage::detail::Traits<Linkage>::size(machine))
    return "what to keep is over 100 times the linkage's size";
  const std::string why = std::visit(RuleReason<Linkage>(machine), limit.rule);
  return why.empty() ? "it is not usable on this linkage" : why;
}
} // namespace detail

namespace detail {
/// The middle of each joint's travel, which its motor turns about, as espp::Workspace takes it
/// (see its Config::center): nothing where it is not known.
template <typename Linkage>
std::array<std::optional<double>, kJoints<Linkage>> middles(const Linkage &machine,
                                                            const Limits<Linkage> &config) {
  using Traits = linkage::detail::Traits<Linkage>;
  using T = typename Traits::Scalar;
  std::array<std::optional<double>, kJoints<Linkage>> known{};
  const auto found = [&](size_t joint, const T &angle) {
    if (joint < known.size() && !known[joint])
      known[joint] = static_cast<double>(angle);
  };
  for (size_t i = 0; i < known.size(); i++) {
    if (config.center)
      found(i, Traits::joint(*config.center, i));
    else if (const auto travel = Traits::middle(machine, i))
      found(i, *travel);
  }
  for (const auto &limit : config.limits) {
    if (const auto *range = std::get_if<linkage::JointRange<T>>(&limit.rule)) {
      found(range->joint, (range->range.min + range->range.max) / 2);
    } else if (const auto *region = std::get_if<linkage::JointRegion<T>>(&limit.rule)) {
      const auto box = linkage::detail::box_of(region->outline);
      found(0, (box.min.x() + box.max.x()) / 2);
      found(1, (box.min.y() + box.max.y()) / 2);
    }
  }
  return known;
}

/// How far the ends of a link may move between two poses of a move that are checked: from its
/// first joint (0 for a pivot) to the next, and the length between them.
struct LinkStep {
  double first{0}, next{0}, length{0};
  /// How far a corner of a part on it may: its place is a mean of the ends', weighed by where it
  /// is along the link and across, so one that is further out moves as much further.
  double of(const V &corner) const {
    const V at = corner / length;
    return at.distance(V(1, 0)) * first + at.magnitude() * next;
  }
};
/// Workspace::check_move() looks at poses in which the joints turn up to 1.5 max_step, and the
/// tool and the joint move up to max_step of the linkage's size.
template <std::floating_point T>
LinkStep link_step(const FiveBar<T> &five, const linkage::Body &body, double turn, double step) {
  const auto &c = five.config();
  switch (body) {
  case linkage::Body::ProximalA:
    return {0, turn * c.proximal_a, static_cast<double>(c.proximal_a)};
  case linkage::Body::ProximalB:
    return {0, turn * c.proximal_b, static_cast<double>(c.proximal_b)};
  case linkage::Body::DistalA:
    return {turn * c.proximal_a, step, static_cast<double>(c.distal_a)};
  default:
    return {turn * c.proximal_b, step, static_cast<double>(c.distal_b)};
  }
}
template <std::floating_point T>
LinkStep link_step(const FourBar<T> &four, const linkage::Body &body, double turn, double step) {
  const auto &c = four.config();
  switch (body) {
  case linkage::Body::Crank:
    return {0, turn * c.crank, static_cast<double>(c.crank)};
  case linkage::Body::Coupler:
    return {turn * c.crank, step, static_cast<double>(c.coupler)};
  default:
    return {0, step, static_cast<double>(c.rocker)};
  }
}

/// The furthest that what a limit is about can be, on a move that is allowed, from the poses of it
/// that are checked, m: what it needs to keep, and to be drawn as thick as on either side (see the
/// Workspace docs). Two parts that both move may come as much nearer to each other as they move
/// together. Nothing for a limit that is not of places.
template <typename Linkage>
std::optional<double> farthest_between(const Linkage &machine, const Limits<Linkage> &config,
                                       const typename Workspace<Linkage>::Limit &limit) {
  using Traits = linkage::detail::Traits<Linkage>;
  using T = typename Traits::Scalar;
  const double turn = 1.5 * static_cast<double>(config.max_step);
  const double step =
      1.5 * static_cast<double>(config.max_step) * static_cast<double>(Traits::size(machine));
  if (std::holds_alternative<linkage::PointRegion<T>>(limit.rule) ||
      std::holds_alternative<linkage::PointSide<T>>(limit.rule))
    return step;
  const auto *clearance = std::get_if<linkage::Clearance<T>>(&limit.rule);
  if (clearance == nullptr)
    return std::nullopt;
  double both = 0;
  for (const auto *part : {&clearance->a, &clearance->b}) {
    if (part->body == linkage::Body::Ground)
      continue;
    if (part->body == linkage::Body::Tool) { // which does not turn
      both += step;
      continue;
    }
    const auto link = link_step(machine, part->body, turn, step);
    both += std::accumulate(part->outline.begin(), part->outline.end(), 0.0,
                            [&](double most_yet, const auto &corner) {
                              const V at(corner.x(), corner.y());
                              return std::max(most_yet, link.of(at));
                            });
  }
  return both;
}
} // namespace detail

/**
 * Whether limits are usable on a linkage, in its precision: {valid, reason, limits, middle, steps},
 * `reason` what is wrong that is not a limit's, `limits` for each what is wrong with it (an
 * empty string when nothing is), `middle` the middle of each joint's travel (null where it is
 * not known), and `steps` how far what each limit is about can be from the poses of a move that
 * are checked, m (null for one that is not of places). With limits that are not usable the
 * last two have only nulls.
 */
template <typename Linkage>
std::string limits_json(const Linkage &machine, const Limits<Linkage> &config) {
  auto others = config;
  others.limits.clear();
  const Workspace<Linkage> space(machine, config), rest(machine, others);
  std::string reason;
  if (!machine.is_valid())
    reason = "the geometry is not usable";
  else if (rest.problem() == "joint_error")
    reason = "the joint error must be from 0 to 180 degrees";
  else if (rest.problem() == "max_step")
    reason = "the step to check moves in must be from 0.0006 to 5 degrees";
  else if (rest.problem() == "center")
    reason = "the middle of the travel must be within 8 turns";
  else if (!rest.is_valid())
    reason = rest.problem();
  else if (config.limits.size() > Workspace<Linkage>::kMaxLimits)
    reason = "there are more than " + std::to_string(Workspace<Linkage>::kMaxLimits) + " limits";
  detail::Json j;
  j.begin_object().field("valid", space.is_valid()).field("reason", reason);
  j.key("limits").begin_array();
  const bool usable = Workspace<Linkage>(machine, {}).is_valid(); // if not, it is not the limits
  for (const auto &limit : config.limits)
    j.value(usable ? detail::limit_reason(machine, limit) : std::string());
  j.end_array().key("middle").begin_array();
  const auto turned_about = space.is_valid() ? detail::middles(machine, config)
                                             : decltype(detail::middles(machine, config)){};
  for (const auto &angle : turned_about) {
    if (angle)
      j.exact(*angle);
    else
      j.null();
  }
  j.end_array().key("steps").begin_array();
  for (const auto &limit : config.limits) {
    const auto far = space.is_valid() ? detail::farthest_between(machine, config, limit)
                                      : std::optional<double>();
    if (far)
      j.value(*far);
    else
      j.null();
  }
  j.end_array();
  j.end_object();
  return j.str();
}

namespace detail {
// (by reference: CI's cppcheck asks for an enum parameter to be one)
inline const char *reason_name(const linkage::Reason &reason) {
  constexpr std::array<const char *, 6> names{"inside", "invalid", "no_pose",
                                              "stops",  "limit",   "returning"};
  return names.at(static_cast<size_t>(reason));
}

/// A pose's or a move's answer, into an open object.
template <typename Space>
void answer_fields(Json &j, const Space &space, const typename Space::Check &check) {
  j.field("ok", check.ok()).field("reason", reason_name(check.reason));
  j.key("limit");
  if (check.reason == linkage::Reason::Limit)
    j.value(static_cast<int>(check.limit));
  else
    j.null();
  j.field("margin", check.margin).field("text", space.describe(check));
}

/// What a grid's cell or a path's point says of a pose: which limit refuses it, or one of these.
inline constexpr int kAllowed = -1, kPastStop = -2, kNoPose = -3;
template <typename Space> int refused_by(const Space &space, const typename Space::Pose &pose) {
  const auto check = space.check(pose);
  if (check.ok())
    return kAllowed;
  if (check.reason == linkage::Reason::Limit)
    return static_cast<int>(check.limit);
  return check.reason == linkage::Reason::Stops ? kPastStop : kNoPose;
}

/// A grid of cell centres over a rectangle, row by row from `min` (the first coordinate
/// fastest): {nx, ny, min, max, cells}, each cell what `pose_at` its centre is refused
/// by, null where there is no pose.
template <typename Space, typename PoseAt>
std::string grid_json(const Space &space, const V &min, const V &max, int nx, int ny,
                      const PoseAt &pose_at) {
  nx = std::clamp(nx, 1, 400);
  ny = std::clamp(ny, 1, 400);
  Json j;
  j.begin_object().field("nx", nx).field("ny", ny).field("min", min).field("max", max);
  j.key("cells").begin_array();
  for (int r = 0; r < ny; r++) {
    const double y = min.y() + (max.y() - min.y()) * (r + 0.5) / ny;
    for (int c = 0; c < nx; c++) {
      const double x = min.x() + (max.x() - min.x()) * (c + 0.5) / nx;
      if (const auto pose = pose_at(to<typename Space::Scalar>(V(x, y))))
        j.value(refused_by(space, *pose));
      else
        j.null();
    }
  }
  j.end_array().end_object();
  return j.str();
}

/// The joint angles the page gave, for a workspace.
template <typename Linkage> using Angles = std::array<double, kJoints<Linkage>>;

/// A linkage without its own stops.
template <std::floating_point T> FiveBar<T> without_stops(const FiveBar<T> &five) {
  auto config = five.config();
  config.knee_a.reset();
  config.knee_b.reset();
  return FiveBar<T>(config);
}
template <std::floating_point T> FourBar<T> without_stops(const FourBar<T> &four) {
  auto config = four.config();
  config.travel.reset();
  return FourBar<T>(config);
}

/// A pose's joint angles as the motors turn to them from others, as Workspace::check_move()
/// takes them: about the middle of the travel, or the shorter way where that is not known.
template <typename Linkage>
Angles<Linkage> turned_to(const Workspace<Linkage> &space, typename Linkage::Pose pose,
                          const Angles<Linkage> &from) {
  using T = typename Workspace<Linkage>::Scalar;
  auto near = joint_numbers<Linkage>(pose.q);
  for (size_t i = 0; i < near.size(); i++)
    near[i] = static_cast<double>(unwrap_angle(static_cast<T>(near[i]), static_cast<T>(from[i])));
  pose.q = joints_from<Linkage>(near);
  return joint_numbers<Linkage>(space.check_move(pose, pose).pose.q);
}

/// A workspace with only one of its limits (or all of them, for none of them).
template <typename Linkage> Workspace<Linkage> only(const Workspace<Linkage> &space, int limit) {
  auto config = space.config();
  if (limit >= 0 && static_cast<size_t>(limit) < config.limits.size())
    config.limits = {config.limits[static_cast<size_t>(limit)]};
  return {space.linkage(), std::move(config)};
}
} // namespace detail

/**
 * What a workspace says of the pose at joint angles: {pose, ok, reason, limit, margin,
 * text, margins, refused, bodies}. `reason` is "inside", "stops", "limit" (`limit` is which),
 * "no_pose" or "invalid", `margin` how far outside it is and `text` what refuses it;
 * `margins` how far inside each limit it is, in the limit's unit less what it keeps
 * (null where there is no telling: two parts overlap and one is not convex) and `refused`
 * whether it would refuse the pose by itself; and `bodies` where each body is, [x, y] and
 * its x axis. With no pose there (`pose` false) it is refused, as "no_pose", nothing is
 * known of the margins and there are no bodies. That can happen right at the edge of the reach
 * to a pose that inverse() gave, in float: its angles are rounded.
 */
template <typename Linkage>
std::string pose_json(const Workspace<Linkage> &space, const detail::Angles<Linkage> &q) {
  detail::Json j;
  const auto pose = space.linkage().forward(detail::joints_from<Linkage>(q));
  j.begin_object().field("pose", pose.has_value());
  if (!pose) {
    detail::answer_fields(j, space, {.reason = linkage::Reason::NoPose});
    j.key("margins").begin_array();
    for (size_t i = 0; i < space.config().limits.size(); i++)
      j.null();
    j.end_array().key("refused").begin_array();
    for (size_t i = 0; i < space.config().limits.size(); i++)
      j.value(false);
    j.end_array().key("bodies").begin_object().end_object();
  } else {
    detail::answer_fields(j, space, space.check(*pose));
    j.key("margins").begin_array();
    for (size_t i = 0; i < space.config().limits.size(); i++)
      j.value(space.margin(i, *pose));
    j.end_array().key("refused").begin_array();
    const auto machine = detail::without_stops(space.linkage());
    for (size_t i = 0; i < space.config().limits.size(); i++) {
      // (its stops are not this limit's doing)
      const Workspace<Linkage> alone(machine, detail::only(space, static_cast<int>(i)).config());
      const auto one = alone.check(*pose);
      j.value(one.reason == linkage::Reason::Limit || one.reason == linkage::Reason::Invalid);
    }
    j.end_array().key("bodies").begin_object();
    for (size_t i = 0; i < detail::kBodyNames.size(); i++) {
      const auto body = static_cast<linkage::Body>(i);
      if (!linkage::detail::Traits<Linkage>::has(body))
        continue;
      const auto frame = space.frame(*pose, body);
      j.key(detail::kBodyNames[i]).begin_array().value(frame.origin.x()).value(frame.origin.y());
      j.value(frame.along.x()).value(frame.along.y()).end_array();
    }
    j.end_object();
  }
  j.end_object();
  return j.str();
}

/**
 * What refuses the configured assembly over the plane, on reach_json()'s grid of the
 * tool's positions: {nx, ny, min, max, cells}, each cell the first limit that refuses
 * the pose there, -1 for a pose that is allowed, -2 for one past the linkage's stops, -3
 * where the links cannot close with every joint error, and null where the linkage does
 * not reach inside its stops. With \p limit >= 0 only that one counts (it is 0 then).
 */
template <std::floating_point T>
std::string tool_grid_json(const Workspace<FiveBar<T>> &space, const V &min, const V &max, int nx,
                           int ny, int limit = -1) {
  const auto some = detail::only(space, limit);
  return detail::grid_json(some, min, max, nx, ny,
                           [&](const Vector2d<T> &tool) { return some.linkage().inverse(tool); });
}

/// tool_grid_json() over the joint angles (q_a, q_b), rad: null where the configured
/// assembly does not close.
template <std::floating_point T>
std::string joint_grid_json(const Workspace<FiveBar<T>> &space, const V &min, const V &max, int nx,
                            int ny, int limit = -1) {
  const auto some = detail::only(space, limit);
  return detail::grid_json(some, min, max, nx, ny,
                           [&](const Vector2d<T> &q) { return some.linkage().forward(q); });
}

/// What refuses a four-bar's poses at each of path_json()'s points, as tool_grid_json()'s
/// cells: a list.
template <std::floating_point T>
std::string crank_json(const Workspace<FourBar<T>> &space, int steps, int limit = -1) {
  const auto some = detail::only(space, limit);
  const auto &four = some.linkage();
  detail::Json j;
  j.begin_array();
  steps = path_steps(steps);
  for (int i = 0; i <= steps; i++) {
    if (const auto pose = four.forward(path_angle(four, i, steps)))
      j.value(detail::refused_by(some, *pose));
    else
      j.null();
  }
  j.end_array();
  return j.str();
}

/**
 * Whether a machine may go from the pose at some joint angles to the one at others:
 * {pose, start, joints, line}. `start` is where the tool starts, and `joints` (the joints
 * moving together) and `line` (the tool on a straight line; null for a four-bar, whose tool
 * has one way) are each {ok, reason, limit, margin, text, inside, fraction, tool, path}: how
 * far it may go (`fraction`, and the `tool` there), whether all of that is inside the
 * workspace, and the way the tool would go to the end, `path`. `joints` also has the joint
 * angles it goes between as the motors turn them, `from` and `to`; `line` has the ones it comes
 * to, `to`, which can be a turn away from those. {pose: false, start} when one
 * of the poses is none, with `start` null if it is the first.
 */
template <typename Linkage>
std::string moves_json(const Workspace<Linkage> &space, const detail::Angles<Linkage> &from,
                       const detail::Angles<Linkage> &to) {
  using Traits = linkage::detail::Traits<Linkage>;
  using T = typename Traits::Scalar;
  constexpr int kPieces = 60;
  const auto &machine = space.linkage();
  const auto start = machine.forward(detail::joints_from<Linkage>(from));
  const auto end = machine.forward(detail::joints_from<Linkage>(to));
  detail::Json j;
  j.begin_object().field("pose", start.has_value() && end.has_value()).key("start");
  if (start)
    j.value(start->tool);
  else
    j.null();
  if (!start || !end)
    return j.end_object().str();
  const auto fields = [&](const typename Workspace<Linkage>::Move &move) {
    j.begin_object();
    detail::answer_fields(j, space, move.check);
    j.field("inside", move.inside).field("fraction", move.fraction).field("tool", move.pose.tool);
  };
  const auto move = space.check_move(*start, *end);
  const auto first = detail::joint_numbers<Linkage>(space.check_move(*start, *start).pose.q);
  auto last = detail::turned_to(space, *end, first);
  // half a turn from the middle both ways round are as near: the one that it went
  const auto stopped = detail::joint_numbers<Linkage>(move.pose.q);
  constexpr double turn = 2 * std::numbers::pi;
  for (size_t i = 0; i < last.size() && move.fraction > 0; i++) {
    const double went = first[i] + (stopped[i] - first[i]) / static_cast<double>(move.fraction);
    last[i] += turn * std::round((went - last[i]) / turn);
  }
  const auto angles = [&](const char *key, const detail::Angles<Linkage> &q) {
    j.key(key).begin_array();
    for (const double angle : q)
      j.exact(angle);
    j.end_array();
  };
  j.key("joints");
  fields(move);
  angles("from", first);
  angles("to", last);
  j.key("path").begin_array();
  for (int i = 0; i <= kPieces; i++) {
    detail::Angles<Linkage> q{};
    for (size_t n = 0; n < q.size(); n++)
      q[n] = first[n] + (last[n] - first[n]) * i / kPieces;
    if (const auto pose = machine.forward(detail::joints_from<Linkage>(q)))
      j.value(pose->tool);
    else
      j.null();
  }
  j.end_array().end_object();
  j.key("line");
  if constexpr (Traits::kJoints == 2) {
    const auto line = space.check_line(*start, Vector2d<T>(end->tool));
    fields(line);
    angles("to", detail::joint_numbers<Linkage>(line.pose.q));
    j.key("path").begin_array().value(start->tool).value(end->tool).end_array().end_object();
  } else {
    j.null();
  }
  j.end_object();
  return j.str();
}
} // namespace espp::linkage_console
