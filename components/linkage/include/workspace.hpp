#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <limits>
#include <optional>
#include <string>
#include <string_view>
#include <type_traits>
#include <utility>
#include <variant>
#include <vector>

#include "angle.hpp"
#include "detail/linkage_math.hpp"
#include "detail/linkage_traits.hpp"
#include "detail/outline.hpp"
#include "five_bar.hpp"
#include "four_bar.hpp"
#include "linkage_parts.hpp"
#include "linkage_types.hpp"
#include "workspace_limits.hpp"

namespace espp {
/**
 * @brief The poses a machine built on a linkage may take, which are usually far
 *        fewer than the linkage can reach.
 *
 * FiveBar and FourBar know links as lines. A machine has pins its links cannot
 * pass, parts that hit each other or the frame, stops, loads its drives cannot
 * hold everywhere, and a calibration that is a degree or two out. A Workspace is
 * the linkage with all of those as a list of named limits, and a pose is in it
 * when it is inside every one:
 *
 * | Limit | Keeps |
 * |---|---|
 * | linkage::JointRange | one joint in its travel |
 * | linkage::JointRegion | both joints in an outline, for stops that depend on each other |
 * | linkage::PointRegion | a point (the tool) in an outline, or out of one |
 * | linkage::PointSide | a point on its side of a link another part cannot pass |
 * | linkage::Clearance | two parts apart: links, pins, wheels, the frame |
 * | linkage::Conditioning | away from the singular poses |
 * | linkage::HoldingTorque | where the drives can hold a load |
 * | Workspace::Custom | whatever a function of the pose says |
 *
 * The linkage's own stops (FiveBar's knee ranges, FourBar's travel) always
 * count.
 *
 * <b>It refuses, and says why.</b> check() gives the first limit a pose is outside,
 * by name and by how much. Nothing is clamped to the nearest allowed pose, and
 * whatever cannot be worked out (a configuration that is not valid, a pose that
 * is not finite) is refused.
 *
 * <b>Moves.</b> Two poses in the workspace may have none between them: it is rarely
 * convex. check_move() checks the way there with the joints moving together, and
 * check_line() with the tool on a straight line. They look every Config::max_step
 * of joint travel, not in between, so leave at least half that much motion of
 * the fastest point as Limit::keep where a limit is thin.
 *
 * <b>Getting back in.</b> A machine is found outside after a push, a brake that
 * settles, or a limit that was tightened. Refusing every move would leave it
 * there, so a move that starts outside a limit may carry on while it never gets
 * further out of it (holding still does not), and once back inside stays in; every
 * other limit holds as usual. Move::inside tells such a move from an ordinary
 * one. Where a limit cannot say which way is out (parts that cross in the
 * model), every move is refused.
 *
 * <b>Calibration.</b> With Config::joint_error, a pose has to be allowed with every
 * joint off by that much either way, not only as commanded.
 *
 * \section workspace_margins Margins
 *
 * Every limit \f$i\f$ measures a pose as a margin \f$m_i\f$, how far inside it is
 * in the limit's own unit, less the limit's Limit::keep. The workspace is
 * \f[
 *   \{\, \mathbf{q} : m_i(\mathbf{q} + \boldsymbol{\delta}) \ge 0
 *      \;\mbox{for every limit}\; i \;\mbox{and}\;
 *      \delta_j \in \{-e_j, 0, e_j\} \,\}
 * \f]
 * with \f$e_j\f$ the joint error; that is the pose and the corners of the error
 * box, five poses for a five-bar. On a move sampled at \f$\mathbf{q}_0,
 * \mathbf{q}_1, \ldots\f$ sample \f$k\f$ is allowed when
 * \f[
 *   m_i(\mathbf{q}_k) \ge \min\left(0,\; \max_{j < k} m_i(\mathbf{q}_j)\right)
 * \f]
 * which is \f$m_i \ge 0\f$ once the move has been inside, and until then only ever
 * inward. Comparisons allow the solver's rounding, so a pose exactly on a limit
 * is in.
 *
 * <b>What it does not cover.</b> It is geometry and statics in one plane: not the
 * distance a moving mass takes to stop, how far parts bend, anything that is not
 * in the limits (people, cables, a cushion), nor what happens between two
 * linkages (linkage::gap() measures parts of both). It runs on the controller it
 * protects, so it does not replace mechanical stops or a separate safety monitor.
 *
 * check() and the moves do not allocate, and a Workspace does not change after
 * construction, so tasks can share one (a Custom limit's function must then be
 * safe to call from each).
 *
 * \section workspace_ex1 Example
 * \snippet linkage_example.cpp workspace example
 *
 * @tparam Linkage FiveBar or FourBar, in float or double.
 */
template <typename Linkage> class Workspace {
  using Traits = linkage::detail::Traits<Linkage>;

public:
  using Scalar = typename Traits::Scalar; ///< float or double
  using Vector = Vector2d<Scalar>;        ///< A point or direction in the plane.
  using Pose = typename Linkage::Pose;    ///< The linkage's pose.
  using Joints = typename Traits::Joints; ///< Its joint angles, rad: (q_a, q_b), or the crank's.
  using Reason = linkage::Reason;         ///< What refused a pose.

  static constexpr size_t kMaxLimits = 32; ///< The most limits one may have.

  /// A limit of your own: a pose's margin, < 0 outside (not finite refuses it).
  using Custom = std::function<Scalar(const Pose &)>;
  /// What a limit checks.
  using Rule = std::variant<linkage::JointRange<Scalar>, linkage::JointRegion<Scalar>,
                            linkage::PointRegion<Scalar>, linkage::PointSide<Scalar>,
                            linkage::Clearance<Scalar>, linkage::Conditioning<Scalar>,
                            linkage::HoldingTorque<Scalar>, Custom>;

  /// @brief One limit.
  struct Limit {
    std::string name{}; ///< what to call it when it refuses: "seat to battery"
    Rule rule{};        ///< what it checks
    Scalar keep{0};     ///< how far inside to stay, in the rule's unit (the gap to leave)
  };

  /// @brief The limits, and how to apply them.
  struct Config {
    /// All of them must hold. They are checked in this order, so put the cheap
    /// ones first (parts with many corners last).
    std::vector<Limit> limits{};
    /// How far each joint's calibration may be out, rad, >= 0.
    Joints joint_error{};
    /// The middle of each joint's travel, rad: its motor turns the way between two
    /// angles that keeps within half a turn of this (as JointMap::wrap_center).
    /// Without it: the middle of the joint's range or region limit, or of a
    /// four-bar's travel; with none of those, the shorter way round.
    std::optional<Joints> center{};
    /// The most a joint turns between two poses checked on a move, rad.
    Scalar max_step{Scalar(0.0043633231)}; // 0.25 degrees

    /// @brief The same limits in another floating point type (kept in double, for
    ///        a microcontroller's float). A Custom limit's function is not
    ///        converted: set it again, or the workspace is not valid.
    template <typename Other> typename Workspace<Other>::Config cast() const {
      using U = typename Workspace<Other>::Scalar;
      typename Workspace<Other>::Config c;
      c.limits.reserve(limits.size());
      for (const auto &l : limits) {
        auto rule = std::visit(
            [](const auto &r) -> typename Workspace<Other>::Rule {
              if constexpr (std::is_same_v<std::decay_t<decltype(r)>, Custom>)
                return typename Workspace<Other>::Custom{};
              else
                return r.template cast<U>();
            },
            l.rule);
        c.limits.push_back(
            {.name = l.name, .rule = std::move(rule), .keep = static_cast<U>(l.keep)});
      }
      const auto joints = [](const Joints &q) {
        std::array<U, Traits::kJoints> out{};
        for (size_t i = 0; i < out.size(); i++)
          out[i] = static_cast<U>(Traits::joint(q, i));
        return linkage::detail::Traits<Other>::joints(out);
      };
      c.joint_error = joints(joint_error);
      if (center)
        c.center = joints(*center);
      c.max_step = static_cast<U>(max_step);
      return c;
    }
  };

  /// @brief A pose's answer.
  struct Check {
    Reason reason{Reason::Invalid}; ///< what refused it
    size_t limit{0};                ///< which of Config::limits, for Reason::Limit
    /// How far outside it is, < 0, in that limit's unit (rad for Stops); 0 when it
    /// is inside or that is not known.
    Scalar margin{0};
    /// Whether it is allowed.
    bool ok() const { return reason == Reason::Inside; }
  };

  /// @brief A move's answer.
  struct Move {
    Check check{};      ///< whether all of it is allowed, or what stops it
    Scalar fraction{0}; ///< how far along it is allowed, 0 to 1
    Pose pose{};        ///< the pose there, with its joint angles as the motors turn them
    /// Whether every pose of it (up to there) is inside the workspace: false for a
    /// move that starts outside and heads back in.
    bool inside{false};
    /// Whether all of it is allowed.
    bool ok() const { return check.ok(); }
  };

  /**
   * @brief The workspace of a machine.
   * @param linkage Its linkage.
   * @param config Its limits; when they are not usable (see is_valid()) every pose
   *        is refused.
   */
  Workspace(const Linkage &linkage, Config config)
      : linkage_(linkage)
      , config_(std::move(config))
      , valid_(usable())
      , length_tolerance_(linkage::detail::length_tolerance(Traits::size(linkage_))) {
    if (valid_)
      prepare();
  }

  /// @brief The linkage.
  const Linkage &linkage() const { return linkage_; }
  /// @brief The limits.
  const Config &config() const { return config_; }

  /**
   * @brief Whether the linkage and every limit are usable: outlines that enclose
   *        an area, joints, points and bodies this linkage has, parts on
   *        different bodies, finite numbers, a function in every Custom limit,
   *        at most kMaxLimits limits.
   */
  bool is_valid() const { return valid_; }

  /**
   * @brief Whether a pose is in the workspace.
   * @param pose A pose of this linkage (from forward() or inverse()).
   * @return The answer: ok(), or the first limit it is outside and by how much.
   *         A pose exactly on a limit is inside.
   */
  Check check(const Pose &pose) const {
    if (!valid_)
      return {};
    if (!Traits::finite(pose))
      return {.reason = Reason::NoPose};
    Check found = check_one(pose);
    if (!found.ok())
      return found;
    size_t missing = 0;
    each_error(pose, [&](const std::optional<Pose> &p) {
      if (!p)
        missing++;
      else if (found.ok())
        found = check_one(*p);
    });
    if (found.ok() && missing > 0)
      return {.reason = Reason::NoPose, .margin = -static_cast<Scalar>(missing)};
    return found;
  }

  /**
   * @brief How far inside one limit a pose is, whatever the others say.
   * @param limit Which of Config::limits.
   * @param pose A pose of this linkage.
   * @return The margin in the limit's unit, less its keep, with the joint error at
   *         its worst; < 0 outside. NaN when the workspace is not valid, the pose
   *         is not finite or there is no such limit.
   */
  Scalar margin(size_t limit, const Pose &pose) const {
    if (!valid_ || limit >= config_.limits.size() || !Traits::finite(pose))
      return std::numeric_limits<Scalar>::quiet_NaN();
    Scalar worst = measure(limit, pose, std::numeric_limits<Scalar>::infinity());
    each_error(pose, [&](const std::optional<Pose> &p) {
      if (p)
        worst = lower(worst, measure(limit, *p, std::numeric_limits<Scalar>::infinity()));
    });
    return worst;
  }

  /**
   * @brief The pose in the workspace that puts the tool at a position.
   * @param tool The tool position.
   * @return The pose, or nothing when the linkage cannot reach it or the
   *         workspace refuses it.
   */
  std::optional<Pose> inverse(const Vector &tool) const requires(Traits::kJoints == 2) {
    const auto pose = Traits::solve(linkage_, tool);
    if (!pose || !check(*pose).ok())
      return std::nullopt;
    return pose;
  }

  /**
   * @brief The pose in the workspace whose tool has a coordinate.
   * @param axis The direction the coordinate is along, as FourBar::inverse().
   * @param value The tool's position along it.
   * @return The pose; nothing when there is none in the workspace, or more than
   *         one. A limit that rules out the others settles which of a four-bar's
   *         crank angles is meant.
   */
  std::optional<Pose> inverse(const Vector &axis, Scalar value) const
      requires(Traits::kJoints == 1) {
    std::optional<Pose> found;
    for (const auto &pose : linkage_.inverse_all(axis, value)) {
      if (!check(pose).ok())
        continue;
      if (found)
        return std::nullopt;
      found = pose;
    }
    return found;
  }

  /**
   * @brief Check the way between two poses with the joints moving together, each
   *        at a constant share of its travel.
   * @param from Where the machine is. It may be outside (see the class docs).
   * @param to Where to go. When \p from is outside, the move may end outside too,
   *        nearer: check(to) tells.
   * @return Whether all of it is allowed; if not, what stops it and how far it may
   *         go.
   */
  Move check_move(const Pose &from, const Pose &to) const {
    Move move;
    Floors floors;
    if (!begin(from, floors, move))
      return move;
    if (!Traits::finite(to)) {
      move.check = {.reason = Reason::NoPose};
      return move;
    }
    std::array<Scalar, Traits::kJoints> start{}, turn{};
    Scalar most = 0;
    for (size_t i = 0; i < start.size(); i++) {
      start[i] = motor_angle(Traits::joint(from.q, i), i, Traits::joint(from.q, i));
      turn[i] = motor_angle(Traits::joint(to.q, i), i, start[i]) - start[i];
      most = std::max(most, std::abs(turn[i]));
    }
    const auto steps = static_cast<size_t>(std::ceil(most / config_.max_step));
    for (size_t k = 1; k <= steps; k++) {
      const Scalar along = static_cast<Scalar>(k) / static_cast<Scalar>(steps);
      std::array<Scalar, Traits::kJoints> q{};
      for (size_t i = 0; i < q.size(); i++)
        q[i] = start[i] + turn[i] * along;
      const auto pose = linkage_.forward(Traits::joints(q));
      if (!advance(pose, along, floors, move))
        return move;
    }
    move.fraction = 1;
    return move;
  }

  /**
   * @brief Check the way to a tool position along a straight line.
   * @param from Where the machine is. It may be outside (see the class docs).
   * @param to Where the tool is to go.
   * @return Whether all of it is allowed; if not, what stops it and how far it may
   *         go. A line that needs a joint to jump (through a singular pose, or a
   *         whole turn round its travel) is stopped there, as Reason::NoPose.
   */
  Move check_line(const Pose &from, const Vector &to) const requires(Traits::kJoints == 2) {
    Move move;
    Floors floors;
    if (!begin(from, floors, move))
      return move;
    const Vector along = to - from.tool;
    const Scalar length = along.magnitude();
    if (!std::isfinite(length)) {
      move.check = {.reason = Reason::NoPose};
      return move;
    }
    // a step of the tool that turns the joints by about max_step, halved where
    // they turn faster
    const Scalar tool_step = config_.max_step * Traits::size(linkage_) / 4;
    const Scalar longest = length > tool_step ? tool_step / length : Scalar(1);
    const Scalar shortest = longest / 4096;
    Scalar done = 0, step = longest;
    while (done < 1) {
      const Scalar next = done + step >= 1 ? Scalar(1) : done + step;
      auto pose = Traits::solve(linkage_, next == 1 ? to : from.tool + along * next);
      if (pose) {
        std::array<Scalar, Traits::kJoints> q{};
        Scalar most = 0;
        for (size_t i = 0; i < q.size(); i++) {
          const Scalar last = Traits::joint(move.pose.q, i);
          q[i] = motor_angle(Traits::joint(pose->q, i), i, last);
          most = std::max(most, std::abs(q[i] - last));
        }
        pose->q = Traits::joints(q);
        if (most > config_.max_step) {
          if (step > shortest && next > done) {
            step /= 2;
            continue;
          }
          pose.reset(); // a jump, however short the step
        }
      }
      if (!advance(pose, next, floors, move))
        return move;
      done = next;
      step = std::min(step * 2, longest);
    }
    move.fraction = 1;
    return move;
  }

  /**
   * @brief What an answer says, for a log or a screen.
   * @param answer An answer of this workspace.
   * @return The limit's name, or what else refused it. Valid as long as the
   *         workspace.
   */
  std::string_view describe(const Check &answer) const {
    switch (answer.reason) {
    case Reason::Inside:
      return "inside the workspace";
    case Reason::NoPose:
      return "the links cannot get there";
    case Reason::Stops:
      return "past the linkage's stops";
    case Reason::Limit:
      return answer.limit < config_.limits.size()
                 ? std::string_view(config_.limits[answer.limit].name)
                 : std::string_view("no such limit");
    default:
      return "the workspace is not valid";
    }
  }

  /// @brief Where a body of the linkage is in a pose: for drawing a part, or for
  ///        linkage::Part::from_drawing().
  linkage::Frame<Scalar> frame(const Pose &pose, linkage::Body body) const {
    return Traits::frame(linkage_, pose, body);
  }

protected:
  /// Where each margin sits: whether the links close, the linkage's stops, then the limits.
  static constexpr size_t kClosing = 0, kStops = 1, kFirstLimit = 2;
  using Margins = std::array<Scalar, kMaxLimits + kFirstLimit>;

  /// The least each margin may be from here on a move.
  struct Floors {
    Margins least{};
  };

  /// What is worked out once about a limit.
  struct Prepared {
    linkage::Bounds<Scalar> a{}, b{}; ///< round a Clearance's parts
    Vector middle{};                  ///< of a JointRegion
  };

  /// The lower of two margins; NaN if either is.
  static Scalar lower(const Scalar &a, const Scalar &b) { return std::isnan(a) || a < b ? a : b; }

  bool usable() const {
    if (!linkage_.is_valid() || config_.limits.size() > kMaxLimits ||
        !(config_.max_step >= Scalar(1e-5)) || !std::isfinite(config_.max_step))
      return false;
    for (size_t i = 0; i < Traits::kJoints; i++) {
      const Scalar error = Traits::joint(config_.joint_error, i);
      if (!std::isfinite(error) || error < 0 ||
          (config_.center && !std::isfinite(Traits::joint(*config_.center, i))))
        return false;
    }
    return std::all_of(config_.limits.begin(), config_.limits.end(), [](const Limit &l) {
      return std::isfinite(l.keep) &&
             std::visit([](const auto &rule) { return usable_rule(rule); }, l.rule);
    });
  }
  static bool usable_rule(const Custom &rule) { return static_cast<bool>(rule); }
  static bool usable_rule(const linkage::PointRegion<Scalar> &rule) {
    return rule.is_valid() && Traits::has(rule.point);
  }
  static bool usable_rule(const linkage::PointSide<Scalar> &rule) {
    return rule.is_valid() && Traits::has(rule.start) && Traits::has(rule.end) &&
           Traits::has(rule.point);
  }
  static bool usable_rule(const linkage::Clearance<Scalar> &rule) {
    return rule.is_valid() && Traits::has(rule.a.body) && Traits::has(rule.b.body);
  }
  static bool usable_rule(const linkage::Conditioning<Scalar> &rule) { return rule.is_valid(); }
  template <typename Joint> static bool usable_rule(const Joint &rule) {
    return rule.is_valid(Traits::kJoints);
  }

  /// Work out what does not change, once.
  void prepare() {
    prepared_.resize(config_.limits.size());
    for (size_t i = 0; i < Traits::kJoints; i++) {
      if (config_.center)
        center_[i] = Traits::joint(*config_.center, i);
      else
        center_[i] = Traits::middle(linkage_, i);
    }
    for (size_t n = 0; n < config_.limits.size(); n++) {
      const auto &rule = config_.limits[n].rule;
      if (const auto *clearance = std::get_if<linkage::Clearance<Scalar>>(&rule)) {
        prepared_[n].a = linkage::Bounds<Scalar>::of(clearance->a);
        prepared_[n].b = linkage::Bounds<Scalar>::of(clearance->b);
      } else if (const auto *region = std::get_if<linkage::JointRegion<Scalar>>(&rule)) {
        const auto box = linkage::detail::box_of(region->outline);
        prepared_[n].middle = (box.min + box.max) / Scalar(2);
        for (size_t i = 0; i < Traits::kJoints; i++) {
          if (!center_[i])
            center_[i] = prepared_[n].middle[i];
        }
      } else if (const auto *range = std::get_if<linkage::JointRange<Scalar>>(&rule)) {
        if (!center_[range->joint])
          center_[range->joint] = (range->range.min + range->range.max) / 2;
      }
    }
  }

  /// A joint's angle as its motor would turn to it, from another it is at.
  Scalar motor_angle(Scalar angle, size_t joint, Scalar from) const {
    return unwrap_angle(angle, center_[joint].value_or(from));
  }

  /// Visit the poses with each joint off by its error, either way: the corners of
  /// the box round this one (nothing with no error).
  template <typename Visit> void each_error(const Pose &pose, const Visit &visit) const {
    std::array<Scalar, Traits::kJoints> error{};
    size_t off = 0; // a bit for each joint that has one
    for (size_t i = 0; i < error.size(); i++) {
      error[i] = Traits::joint(config_.joint_error, i);
      if (error[i] > 0)
        off |= size_t(1) << i;
    }
    if (off == 0)
      return;
    for (size_t signs = 0; signs < (size_t(1) << error.size()); signs++) {
      if ((signs & ~off) != 0)
        continue; // the same corner twice
      std::array<Scalar, Traits::kJoints> q{};
      for (size_t i = 0; i < q.size(); i++)
        q[i] = Traits::joint(pose.q, i) + ((signs >> i) & 1 ? -error[i] : error[i]);
      visit(linkage_.forward(Traits::joints(q)));
    }
  }

  /// The first limit one pose is outside.
  Check check_one(const Pose &pose) const {
    const Scalar stops = Traits::stops(linkage_, pose);
    if (!(stops >= -rounding(kStops, pose)))
      return {.reason = Reason::Stops, .margin = stops};
    for (size_t i = 0; i < config_.limits.size(); i++) {
      const Scalar m = measure(i, pose, Scalar(0));
      if (!(m >= -rounding(i + kFirstLimit, pose)))
        return {.reason = Reason::Limit, .limit = i, .margin = m};
    }
    return {.reason = Reason::Inside};
  }

  /// Every margin of a pose, the joint error at its worst.
  Margins measure_all(const Pose &pose) const {
    Margins margins{};
    const auto add = [&](const Pose &p) {
      margins[kStops] = lower(margins[kStops], Traits::stops(linkage_, p));
      for (size_t i = 0; i < config_.limits.size(); i++)
        margins[i + kFirstLimit] = lower(margins[i + kFirstLimit], measure(i, p, Scalar(0)));
    };
    std::fill(margins.begin() + kStops, margins.end(), std::numeric_limits<Scalar>::infinity());
    add(pose);
    each_error(pose, [&](const std::optional<Pose> &p) {
      if (p)
        add(*p);
      else
        margins[kClosing] -= 1; // one more corner of the error box the links cannot reach
    });
    return margins;
  }

  /// One limit's margin for one pose. One of `enough` or more need not be exact.
  Scalar measure(size_t limit, const Pose &pose, const Scalar &enough) const {
    const auto &l = config_.limits[limit];
    return std::visit(
               [&](const auto &rule) {
                 return margin_of(rule, prepared_[limit], pose, enough + l.keep);
               },
               l.rule) -
           l.keep;
  }
  Scalar margin_of(const Custom &rule, const Prepared &, const Pose &pose, const Scalar &) const {
    return rule(pose);
  }
  Scalar margin_of(const linkage::JointRange<Scalar> &rule, const Prepared &, const Pose &pose,
                   const Scalar &) const {
    return rule.range.depth(Traits::joint(pose.q, rule.joint));
  }
  Scalar margin_of(const linkage::JointRegion<Scalar> &rule, const Prepared &prepared,
                   const Pose &pose, const Scalar &enough) const {
    Vector at; // is_valid() has made sure there are two joints
    for (size_t i = 0; i < Traits::kJoints; i++)
      at[i] = unwrap_angle(Traits::joint(pose.q, i), prepared.middle[i]);
    return linkage::detail::depth_in(rule.outline, at, true, enough);
  }
  Scalar margin_of(const linkage::PointRegion<Scalar> &rule, const Prepared &, const Pose &pose,
                   const Scalar &enough) const {
    return linkage::detail::depth_in(rule.outline, Traits::point(linkage_, pose, rule.point),
                                     !rule.keep_out, enough);
  }
  Scalar margin_of(const linkage::PointSide<Scalar> &rule, const Prepared &, const Pose &pose,
                   const Scalar &) const {
    const Vector start = Traits::point(linkage_, pose, rule.start);
    const Vector along = (Traits::point(linkage_, pose, rule.end) - start).normalized();
    const Scalar left = along.cross(Traits::point(linkage_, pose, rule.point) - start);
    return rule.side == linkage::Side::Left ? left : -left;
  }
  Scalar margin_of(const linkage::Clearance<Scalar> &rule, const Prepared &prepared,
                   const Pose &pose, const Scalar &enough) const {
    return linkage::gap(rule.a, frame(pose, rule.a.body), prepared.a, rule.b,
                        frame(pose, rule.b.body), prepared.b, enough);
  }
  Scalar margin_of(const linkage::Conditioning<Scalar> &rule, const Prepared &, const Pose &pose,
                   const Scalar &) const {
    const auto sines = Traits::sines(linkage_, pose);
    return lower(sines[0] - rule.holding, sines[1] - rule.moving);
  }
  Scalar margin_of(const linkage::HoldingTorque<Scalar> &rule, const Prepared &, const Pose &pose,
                   const Scalar &) const {
    const auto torques = Traits::torques(linkage_, pose, rule.force);
    if (!torques) // singular: no torque holds it
      return -std::numeric_limits<Scalar>::infinity();
    Scalar spare = std::numeric_limits<Scalar>::infinity();
    for (size_t i = 0; i < torques->size(); i++)
      spare = lower(spare, rule.max[i] - std::abs((*torques)[i]));
    return spare;
  }

  /// How far a margin can round past its limit.
  Scalar rounding(size_t index, const Pose &pose) const {
    constexpr Scalar epsilon = std::numeric_limits<Scalar>::epsilon();
    const auto angle = [&] {
      Scalar most = 1;
      for (size_t i = 0; i < Traits::kJoints; i++)
        most = std::max(most, std::abs(Traits::joint(pose.q, i)));
      return Scalar(64) * epsilon * most;
    };
    if (index == kClosing)
      return 0;
    if (index == kStops)
      return angle();
    const auto &rule = config_.limits[index - kFirstLimit].rule;
    if (std::holds_alternative<Custom>(rule))
      return 0;
    if (std::holds_alternative<linkage::JointRange<Scalar>>(rule) ||
        std::holds_alternative<linkage::JointRegion<Scalar>>(rule))
      return angle();
    if (std::holds_alternative<linkage::Conditioning<Scalar>>(rule))
      return Scalar(256) * epsilon;
    if (const auto *torque = std::get_if<linkage::HoldingTorque<Scalar>>(&rule)) {
      Scalar most = 0;
      for (size_t i = 0; i < Traits::kJoints; i++)
        most = std::max(most, torque->max[i]);
      return Scalar(256) * epsilon * most;
    }
    return length_tolerance_;
  }

  /// The answer for a margin that is too low.
  static Check refusal(size_t index, const Scalar &by) {
    if (index == kClosing)
      return {.reason = Reason::NoPose, .margin = by};
    if (index == kStops)
      return {.reason = Reason::Stops, .margin = by};
    return {.reason = Reason::Limit, .limit = index - kFirstLimit, .margin = by};
  }

  /// Start a move from a pose, which may be outside.
  bool begin(const Pose &from, Floors &floors, Move &move) const {
    move.pose = from;
    if (!valid_)
      return false;
    if (!Traits::finite(from)) {
      move.check = {.reason = Reason::NoPose};
      return false;
    }
    std::array<Scalar, Traits::kJoints> q{};
    for (size_t i = 0; i < q.size(); i++)
      q[i] = motor_angle(Traits::joint(from.q, i), i, Traits::joint(from.q, i));
    move.pose.q = Traits::joints(q);
    const Margins margins = measure_all(from);
    move.inside = true;
    for (size_t i = 0; i < config_.limits.size() + kFirstLimit; i++) {
      if (std::isnan(margins[i]) || margins[i] == -std::numeric_limits<Scalar>::infinity()) {
        // no telling which way is out
        move.inside = false;
        move.check = refusal(i, margins[i]);
        return false;
      }
      floors.least[i] = std::min(margins[i], Scalar(0));
      if (!(margins[i] >= -rounding(i, from)))
        move.inside = false;
    }
    move.check = {.reason = Reason::Inside};
    return true;
  }

  /// Go on to the next pose of a move, if it is allowed.
  bool advance(const std::optional<Pose> &pose, const Scalar &fraction, Floors &floors,
               Move &move) const {
    if (!pose) {
      move.check = {.reason = Reason::NoPose};
      return false;
    }
    const Margins margins = measure_all(*pose);
    bool inside = move.inside;
    for (size_t i = 0; i < config_.limits.size() + kFirstLimit; i++) {
      const Scalar slack = rounding(i, *pose);
      if (!(margins[i] >= floors.least[i] - slack)) {
        move.check = refusal(i, margins[i]);
        return false;
      }
      inside = inside && margins[i] >= -slack;
    }
    for (size_t i = 0; i < config_.limits.size() + kFirstLimit; i++)
      floors.least[i] = std::min(std::max(floors.least[i], margins[i]), Scalar(0));
    move.pose = *pose;
    move.fraction = fraction;
    move.inside = inside;
    return true;
  }

  Linkage linkage_;
  Config config_;
  // worked out once, since neither changes
  bool valid_{false};
  Scalar length_tolerance_{};
  std::vector<Prepared> prepared_{};
  std::array<std::optional<Scalar>, Traits::kJoints> center_{};
};
} // namespace espp
