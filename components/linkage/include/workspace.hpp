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
 * | Workspace::Custom | whatever a function of the pose measures: >= 0 where it is allowed |
 *
 * The linkage's own stops (FiveBar's knee ranges, FourBar's travel) always
 * count.
 *
 * <b>It refuses, and says why.</b> check() gives the first limit a pose is outside,
 * by name and by how much. Nothing is clamped to the nearest allowed pose, and
 * whatever cannot be worked out (a configuration that is not valid, a pose that
 * is not finite or not this linkage's) is refused. Limits that cannot limit
 * anything make the whole workspace not valid: is_valid() and problem(). One that
 * is only wrong cannot be told, so check on the machine or its CAD that each limit
 * refuses a pose it should.
 *
 * <b>Moves.</b> Two poses in the workspace may have none between them: it is rarely
 * convex. check_move() checks the way there with the joints moving together, and
 * check_line() with the tool on a straight line. They look at poses close to each
 * other, not in between: the joints at most Config::max_step apart, and the tool at
 * most that (in rad) times the linkage's size, its links' lengths added up. With
 * 0.25 degrees and 1 m of links that is 4 mm, a quarter of it on a line. Where a
 * limit is thinner than that, leave as much as Limit::keep.
 *
 * Which way round a joint turns is its motor's business: set Config::center to each
 * JointMap::wrap_center, or the way that is checked may not be the way that is
 * driven.
 *
 * <b>Getting back in.</b> A machine is found outside after a push, a brake that
 * settles, or a limit that was tightened. Refusing every move would leave it
 * there, so a move that starts outside a limit may carry on while it never gets
 * further out of it (holding still does not), and once back inside stays in; every
 * other limit holds as usual. Move::inside tells such a move from an ordinary
 * one, and Reason::Returning one that ends still outside. Where a limit cannot say
 * which way is out (a part right through one that is not convex), every move is
 * refused.
 *
 * Out is the nearest way out, because a pose does not tell which side the machine
 * came from. More than halfway through a thin wall, that is the far side of it. So
 * draw what must not be passed at least twice as deep as the machine can be pushed
 * into it: a zone over everything behind the wall, a part as thick as the frame it
 * belongs to.
 *
 * <b>Calibration.</b> With Config::joint_error, a pose has to be allowed with either
 * or both joints off by that much either way, not only as commanded. Those poses
 * are checked and nothing between them, so something smaller than the distance the
 * error moves the tool can be missed: leave that much as Limit::keep round it.
 *
 * \section workspace_margins Margins
 *
 * Every limit \f$i\f$ measures a pose as a margin \f$m_i\f$, how far inside it is
 * in the limit's own unit, less the limit's Limit::keep. The workspace is
 * \f[
 *   \{\, \mathbf{q} : m_i(\mathbf{q} + \boldsymbol{\delta}) \ge 0
 *      \;\mbox{for every limit}\; i \;\mbox{and every}\;
 *      \delta_j \in \{-e_j, 0, e_j\} \,\}
 * \f]
 * with \f$e_j\f$ the joint error: nine poses for a five-bar, three for a four-bar.
 * On a move sampled at \f$\mathbf{q}_0, \mathbf{q}_1, \ldots\f$ sample \f$k\f$ is
 * allowed when
 * \f[
 *   m_i(\mathbf{q}_k) \ge \min\left(0,\; \max_{j < k} m_i(\mathbf{q}_j)\right)
 * \f]
 * which is \f$m_i \ge 0\f$ once the move has been inside, and until then only ever
 * inward. Of the poses with an error, one the links cannot close in counts as
 * further out than any other. Comparisons allow the solver's rounding, so a pose
 * exactly on a limit is in.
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

  static constexpr Scalar kMaxStep{Scalar(0.09)}; ///< The most Config::max_step may be: 5 deg.
  /// The furthest a corner of a limit may be, in sizes of the linkage (its links'
  /// lengths added up): further is not in the linkage's unit.
  static constexpr Scalar kFarthest{100};
  /// The largest angle in a limit or Config::center, rad: 8 turns. More is in degrees.
  static constexpr Scalar kLargestAngle{50};

  /**
   * @brief A limit of your own: a function that measures a pose.
   *
   * It returns the pose's margin, how far inside the limit it is, in a unit of its
   * own: >= 0 is allowed, < 0 is outside by that much, and what is not finite is
   * refused. A yes or no is not a margin (both are >= 0), so a function that
   * returns bool does not compile; nor could a machine found outside tell from it
   * which way is out. It should change smoothly with the pose, and rounding of
   * 256 epsilon is allowed for, as for a length or an angle in SI units.
   */
  class Custom {
  public:
    Custom() = default;
    /// @param function Takes a const Pose &, returns its margin.
    template <typename Function>
    requires(!std::is_same_v<std::remove_cvref_t<Function>, Custom> &&
             std::is_invocable_v<std::remove_cvref_t<Function> &, const Pose &>)
        Custom(Function &&function)
        : function_(std::forward<Function>(function)) {
      using Margin = std::invoke_result_t<std::remove_cvref_t<Function> &, const Pose &>;
      static_assert(!std::is_same_v<std::remove_cvref_t<Margin>, bool>,
                    "a limit returns how far inside it a pose is (< 0 outside), not whether");
    }
    /// Whether it has a function.
    explicit operator bool() const { return static_cast<bool>(function_); }
    /// The margin of a pose.
    Scalar operator()(const Pose &pose) const { return function_(pose); }
    /// The function given, if it is one of this type (as std::function::target()).
    template <typename Function> const Function *target() const {
      return function_.template target<Function>();
    }

  protected:
    std::function<Scalar(const Pose &)> function_{};
  };

  /// What a limit checks; std::monostate is none yet, which is not valid.
  using Rule = std::variant<std::monostate, linkage::JointRange<Scalar>,
                            linkage::JointRegion<Scalar>, linkage::PointRegion<Scalar>,
                            linkage::PointSide<Scalar>, linkage::Clearance<Scalar>,
                            linkage::Conditioning<Scalar>, linkage::HoldingTorque<Scalar>, Custom>;

  /// @brief One limit.
  struct Limit {
    std::string name{}; ///< what to call it when it refuses: "seat to battery"
    Rule rule{};        ///< what it checks
    Scalar keep{0};     ///< how far inside to stay, >= 0, in the rule's unit (the gap to leave)
  };

  /// @brief The limits, and how to apply them.
  struct Config {
    /// All of them must hold. They are checked in this order, so put the cheap
    /// ones first (parts with many corners last).
    std::vector<Limit> limits{};
    /// How far each joint's calibration may be out, rad, >= 0.
    Joints joint_error{};
    /// The middle of each joint's travel, rad: its motor turns the way between two
    /// angles that keeps within half a turn of this. Set it to each
    /// JointMap::wrap_center, so that the way checked is the way driven.
    /// Without it: the middle of the joint's range or region limit, or of a
    /// four-bar's travel; with none of those, the shorter way round, which is a
    /// guess.
    std::optional<Joints> center{};
    /// The most a joint turns between two poses checked on a move, rad, up to kMaxStep.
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
              using R = std::decay_t<decltype(r)>;
              if constexpr (std::is_same_v<R, Custom>)
                return typename Workspace<Other>::Custom{};
              else if constexpr (std::is_same_v<R, std::monostate>)
                return r;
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
    /// How far outside it is, < 0, in that limit's unit (rad for Stops), the joint
    /// error at its worst; 0 when it is inside or that is not known.
    Scalar margin{0};
    /// Whether it is allowed.
    bool ok() const { return reason == Reason::Inside || reason == Reason::Returning; }
  };

  /// @brief A move's answer.
  struct Move {
    /// Whether all of it is allowed, or what stops it. A move that starts outside
    /// may be allowed and end outside, nearer: Reason::Returning.
    Check check{};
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
      , problem_(find_problem())
      , valid_(problem_.empty())
      , length_tolerance_(linkage::detail::length_tolerance(Traits::size(linkage_))) {
    if (valid_)
      prepare();
  }

  /// @brief The linkage.
  const Linkage &linkage() const { return linkage_; }
  /// @brief The limits.
  const Config &config() const { return config_; }

  /**
   * @brief Whether the linkage and every limit are usable: a rule in every limit;
   *        outlines that enclose an area and do not cross themselves; joint
   *        limits of less than a whole turn, and no angle over kLargestAngle;
   *        no corner beyond kFarthest; joints, points and bodies this linkage
   *        has; three points whose side can change; parts on different bodies;
   *        finite numbers, none < 0 that should not be; a max_step up to kMaxStep;
   *        at most kMaxLimits limits.
   */
  bool is_valid() const { return valid_; }
  /// @brief What makes it not valid, for a log: the name of the first limit that is
  ///        not usable, or what else is wrong; empty when it is valid.
  const std::string &problem() const { return problem_; }

  /**
   * @brief Whether a pose is in the workspace.
   * @param pose A pose of this linkage (from forward() or inverse()).
   * @return The answer: ok(), or the first limit it is outside and by how much,
   *         with the joint error at its worst. A pose exactly on a limit is inside.
   */
  [[nodiscard]] Check check(const Pose &pose) const {
    if (!valid_)
      return {};
    if (!Traits::belongs(linkage_, pose))
      return {.reason = Reason::NoPose};
    if (!careful_)
      return check_one(pose);
    const Measured measured = measure_all(pose, kEvery);
    return compare(measured.margins, Margins{}, measured.missing, pose);
  }

  /**
   * @brief How far inside one limit a pose is, whatever the others say.
   * @param limit Which of Config::limits.
   * @param pose A pose of this linkage.
   * @return The margin in the limit's unit, less its keep, with the joint error at
   *         its worst; < 0 outside. NaN when the workspace is not valid, the pose
   *         is not one of this linkage or there is no such limit. An error that
   *         leaves the links unable to close has no margin: check() refuses it.
   */
  [[nodiscard]] Scalar margin(size_t limit, const Pose &pose) const {
    if (!valid_ || limit >= config_.limits.size() || !Traits::belongs(linkage_, pose))
      return std::numeric_limits<Scalar>::quiet_NaN();
    Scalar worst = std::numeric_limits<Scalar>::infinity();
    each_pose(pose, kEvery, [&](size_t, const std::optional<Pose> &p) {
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
  [[nodiscard]] std::optional<Pose> inverse(const Vector &tool) const
      requires(Traits::kJoints == 2) {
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
   *         one (of those FourBar::inverse_all() finds). A limit that rules out the
   *         others settles which of a four-bar's crank angles is meant.
   */
  [[nodiscard]] std::optional<Pose> inverse(const Vector &axis, Scalar value) const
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
   *        nearer (Reason::Returning).
   * @return Whether all of it is allowed; if not, what stops it and how far it may
   *         go.
   */
  [[nodiscard]] Move check_move(const Pose &from, const Pose &to) const {
    Move move;
    Floors floors;
    if (!begin(from, floors, move))
      return move;
    if (!reproduces(to)) {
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
    if (!(most > 0))
      return finish(move);
    const auto pose_at = [&](const Scalar &along) {
      std::array<Scalar, Traits::kJoints> q{};
      for (size_t i = 0; i < q.size(); i++)
        q[i] = start[i] + turn[i] * along;
      return linkage_.forward(Traits::joints(q));
    };
    // the joints turn evenly, but near a singular pose the tool does not
    const Scalar tool_step = config_.max_step * Traits::size(linkage_);
    const auto too_far = [&](const Pose &pose, const Pose &last) {
      return pose.tool.distance(last.tool) > tool_step ||
             pose.joint.distance(last.joint) > tool_step || turned(pose, last) > Scalar(1.5);
    };
    const Scalar steps = std::ceil(most / config_.max_step);
    move = walk(move, floors, 1 / steps, pose_at, too_far);
    if (move.ok() && !together(move.pose, to)) // angles too large to add up a step to
      move.check = {.reason = Reason::NoPose};
    return move;
  }

  /**
   * @brief Check the way to a tool position along a straight line.
   * @param from Where the machine is. It may be outside (see the class docs).
   * @param to Where the tool is to go.
   * @return Whether all of it is allowed; if not, what stops it and how far it may
   *         go. A line that needs a joint to jump (through a singular pose, or a
   *         whole turn round its travel) is stopped there, as Reason::NoPose. When
   *         \p from is outside it may end outside too, nearer (Reason::Returning).
   */
  [[nodiscard]] Move check_line(const Pose &from, const Vector &to) const
      requires(Traits::kJoints == 2) {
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
    const auto pose_at = [&](const Scalar &share) {
      auto pose = Traits::solve(linkage_, share == 1 ? to : from.tool + along * share);
      if (pose) {
        std::array<Scalar, Traits::kJoints> q{};
        for (size_t i = 0; i < q.size(); i++)
          q[i] = motor_angle(Traits::joint(pose->q, i), i, Traits::joint(move.pose.q, i));
        pose->q = Traits::joints(q);
      }
      return pose;
    };
    const auto too_far = [&](const Pose &pose, const Pose &last) { return turned(pose, last) > 1; };
    // a step of the tool that turns the joints by about max_step
    const Scalar tool_step = config_.max_step * Traits::size(linkage_) / 4;
    return walk(move, floors, length > tool_step ? tool_step / length : Scalar(1), pose_at,
                too_far);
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
    case Reason::Returning:
      return "still outside, on its way back in";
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
  ///        linkage::Part::from_drawing(). Not finite for a body it does not have.
  linkage::Frame<Scalar> frame(const Pose &pose, linkage::Body body) const {
    return Traits::frame(linkage_, pose, body);
  }

protected:
  /// Where each margin sits: the linkage's stops, then the limits.
  static constexpr size_t kStops = 0, kFirstLimit = 1;
  using Margins = std::array<Scalar, kMaxLimits + kFirstLimit>;

  /// A pose with each joint as it is, off by its error or off by it the other way:
  /// a digit of 0, 1 or 2 for each joint, and a bit of a set for each such pose.
  static constexpr size_t kPoses = Traits::kJoints == 2 ? 9 : 3;
  static constexpr uint32_t kEvery = (uint32_t(1) << kPoses) - 1;

  /// What a pose measures, the joint error at its worst.
  struct Measured {
    Margins margins{};
    uint32_t missing{0}; ///< the poses with an error that the links cannot close in
  };

  /// What a move may not fall below from here on.
  struct Floors {
    Margins least{};     ///< each margin, <= 0
    uint32_t missing{0}; ///< the poses that did not close so far, which still may not
  };

  /// What is worked out once about a limit.
  struct Prepared {
    linkage::Bounds<Scalar> a{}, b{}; ///< round a Clearance's parts
    Vector middle{};                  ///< of a JointRegion
  };

  /// The lower of two margins; NaN if either is.
  static Scalar lower(const Scalar &a, const Scalar &b) { return std::isnan(a) || a < b ? a : b; }

  /// What makes the configuration not usable; empty when it is.
  std::string find_problem() const {
    if (!linkage_.is_valid())
      return "the linkage";
    if (config_.limits.size() > kMaxLimits)
      return "too many limits";
    if (!(config_.max_step >= Scalar(1e-5) && config_.max_step <= kMaxStep))
      return "max_step";
    for (size_t i = 0; i < Traits::kJoints; i++) {
      const Scalar error = Traits::joint(config_.joint_error, i);
      if (!std::isfinite(error) || error < 0)
        return "joint_error";
    }
    if (config_.center && !angles_in_rad(*config_.center))
      return "center";
    for (const auto &l : config_.limits) {
      if (!std::isfinite(l.keep) || l.keep < 0 ||
          !std::visit([&](const auto &rule) { return usable_rule(rule); }, l.rule))
        return l.name.empty() ? std::string("a limit without a name") : l.name;
    }
    return {};
  }
  /// Whether an angle could be in rad.
  static bool in_rad(const Scalar &angle) { return std::abs(angle) <= kLargestAngle; }
  static bool angles_in_rad(const Joints &q) {
    bool all = true;
    for (size_t i = 0; i < Traits::kJoints; i++)
      all = all && in_rad(Traits::joint(q, i));
    return all;
  }
  /// Whether every corner is in the linkage's unit.
  bool in_unit(const std::vector<Vector> &outline) const {
    const Scalar furthest = kFarthest * Traits::size(linkage_);
    return std::all_of(outline.begin(), outline.end(),
                       [&](const Vector &p) { return p.magnitude() <= furthest; });
  }
  static bool usable_rule(const std::monostate &) { return false; }
  static bool usable_rule(const Custom &rule) { return static_cast<bool>(rule); }
  static bool usable_rule(const linkage::JointRange<Scalar> &rule) {
    return rule.is_valid(Traits::kJoints) && in_rad(rule.range.min) && in_rad(rule.range.max);
  }
  static bool usable_rule(const linkage::JointRegion<Scalar> &rule) {
    return rule.is_valid(Traits::kJoints) &&
           std::all_of(rule.outline.begin(), rule.outline.end(),
                       [](const Vector &q) { return in_rad(q.x()) && in_rad(q.y()); });
  }
  bool usable_rule(const linkage::PointRegion<Scalar> &rule) const {
    return rule.is_valid() && Traits::has(rule.point) && in_unit(rule.outline);
  }
  bool usable_rule(const linkage::PointSide<Scalar> &rule) const {
    return rule.is_valid() && Traits::has(rule.start) && Traits::has(rule.end) &&
           Traits::has(rule.point) &&
           Traits::can_change_side(linkage_, rule.start, rule.end, rule.point);
  }
  bool usable_rule(const linkage::Clearance<Scalar> &rule) const {
    return rule.is_valid() && Traits::has(rule.a.body) && Traits::has(rule.b.body) &&
           in_unit(rule.a.outline) && in_unit(rule.b.outline);
  }
  static bool usable_rule(const linkage::Conditioning<Scalar> &rule) { return rule.is_valid(); }
  static bool usable_rule(const linkage::HoldingTorque<Scalar> &rule) {
    return rule.is_valid(Traits::kJoints);
  }

  /// Work out what does not change, once.
  void prepare() {
    prepared_.resize(config_.limits.size());
    for (size_t i = 0; i < Traits::kJoints; i++) {
      careful_ = careful_ || Traits::joint(config_.joint_error, i) > 0;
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

  /// Visit a pose and those with either or both joints off by the joint error, of
  /// the ones in the set `which`: each with its index, and nothing where the links
  /// cannot close.
  template <typename Visit>
  void each_pose(const Pose &pose, uint32_t which, const Visit &visit) const {
    if ((which & 1) != 0)
      visit(size_t(0), std::optional<Pose>(pose));
    for (size_t index = 1; careful_ && index < kPoses; index++) {
      if (((which >> index) & 1) == 0)
        continue;
      std::array<Scalar, Traits::kJoints> q{};
      bool twice = false; // a joint without an error is not off by it
      for (size_t i = 0, digits = index; i < q.size(); i++, digits /= 3) {
        const Scalar error = Traits::joint(config_.joint_error, i);
        twice = twice || (digits % 3 != 0 && !(error > 0));
        q[i] = Traits::joint(pose.q, i) + (digits % 3 == 0   ? Scalar(0)
                                           : digits % 3 == 1 ? error
                                                             : -error);
      }
      if (!twice)
        visit(index, linkage_.forward(Traits::joints(q)));
    }
  }

  /// The first limit one pose is outside.
  Check check_one(const Pose &pose) const {
    const Scalar stops = Traits::stops(linkage_, pose);
    if (!(stops >= -rounding(kStops, pose)))
      return refusal(kStops, stops);
    for (size_t i = 0; i < config_.limits.size(); i++) {
      const Scalar m = measure(i, pose, Scalar(0));
      if (!(m >= -rounding(i + kFirstLimit, pose)))
        return refusal(i + kFirstLimit, m);
    }
    return {.reason = Reason::Inside};
  }

  /// Every margin of a pose, at its worst over the poses in the set `which`.
  Measured measure_all(const Pose &pose, uint32_t which) const {
    Measured found;
    std::fill(found.margins.begin(), found.margins.end(), std::numeric_limits<Scalar>::infinity());
    each_pose(pose, which, [&](size_t index, const std::optional<Pose> &p) {
      if (!p) {
        found.missing |= uint32_t(1) << index;
        return;
      }
      found.margins[kStops] = lower(found.margins[kStops], Traits::stops(linkage_, *p));
      for (size_t i = 0; i < config_.limits.size(); i++)
        found.margins[i + kFirstLimit] =
            lower(found.margins[i + kFirstLimit], measure(i, *p, Scalar(0)));
    });
    return found;
  }

  /// The first margin that is under its floor, then whether the links close.
  Check compare(const Margins &margins, const Margins &least, uint32_t missing,
                const Pose &pose) const {
    constexpr Scalar epsilon = std::numeric_limits<Scalar>::epsilon();
    for (size_t i = 0; i < config_.limits.size() + kFirstLimit; i++) {
      const Scalar slack = rounding(i, pose) + Scalar(256) * epsilon * std::abs(least[i]);
      if (!(margins[i] >= least[i] - slack))
        return refusal(i, margins[i]);
    }
    return {.reason = missing != 0 ? Reason::NoPose : Reason::Inside};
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
  Scalar margin_of(const std::monostate &, const Prepared &, const Pose &, const Scalar &) const {
    return std::numeric_limits<Scalar>::quiet_NaN(); // not valid
  }
  Scalar margin_of(const Custom &rule, const Prepared &, const Pose &pose, const Scalar &) const {
    const Scalar margin = rule(pose);
    return std::isfinite(margin) ? margin : std::numeric_limits<Scalar>::quiet_NaN();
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
    const Vector along = Traits::point(linkage_, pose, rule.end) - start;
    const Scalar length = along.magnitude();
    if (!(length > length_tolerance_)) // no line, so no side of it
      return std::numeric_limits<Scalar>::quiet_NaN();
    const Scalar left = along.cross(Traits::point(linkage_, pose, rule.point) - start) / length;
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
    const auto angle = [&] { // the solver's, and the angle's own
      Scalar most = 0;
      for (size_t i = 0; i < Traits::kJoints; i++)
        most = std::max(most, std::abs(Traits::joint(pose.q, i)));
      return epsilon * (Scalar(256) + 2 * most);
    };
    if (index == kStops)
      return angle();
    const auto &rule = config_.limits[index - kFirstLimit].rule;
    if (std::holds_alternative<Custom>(rule)) // its unit is not known: at most as for 1 of it
      return std::min(length_tolerance_, Scalar(256) * epsilon);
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
    const Scalar margin = std::isfinite(by) ? by : Scalar(0);
    if (index == kStops)
      return {.reason = Reason::Stops, .margin = margin};
    return {.reason = Reason::Limit, .limit = index - kFirstLimit, .margin = margin};
  }

  /// Whether a pose is the one its joint angles give, so that a move of the angles
  /// starts, or ends, there.
  bool reproduces(const Pose &pose) const {
    if (!Traits::belongs(linkage_, pose))
      return false;
    const auto again = linkage_.forward(pose.q);
    return again && together(*again, pose);
  }
  /// Whether two poses are one, but for rounding.
  bool together(const Pose &a, const Pose &b) const {
    return a.joint.distance(b.joint) <= linkage::detail::pose_tolerance(Traits::size(linkage_));
  }
  /// The most a joint turns between two poses, in steps of max_step.
  Scalar turned(const Pose &pose, const Pose &last) const {
    Scalar most = 0;
    for (size_t i = 0; i < Traits::kJoints; i++)
      most = std::max(most, std::abs(Traits::joint(pose.q, i) - Traits::joint(last.q, i)));
    return most / config_.max_step;
  }

  /// Go along a move that has begun, in steps of `longest` of it, halved where the
  /// next pose is too far from the last.
  template <typename PoseAt, typename TooFar>
  Move walk(Move &move, Floors &floors, Scalar longest, const PoseAt &pose_at,
            const TooFar &too_far) const {
    // a step shorter than this may add nothing to how far it has come, for ever
    constexpr Scalar epsilon = std::numeric_limits<Scalar>::epsilon();
    longest = std::max(longest, epsilon);
    const Scalar shortest = std::max(longest / 4096, epsilon);
    Scalar done = 0, step = longest;
    while (done < 1) {
      const Scalar next = done + step >= 1 ? Scalar(1) : done + step;
      std::optional<Pose> pose = pose_at(next);
      if (pose && too_far(*pose, move.pose)) {
        if (step > shortest) {
          step = std::max(step / 2, shortest);
          continue;
        }
        pose.reset(); // a jump, however short the step
      }
      if (!advance(pose, next, floors, move))
        return move;
      done = next;
      step = std::min(step * 2, longest);
    }
    return finish(move);
  }

  /// Start a move from a pose, which may be outside.
  bool begin(const Pose &from, Floors &floors, Move &move) const {
    move.pose = from;
    if (!valid_)
      return false;
    if (!reproduces(from)) {
      move.check = {.reason = Reason::NoPose};
      return false;
    }
    std::array<Scalar, Traits::kJoints> q{};
    for (size_t i = 0; i < q.size(); i++)
      q[i] = motor_angle(Traits::joint(from.q, i), i, Traits::joint(from.q, i));
    move.pose.q = Traits::joints(q);
    const Measured measured = measure_all(from, kEvery);
    if (const auto unknown = no_way_out(measured.margins)) {
      move.check = refusal(*unknown, 0);
      return false;
    }
    move.inside = compare(measured.margins, Margins{}, measured.missing, from).ok();
    move.check = {.reason = Reason::Inside};
    floors.missing = measured.missing;
    for (size_t i = 0; i < floors.least.size(); i++)
      floors.least[i] = std::min(measured.margins[i], Scalar(0));
    return true;
  }

  /// The first margin that does not say how far outside it is, if any: nor, then,
  /// whether a move gets further out.
  std::optional<size_t> no_way_out(const Margins &margins) const {
    const auto known = [](const Scalar &m) {
      return m > -std::numeric_limits<Scalar>::infinity(); // false for NaN
    };
    const auto end = margins.begin() + config_.limits.size() + kFirstLimit;
    const auto found = std::find_if_not(margins.begin(), end, known);
    if (found == end)
      return std::nullopt;
    return static_cast<size_t>(found - margins.begin());
  }

  /// Go on to the next pose of a move, if it is allowed.
  bool advance(const std::optional<Pose> &pose, const Scalar &fraction, Floors &floors,
               Move &move) const {
    if (!pose || !Traits::finite(*pose)) {
      move.check = {.reason = Reason::NoPose};
      return false;
    }
    // of the poses that closed before, which none may stop doing
    Measured measured = measure_all(*pose, kEvery & ~floors.missing);
    move.check = compare(measured.margins, floors.least, measured.missing, *pose);
    if (!move.check.ok())
      return false;
    for (size_t i = 0; i < floors.least.size(); i++)
      floors.least[i] = std::min(std::max(floors.least[i], measured.margins[i]), Scalar(0));
    if (floors.missing != 0) {
      // one that closes again is nearer than it was, wherever it is
      const Measured again = measure_all(*pose, floors.missing);
      if (const auto unknown = no_way_out(again.margins)) {
        move.check = refusal(*unknown, 0);
        return false;
      }
      for (size_t i = 0; i < floors.least.size(); i++) {
        floors.least[i] = std::min(floors.least[i], again.margins[i]);
        measured.margins[i] = std::min(measured.margins[i], again.margins[i]);
      }
      floors.missing = again.missing;
    }
    move.inside = move.inside && compare(measured.margins, Margins{}, floors.missing, *pose).ok();
    move.pose = *pose;
    move.fraction = fraction;
    return true;
  }

  /// The answer of a move that was allowed all the way.
  Move finish(Move move) const {
    move.fraction = 1;
    if (!move.inside) {
      const Check end = check(move.pose);
      if (!end.ok())
        move.check = {.reason = Reason::Returning, .limit = end.limit, .margin = end.margin};
    }
    return move;
  }

  Linkage linkage_;
  Config config_;
  // worked out once, since neither changes
  std::string problem_{};
  bool valid_{false};
  bool careful_{false}; // whether there is a joint error
  Scalar length_tolerance_{};
  std::vector<Prepared> prepared_{};
  std::array<std::optional<Scalar>, Traits::kJoints> center_{};
};
} // namespace espp
