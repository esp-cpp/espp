#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <limits>
#include <numbers>
#include <numeric>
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
 * is not finite or not one the machine can be in) is refused. Limits that cannot limit
 * anything make the whole workspace not valid: is_valid() and problem(). One that
 * is only wrong cannot be told, so check on the machine or its CAD that each limit
 * refuses a pose it should.
 *
 * <b>Moves.</b> Two poses in the workspace may have none between them: it is rarely
 * convex. check_move() checks the way there with the joints moving together, and
 * check_line() with the tool on a straight line. They look at poses close to each
 * other, not in between: the joints at most Config::max_step apart, and the tool and
 * the joint at most one step, which is that (in rad) times the linkage's size: its links'
 * lengths, how far the tool is from the joint, and for a four-bar how far the pivots are
 * apart, added up. With 0.25 degrees and a size of 1 m a step is 4.4 mm. That holds in each
 * of the poses a joint error stands for. (On a line the tool goes a quarter of it, but only
 * the one that is commanded, and not the joint.)
 *
 * So a move that starts inside the limits can be a little outside one on its way: mostly by
 * half a step at the most, and never by more than one and a half. Leave one and a half steps as
 * Limit::keep of every limit on places, also of thick ones, whose corners are cut. A part that
 * reaches out past the links' ends moves further, by as many times as it is further out: leave
 * that much more. So does the line of a PointSide through two points that are near each other.
 *
 * And draw nothing thinner than that: give a post a radius, or a wall half its thickness, of one
 * and a half steps, besides what there is to keep. A machine that starts between a thinner one
 * and where it should keep to is outside the limit already, and may be let past it, for behind
 * it is no further out (see below). One that is thick enough it is not let past; but `keep` is
 * used up then, and on the way it can touch a corner by about half a step.
 *
 * Beside a singular pose the joint, and the tool with it, can go out and come back within
 * a step: where a five-bar's distal links fold over each other or an arm is all but
 * straight, or a four-bar's links all but line up. The steps get shorter there until the
 * links' geometry shows that neither was further than one and a half times that from both
 * of the poses that are looked at, so such a move takes longer to check. Where no step is
 * short enough it is refused, as Reason::NoPose: a five-bar's knees, or a four-bar's crank
 * pin and pivot B, that all but meet leave the joint free to go round them. So is one that
 * takes more than 16384 poses plus 128 for each step of its length, which hardly any move of
 * an ordinary machine does. (Of a line to a far target no more counts than the links reach.)
 *
 * In float the solver does not know where it is when they are nearer than about 1.3e-7 /
 * Config::max_step of the linkage's size and its pivot's distance from the origin, added up:
 * 1/30000 of the size with the default step and a pivot near the origin, a hundred times that
 * with one a hundred sizes away. Moves are refused there, out of it as well: a machine found
 * that near has to be moved by other means, or checked in double. Lines, but not moves, are
 * also refused near two singular poses of a five-bar at once, such as with one arm straight to
 * about 1/1000 and the other one, or the distal links, to 1/100, and now and then with the tool
 * as near to knee A as 1/300 of the size but not on it. And beside a
 * pose in which links fold over each other float puts the joint itself off, for check() too: by
 * up to a few of the default steps, and by more of finer ones, with pivots many sizes from the
 * origin, a link far shorter than the one it is pinned to, or a Config::center turns away.
 * linkage::Conditioning keeps a machine away from all of these.
 *
 * Which way round a joint turns is its motor's business: set Config::center to each
 * JointMap::wrap_center, or the way that is checked may not be the way that is
 * driven.
 *
 * <b>Getting back in.</b> A machine is found outside after a push, a brake that
 * settles, or a limit that was tightened. Refusing every move would leave it
 * there, so a move that starts outside a limit may carry on while it never gets
 * further out of it (holding still does not), and once back inside stays in; every
 * other limit holds as usual. With a joint error that goes for each of the poses it
 * looks at by itself: any of them may be where the machine really is. Move::inside
 * tells such a move from an ordinary one, and Reason::Returning one that ends still
 * outside. Where a limit cannot say how far out it is, every move is refused: two parts
 * that overlap when one is not convex. Give that one as convex pieces, each in a limit
 * of its own. One of the poses that the links could not close in at first is looked at
 * from the first sample on that they can: the machine was not in it.
 *
 * Out is the nearest way out, because a pose does not tell which side the machine
 * came from. More than halfway through a thin wall, that is the far side of it. So
 * draw what must not be passed at least twice as deep as the machine can be pushed
 * into it: a zone over everything behind the wall, a part as thick as the frame it
 * belongs to.
 *
 * It can be that no move is allowed: where the limits leave no way, or where one of
 * the poses with a joint error would get further out whichever way it goes. Then the
 * way back is for a person to find, or to judge: a second Workspace without the
 * joint_error (and with fewer limits, if they say so) has more ways.
 *
 * <b>Calibration.</b> With Config::joint_error, a pose has to be allowed with either
 * or both joints off by that much either way, not only as commanded. Those poses
 * are checked and nothing between them. One between them can be nearer to something small, or
 * to a corner, by half of how far the error of each joint moves what the limit is about (the
 * tool, or the point or the part that it is of, which can be a lot further), added up. Leave
 * that as Limit::keep as well, besides the one and a half steps.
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
 * allowed when, for every \f$\boldsymbol{\delta}\f$ by itself,
 * \f[
 *   m_i(\mathbf{q}_k + \boldsymbol{\delta}) \ge
 *     \min\left(0,\; \max_{j < k} m_i(\mathbf{q}_j + \boldsymbol{\delta})\right)
 * \f]
 * which is \f$m_i \ge 0\f$ once that pose has been inside, and until then only ever
 * inward. One the links cannot close in counts as further out than any that they
 * can. Comparisons allow the solver's rounding, so a pose exactly on a limit is in.
 * In float keep the linkage within about 100 times its size of the plane's origin:
 * further out the coordinates themselves round by more than is allowed for.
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
  /// The furthest a corner of a limit may be, and the most it may keep or a part's radius be,
  /// in sizes of the linkage: more is not in the linkage's unit.
  static constexpr Scalar kFarthest{100};
  /// The least and the most the linkage's size may be, in its unit: products of four
  /// lengths have to fit in a Scalar.
  static constexpr Scalar kSmallest{std::is_same_v<Scalar, float> ? Scalar(1e-5) : Scalar(1e-60)};
  static constexpr Scalar kLargest{std::is_same_v<Scalar, float> ? Scalar(1e6) : Scalar(1e60)};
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
             std::is_invocable_v<std::remove_cvref_t<Function> &,
                                 const Pose &>) explicit Custom(Function &&function)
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
    /// four-bar's travel (the first there is in the list); with none of those, the
    /// shorter way round, which is a guess.
    std::optional<Joints> center{};
    /// The most a joint turns between two poses checked on a move, rad, from 1e-5 up to
    /// kMaxStep. In float below about 1e-3 a line may be refused where it ends right at
    /// the edge of the reach: the joints' angles round by about as much there.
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
   *        no corner beyond kFarthest, nor a radius or a distance to keep that is more; a
   *        joint error of half a turn at the most; joints, points and bodies this linkage
   *        has; a region's point one that moves; three points whose side can change;
   *        parts on different bodies, and not a point without a radius against a line or
   *        another point, unless there is something to keep between them; finite
   *        numbers, none < 0 that should not be; a max_step from 1e-5 to kMaxStep; at
   *        most kMaxLimits limits; a linkage whose size is from kSmallest to kLargest of
   *        its unit (in float 1e-5 to 1e6, so metres and millimetres do).
   */
  bool is_valid() const { return valid_; }
  /// @brief What makes it not valid, for a log: the name of the first limit that is
  ///        not usable, or what else is wrong; empty when it is valid.
  const std::string &problem() const { return problem_; }

  /**
   * @brief Whether a pose is in the workspace.
   * @param pose A pose of this machine, from forward() or inverse(). One that it
   *        cannot be in (FiveBar::matches(), FourBar::matches()) is refused. The
   *        linkage's stops are checked at the knee angles its points make, and the
   *        ones it states are only looked at by a Custom limit.
   * @return The answer: ok(), or the first limit it is outside and by how much,
   *         with the joint error at its worst. A pose exactly on a limit is inside.
   */
  [[nodiscard]] Check check(const Pose &pose) const {
    if (!valid_)
      return {};
    const auto arms = Traits::arms_at(linkage_, pose.q);
    if (!Traits::matches(linkage_, pose, arms))
      return {.reason = Reason::NoPose};
    return check_known(pose, arms);
  }

  /**
   * @brief How far inside one limit a pose is, whatever the others say.
   * @param limit Which of Config::limits.
   * @param pose A pose of this machine, as check().
   * @return The margin in the limit's unit, less its keep, with the joint error at
   *         its worst; < 0 outside. Minus infinity for a Clearance that cannot tell how
   *         far: the parts overlap in this pose, or in one with a joint error, and one
   *         is not convex; no move is allowed from there. NaN when the workspace is not
   *         valid, the pose is not one it can be in or there is no such limit. An error
   *         that leaves the links unable to close has no margin: check() refuses it.
   */
  [[nodiscard]] Scalar margin(size_t limit, const Pose &pose) const {
    constexpr Scalar infinity = std::numeric_limits<Scalar>::infinity();
    if (!valid_ || limit >= config_.limits.size())
      return std::numeric_limits<Scalar>::quiet_NaN();
    const auto arms = Traits::arms_at(linkage_, pose.q);
    if (!Traits::matches(linkage_, pose, arms))
      return std::numeric_limits<Scalar>::quiet_NaN();
    Poses poses;
    solve_around(pose, arms, poses);
    Margins margins{};
    Vector axis;
    measure(limit + kFirstLimit, poses, infinity, axis, margins);
    return worst(margins, poses, config_.limits[limit].keep);
  }

  /**
   * @brief The pose in the workspace that puts the tool at a position.
   * @param tool The tool position.
   * @return The pose, or nothing when the linkage cannot reach it or the
   *         workspace refuses it.
   */
  [[nodiscard]] std::optional<Pose> inverse(const Vector &tool) const
      requires(Traits::kJoints == 2) {
    auto pose = Traits::solve(linkage_, tool);
    if (!valid_ || !pose)
      return std::nullopt;
    const auto arms = Traits::arms_of(linkage_, *pose);
    Traits::set_angles(linkage_, *pose, arms);
    if (!check_known(*pose, arms).ok())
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
      if (!valid_ || !check_known(pose, Traits::arms_of(linkage_, pose)).ok())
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
   *         go. Where the joint goes too fast to be followed it is stopped, as
   *         Reason::NoPose: where a five-bar's knees all but meet, or the crank's pin
   *         all but passes pivot B in a four-bar whose rocker swings round there.
   */
  [[nodiscard]] Move check_move(const Pose &from, const Pose &to) const {
    Move move;
    Way way;
    if (!begin(from, way, move))
      return move;
    if (!tells_steps(to.q) || !linkage_.matches(to)) {
      move.check = {.reason = Reason::NoPose};
      return move;
    }
    std::array<Scalar, Traits::kJoints> start{}, turn{};
    Scalar most = 0;
    for (size_t i = 0; i < start.size(); i++) {
      const Scalar here = Traits::joint(from.q, i), there = Traits::joint(to.q, i);
      start[i] = motor_angle(here, i, here);
      turn[i] = motor_angle(there, i, start[i]) - start[i];
      most = std::max(most, std::abs(turn[i]));
    }
    if (!(most > 0)) {
      finish(move);
      return move;
    }
    const auto pose_at = [&](const Scalar &along) {
      std::array<Scalar, Traits::kJoints> q{};
      for (size_t i = 0; i < q.size(); i++)
        q[i] = start[i] + turn[i] * along;
      const auto joints = Traits::joints(q);
      std::optional<Pose> pose(std::in_place);
      if (!Traits::close(linkage_, joints, Traits::arms_at(linkage_, joints), *pose))
        pose.reset();
      return pose;
    };
    // the joints turn evenly, but near a singular pose the tool does not
    const auto too_far = [&](const Pose &pose, const Pose &last) {
      return jumps(pose, last) || turned(pose, last) > Scalar(1.5) * config_.max_step;
    };
    const Scalar steps = std::ceil(most / config_.max_step);
    const auto turns_of = [&](const Pose &pose, const Pose &last, const Scalar &) {
      return std::optional<Turns>(Traits::even_turns(linkage_, pose, last, farthest_step_));
    };
    walk(move, way, 1 / steps, pose_at, too_far, turns_of);
    // angles too large to add up a step to do not get there
    Scalar off = 0;
    for (size_t i = 0; i < start.size(); i++)
      off = std::max(off,
                     std::abs(wrap_angle(Traits::joint(move.pose.q, i) - Traits::joint(to.q, i))));
    if (move.ok() && off > config_.max_step)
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
    Way way;
    if (!begin(from, way, move))
      return move;
    const Vector along = to - from.tool;
    const Scalar length = along.magnitude();
    if (!std::isfinite(length)) {
      move.check = {.reason = Reason::NoPose};
      return move;
    }
    if (!(length > 0)) { // it is there: solving for that again would only round
      finish(move);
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
    const auto too_far = [&](const Pose &pose, const Pose &last) {
      return turned(pose, last) > config_.max_step || jumps(pose, last);
    };
    // a step of the tool that turns the joints by about max_step
    const Scalar tool_step = config_.max_step * Traits::size(linkage_) / 4;
    const auto turns_of = [&](const Pose &pose, const Pose &last, const Scalar &share) {
      return Traits::line_turns(linkage_, pose, last, along * share, config_.max_step,
                                farthest_step_);
    };
    walk(move, way, length > tool_step ? tool_step / length : Scalar(1), pose_at, too_far,
         turns_of);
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
    case Reason::Returning:
      return "still outside, on its way back in";
    case Reason::NoPose:
      return "the links cannot get there, or not be followed there";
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
    return Traits::follow(linkage_, body)(pose);
  }

protected:
  /// Where each margin sits: the linkage's stops, then the limits.
  static constexpr size_t kFirstLimit = Traits::kStops;

  /// A pose with each joint as it is, off by its error or off by it the other way:
  /// a digit of 0, 1 or 2 for each joint, and a bit of a set for each such pose.
  static constexpr size_t kPoses = Traits::kJoints == 2 ? 9 : 3;
  static constexpr auto kDigits = [] {
    std::array<std::array<uint8_t, Traits::kJoints>, kPoses> digits{};
    for (size_t which = 0; which < kPoses; which++) {
      for (size_t i = 0, rest = which; i < Traits::kJoints; i++, rest /= 3)
        digits[which][i] = static_cast<uint8_t>(rest % 3);
    }
    return digits;
  }();

  using Turns = typename Traits::Turns;
  using Arms = typename Traits::Arms;
  using Points = std::array<Vector, kPoses>;  ///< a point of each pose
  using Margins = std::array<Scalar, kPoses>; ///< one limit's margin in each pose

  /// A pose and those the joint error may make of it, that the links can close in.
  struct Poses {
    std::array<Pose, kPoses> pose{};     ///< the first `count` are set
    std::array<uint8_t, kPoses> which{}; ///< which each of them is
    size_t count{0};                     ///< how many there are
    uint32_t missing{0};                 ///< those that the links cannot close in
  };

  /// What a move keeps from one pose to the next.
  struct Way {
    /// What each margin, <= 0, may not fall below from here on. Each of the poses has
    /// its own: any of them may be the machine's, and one that is far outside is no
    /// excuse for another.
    std::array<Margins, kMaxLimits + kFirstLimit> least{};
    uint32_t missing{0}; ///< the poses that did not close yet, which still may not
    /// The direction a Clearance's parts were apart along, for GapFinder.
    std::array<Vector, kMaxLimits + kFirstLimit> axis{};
    std::array<Poses, 2> poses{}; ///< the last that were allowed, and the next to look at
    size_t last{0};               ///< which of them is which
    Poses &next() { return poses[1 - last]; }
  };

  /// What is worked out once about a limit.
  struct Prepared {
    using Follow = linkage::detail::Follow<Pose, Scalar>;
    using FollowBody = linkage::detail::FollowBody<Pose, Scalar>;
    linkage::Bounds<Scalar> a{}, b{}; ///< round a Clearance's parts
    FollowBody body_a{}, body_b{};    ///< and where their bodies are in a pose
    Follow start{}, end{}, point{};   ///< where a PointSide's points are, or a PointRegion's
    Vector middle{};                  ///< of a JointRegion
    std::optional<Scalar> rounding{}; ///< how far it can round past its limit; none for an angle's
  };

  /// The lower of two margins; NaN if either is.
  static Scalar lower(const Scalar &a, const Scalar &b) { return std::isnan(a) || a < b ? a : b; }

  /// What makes the configuration not usable; empty when it is.
  std::string find_problem() const {
    if (!linkage_.is_valid())
      return "the linkage";
    if (!(Traits::size(linkage_) >= kSmallest && Traits::size(linkage_) <= kLargest))
      return "the linkage's size, in its unit of length";
    if (config_.limits.size() > kMaxLimits)
      return "too many limits";
    if (!(config_.max_step >= Scalar(1e-5) && config_.max_step <= kMaxStep))
      return "max_step";
    for (size_t i = 0; i < Traits::kJoints; i++) {
      const Scalar error = Traits::joint(config_.joint_error, i);
      if (!(error >= 0 && error <= std::numbers::pi_v<Scalar>))
        return "joint_error";
    }
    if (config_.center && !angles_in_rad(*config_.center))
      return "center";
    const auto bad = std::find_if(config_.limits.begin(), config_.limits.end(), [&](const auto &l) {
      return !std::isfinite(l.keep) || l.keep < 0 || !keeps_in_unit(l) ||
             !std::visit([&](const auto &rule) { return usable_rule(rule); }, l.rule) ||
             never_refuses(l);
    });
    if (bad == config_.limits.end())
      return {};
    return bad->name.empty() ? std::string("a limit without a name") : bad->name;
  }
  /// Whether no pose could be outside a limit: a Clearance of a point from a line or another point,
  /// which it is never in, with no more to keep between them, their radii included, than what
  /// check() allows for rounding.
  bool never_refuses(const Limit &limit) const {
    const auto *rule = std::get_if<linkage::Clearance<Scalar>>(&limit.rule);
    if (rule == nullptr || limit.keep + rule->a.radius + rule->b.radius >
                               linkage::detail::length_tolerance(Traits::size(linkage_)))
      return false;
    const auto is_line = [](const std::vector<Vector> &outline) { return outline.size() < 3; };
    const auto is_point = [](const std::vector<Vector> &outline) {
      return std::all_of(outline.begin(), outline.end(),
                         [&](const Vector &p) { return p == outline.front(); });
    };
    return is_line(rule->a.outline) && is_line(rule->b.outline) &&
           (is_point(rule->a.outline) || is_point(rule->b.outline));
  }
  /// Whether an angle could be in rad.
  static bool in_rad(const Scalar &angle) { return std::abs(angle) <= kLargestAngle; }
  static bool angles_in_rad(const Joints &q) {
    bool all = true;
    for (size_t i = 0; i < Traits::kJoints; i++)
      all = all && in_rad(Traits::joint(q, i));
    return all;
  }
  /// Whether every corner is in the linkage's unit; `from` is the linkage in the
  /// outline's frame, or a point of the link it is on.
  bool in_unit(const std::vector<Vector> &outline, const Vector &from) const {
    const Scalar furthest = kFarthest * Traits::size(linkage_);
    return std::all_of(outline.begin(), outline.end(),
                       [&](const Vector &p) { return p.distance(from) <= furthest; });
  }
  bool in_unit(const linkage::Part<Scalar> &part) const {
    return in_unit(part.outline,
                   part.body == linkage::Body::Ground ? linkage_.config().pivot_a : Vector{}) &&
           part.radius <= kFarthest * Traits::size(linkage_);
  }
  /// Whether what a limit keeps could be a distance, where it is one.
  bool keeps_in_unit(const Limit &limit) const {
    const bool of_places = std::holds_alternative<linkage::PointRegion<Scalar>>(limit.rule) ||
                           std::holds_alternative<linkage::PointSide<Scalar>>(limit.rule) ||
                           std::holds_alternative<linkage::Clearance<Scalar>>(limit.rule);
    return !of_places || limit.keep <= kFarthest * Traits::size(linkage_);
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
    return rule.is_valid() && Traits::has(rule.point) && !Traits::stays(linkage_, rule.point) &&
           in_unit(rule.outline, linkage_.config().pivot_a);
  }
  bool usable_rule(const linkage::PointSide<Scalar> &rule) const {
    return rule.is_valid() && Traits::has(rule.start) && Traits::has(rule.end) &&
           Traits::has(rule.point) &&
           Traits::can_change_side(linkage_, rule.start, rule.end, rule.point);
  }
  bool usable_rule(const linkage::Clearance<Scalar> &rule) const {
    return rule.is_valid() && Traits::has(rule.a.body) && Traits::has(rule.b.body) &&
           in_unit(rule.a) && in_unit(rule.b);
  }
  static bool usable_rule(const linkage::Conditioning<Scalar> &rule) { return rule.is_valid(); }
  static bool usable_rule(const linkage::HoldingTorque<Scalar> &rule) {
    return rule.is_valid(Traits::kJoints);
  }

  /// Work out what does not change, once.
  void prepare() {
    prepared_.resize(config_.limits.size());
    stops_ = Traits::stops_of(linkage_);
    farthest_step_ = config_.max_step * Traits::size(linkage_);
    for (size_t i = 0; i < Traits::kJoints; i++) {
      turns_[i] = linkage::detail::direction(Traits::joint(config_.joint_error, i));
      if (config_.center)
        center_[i] = Traits::joint(*config_.center, i);
      else
        center_[i] = Traits::middle(linkage_, i);
    }
    for (size_t which = 1; which < kPoses; which++) {
      bool there = true; // a joint without an error is not off by it
      for (size_t i = 0; i < Traits::kJoints; i++)
        there = there && (kDigits[which][i] == 0 || Traits::joint(config_.joint_error, i) > 0);
      if (there)
        neighbours_ |= uint32_t(1) << which;
    }
    for (size_t n = 0; n < config_.limits.size(); n++) {
      const auto &rule = config_.limits[n].rule;
      prepared_[n].rounding = rounding_of(rule);
      custom_ = custom_ || std::holds_alternative<Custom>(rule);
      if (const auto *clearance = std::get_if<linkage::Clearance<Scalar>>(&rule)) {
        prepared_[n].a = linkage::Bounds<Scalar>::of(clearance->a);
        prepared_[n].b = linkage::Bounds<Scalar>::of(clearance->b);
        prepared_[n].body_a = Traits::follow(linkage_, clearance->a.body);
        prepared_[n].body_b = Traits::follow(linkage_, clearance->b.body);
      } else if (const auto *side = std::get_if<linkage::PointSide<Scalar>>(&rule)) {
        prepared_[n].start = Traits::follow(linkage_, side->start);
        prepared_[n].end = Traits::follow(linkage_, side->end);
        prepared_[n].point = Traits::follow(linkage_, side->point);
      } else if (const auto *place = std::get_if<linkage::PointRegion<Scalar>>(&rule)) {
        prepared_[n].point = Traits::follow(linkage_, place->point);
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

  /// Solve a pose's neighbours: with either or both joints off by the joint error.
  /// \p arms has its driven links, and those of the others are these turned by the
  /// error, so there is no sine to work out.
  void solve_around(const Pose &pose, const Arms &arms, Poses &poses) const {
    poses.pose[0] = pose;
    poses.count = 1;
    poses.missing = 0;
    if (neighbours_ == 0)
      return;
    // each joint as it is, further on and further back
    std::array<std::array<Scalar, 3>, Traits::kJoints> angle;
    std::array<std::array<Vector, 3>, Traits::kJoints> arm;
    for (size_t i = 0; i < Traits::kJoints; i++) {
      const Scalar q = Traits::joint(pose.q, i), error = Traits::joint(config_.joint_error, i);
      const Vector &turn = turns_[i];
      angle[i] = {q, q + error, q - error};
      arm[i] = {arms[i], linkage::detail::turned_by(arms[i], turn),
                linkage::detail::turned_by(arms[i], Vector{turn.x(), -turn.y()})};
    }
    for (size_t which = 1; which < kPoses; which++) {
      if (((neighbours_ >> which) & 1) == 0)
        continue;
      std::array<Scalar, Traits::kJoints> q;
      Arms there;
      for (size_t i = 0; i < Traits::kJoints; i++) {
        const size_t digit = kDigits[which][i];
        q[i] = angle[i][digit];
        there[i] = arm[i][digit];
      }
      Pose &found = poses.pose[poses.count];
      if (!Traits::close(linkage_, Traits::joints(q), there, found)) {
        poses.missing |= uint32_t(1) << which;
        continue;
      }
      if (custom_) // only its function may look at the other angles
        Traits::set_angles(linkage_, found, there);
      poses.which[poses.count++] = static_cast<uint8_t>(which);
    }
  }

  /// check() for a pose that came from the linkage, with its driven links.
  Check check_known(const Pose &pose, const Arms &arms) const {
    Poses poses;
    solve_around(pose, arms, poses);
    Margins margins{};
    for (size_t i = 0; i < config_.limits.size() + kFirstLimit; i++) {
      Vector axis;
      measure(i, poses, Scalar(0), axis, margins);
      const Scalar least = keep(i) - rounding(i, pose);
      bool all = true;
      for (size_t n = 0; n < poses.count; n++)
        all = all && margins[n] >= least;
      if (!all)
        return refusal(i, outside_by(i, margins, poses));
    }
    return {.reason = poses.missing != 0 ? Reason::NoPose : Reason::Inside};
  }

  /// How far inside a limit to stay.
  Scalar keep(size_t index) const {
    return index < kFirstLimit ? Scalar(0) : config_.limits[index - kFirstLimit].keep;
  }

  /// The least of the margins less what to keep; NaN if any is.
  static Scalar worst(const Margins &margins, const Poses &poses, const Scalar &keep) {
    const auto first = margins.begin();
    return std::accumulate(first + 1, first + poses.count, *first, lower) - keep;
  }

  /// What to answer for a limit whose margins these are: the least, and for a stop the
  /// least of all the stops, which are told apart nowhere else.
  Scalar outside_by(size_t index, const Margins &margins, const Poses &poses) const {
    Scalar least = worst(margins, poses, keep(index));
    for (size_t stop = 0; index < kFirstLimit && stop < kFirstLimit; stop++) {
      if (stop == index)
        continue;
      Margins others{};
      Vector axis;
      measure(stop, poses, Scalar(0), axis, others);
      least = lower(worst(others, poses, Scalar(0)), least);
    }
    return least;
  }

  /// One limit's margin, or one of the stops', in each of the poses, whatever there is to
  /// keep. One of that and `enough` or more need not be exact. All the poses one limit
  /// at a time, since they are near each other: most of what tells for one tells for
  /// all, and it is the same code again.
  void measure(size_t index, const Poses &poses, const Scalar &enough, Vector &axis,
               Margins &margins) const {
    if (index < kFirstLimit) {
      each(poses, margins, [&](const Pose &p) { return Traits::stop(linkage_, stops_, index, p); });
      return;
    }
    const auto &l = config_.limits[index - kFirstLimit];
    const auto &prepared = prepared_[index - kFirstLimit];
    std::visit(
        [&](const auto &rule) { measure(rule, prepared, poses, enough + l.keep, axis, margins); },
        l.rule);
  }
  /// Measure each pose by itself.
  template <typename Margin>
  static void each(const Poses &poses, Margins &margins, const Margin &margin) {
    for (size_t i = 0; i < poses.count; i++)
      margins[i] = margin(poses.pose[i]);
  }
  void measure(const std::monostate &, const Prepared &, const Poses &, const Scalar &, Vector &,
               Margins &margins) const {
    margins.fill(std::numeric_limits<Scalar>::quiet_NaN()); // not valid
  }
  void measure(const Custom &rule, const Prepared &, const Poses &poses, const Scalar &, Vector &,
               Margins &margins) const {
    each(poses, margins, [&](const Pose &pose) {
      const Scalar inside = rule(pose);
      return std::isfinite(inside) ? inside : std::numeric_limits<Scalar>::quiet_NaN();
    });
  }
  void measure(const linkage::JointRange<Scalar> &rule, const Prepared &, const Poses &poses,
               const Scalar &, Vector &, Margins &margins) const {
    each(poses, margins,
         [&](const Pose &pose) { return rule.range.depth(Traits::joint(pose.q, rule.joint)); });
  }
  void measure(const linkage::JointRegion<Scalar> &rule, const Prepared &prepared,
               const Poses &poses, const Scalar &enough, Vector &, Margins &margins) const {
    Points at; // is_valid() has made sure there are two joints
    for (size_t n = 0; n < poses.count; n++) {
      for (size_t i = 0; i < Traits::kJoints; i++)
        at[n][i] = unwrap_angle(Traits::joint(poses.pose[n].q, i), prepared.middle[i]);
    }
    linkage::detail::depths_in(rule.outline, at, poses.count, true, enough, margins);
  }
  void measure(const linkage::PointRegion<Scalar> &rule, const Prepared &prepared,
               const Poses &poses, const Scalar &enough, Vector &, Margins &margins) const {
    Points at;
    for (size_t n = 0; n < poses.count; n++)
      at[n] = prepared.point(poses.pose[n]);
    linkage::detail::depths_in(rule.outline, at, poses.count, !rule.keep_out, enough, margins);
  }
  void measure(const linkage::PointSide<Scalar> &rule, const Prepared &prepared, const Poses &poses,
               const Scalar &enough, Vector &, Margins &margins) const {
    each(poses, margins, [&](const Pose &pose) {
      const Vector &start = prepared.start(pose), along = prepared.end(pose) - start;
      const Scalar length2 = along.magnitude_squared();
      if (!(length2 > length_tolerance_ * length_tolerance_)) // no line, so no side of it
        return std::numeric_limits<Scalar>::quiet_NaN();
      const Scalar left = along.cross(prepared.point(pose) - start);
      const Scalar inside = rule.side == linkage::Side::Left ? left : -left; // times the length
      if (inside >= 0 && inside * inside >= enough * enough * length2)
        return enough;
      return inside / std::sqrt(length2);
    });
  }
  void measure(const linkage::Clearance<Scalar> &rule, const Prepared &prepared, const Poses &poses,
               const Scalar &enough, Vector &axis, Margins &margins) const {
    linkage::detail::GapFinder<Scalar> gap(rule.a, prepared.a, rule.b, prepared.b, enough,
                                           length_tolerance_, axis);
    each(poses, margins,
         [&](const Pose &pose) { return gap(prepared.body_a(pose), prepared.body_b(pose)); });
  }
  void measure(const linkage::Conditioning<Scalar> &rule, const Prepared &, const Poses &poses,
               const Scalar &, Vector &, Margins &margins) const {
    each(poses, margins, [&](const Pose &pose) {
      const auto sines = Traits::sines(linkage_, pose);
      return lower(sines[0] - rule.holding, sines[1] - rule.moving);
    });
  }
  void measure(const linkage::HoldingTorque<Scalar> &rule, const Prepared &, const Poses &poses,
               const Scalar &, Vector &, Margins &margins) const {
    each(poses, margins, [&](const Pose &pose) {
      const auto torques = Traits::torques(linkage_, pose, rule.force);
      if (!torques) // singular: no torque holds it
        return -std::numeric_limits<Scalar>::infinity();
      Scalar spare = std::numeric_limits<Scalar>::infinity();
      for (size_t i = 0; i < torques->size(); i++)
        spare = lower(spare, rule.max[i] - std::abs((*torques)[i]));
      return spare;
    });
  }

  /// How far a rule's margin can round past its limit; nothing for one in rad, whose
  /// angles round too.
  std::optional<Scalar> rounding_of(const Rule &rule) const {
    constexpr Scalar relative = Scalar(256) * std::numeric_limits<Scalar>::epsilon();
    if (std::holds_alternative<Custom>(rule)) // its unit is not known: at most as for 1 of it
      return std::min(length_tolerance_, relative);
    if (std::holds_alternative<linkage::JointRange<Scalar>>(rule) ||
        std::holds_alternative<linkage::JointRegion<Scalar>>(rule))
      return std::nullopt;
    if (std::holds_alternative<linkage::Conditioning<Scalar>>(rule))
      return relative;
    if (const auto *torque = std::get_if<linkage::HoldingTorque<Scalar>>(&rule)) {
      Scalar least = torque->max[0];
      for (size_t i = 1; i < Traits::kJoints; i++)
        least = std::min(least, torque->max[i]);
      return relative * least;
    }
    return length_tolerance_;
  }
  /// How far a margin can round past its limit in a pose.
  Scalar rounding(size_t index, const Pose &pose) const {
    if (index >= kFirstLimit) {
      if (const auto &fixed = prepared_[index - kFirstLimit].rounding)
        return *fixed;
    }
    Scalar most = 0; // the solver's, and the angle's own
    for (size_t i = 0; i < Traits::kJoints; i++)
      most = std::max(most, std::abs(Traits::joint(pose.q, i)));
    return std::numeric_limits<Scalar>::epsilon() * (Scalar(256) + 2 * most);
  }

  /// The answer for a margin that is too low.
  static Check refusal(size_t index, const Scalar &by) {
    const Scalar known = std::isfinite(by) ? by : Scalar(0);
    if (index < kFirstLimit)
      return {.reason = Reason::Stops, .margin = known};
    return {.reason = Reason::Limit, .limit = index - kFirstLimit, .margin = known};
  }

  /// The most a joint turns between two poses, rad.
  static Scalar turned(const Pose &pose, const Pose &last) {
    Scalar most = 0;
    for (size_t i = 0; i < Traits::kJoints; i++)
      most = std::max(most, std::abs(Traits::joint(pose.q, i) - Traits::joint(last.q, i)));
    return most;
  }
  /// Whether the tool, or the joint, moves further between two poses than max_step
  /// of the linkage's size.
  bool jumps(const Pose &pose, const Pose &last) const {
    return !linkage::detail::within(pose.tool, last.tool, farthest_step_) ||
           !linkage::detail::within(pose.joint, last.joint, farthest_step_);
  }
  /// Whether any of the poses with a joint error does. Beside a singular pose one of
  /// them can go a lot further than the one commanded, over what is between.
  bool any_jumps(const Poses &next, const Poses &last, const Turns &turns) const {
    bool jump = false;
    for (size_t i = 1, was = 1; i < next.count && !jump; i++) {
      while (was < last.count && last.which[was] < next.which[i])
        was++;
      // (one that closes only now comes from nowhere that is known)
      if (was < last.count && last.which[was] == next.which[i])
        jump = jumps(next.pose[i], last.pose[was]) ||
               Traits::swings(linkage_, next.pose[i], turns, true);
    }
    return jump;
  }

  /// How many poses to look at on a move, and how many more for each whole step of its length.
  /// Beside a singular pose one may take the shortest steps all the way, which would be minutes
  /// for a few hundred steps. Of 5.5 million allowed moves of ordinary machines, in steps down to
  /// 3e-4, this refuses 8 lines.
  static constexpr Scalar kLooks{16384}, kLooksForStep{128};
  /// Go along a move that has begun, in steps of `longest` of it, halved where the
  /// next pose is too far from the last.
  template <typename PoseAt, typename TooFar, typename TurnsOf>
  void walk(Move &move, Way &way, Scalar longest, const PoseAt &pose_at, const TooFar &too_far,
            const TurnsOf &turns_of) const {
    longest = std::max(longest, std::numeric_limits<Scalar>::min()); // > 0
    // at the edge of the reach a joint turns with the root of the way that is left: a move may
    // begin or end there, so near either end steps may be as much shorter
    const Scalar shortest = longest * std::min(Scalar(1) / 4096, config_.max_step / 64);
    const auto short_enough = [&](const Scalar &from, const Scalar &to) {
      const Scalar ends = std::max(std::min(from, 1 - to) / 8, shortest * Scalar(1e-6));
      return to - from <= std::min(shortest, ends);
    };
    Scalar done = 0, step = longest;
    // (The same there as back. The tool goes no further than twice the linkage's size, in steps of
    // a quarter of max_step of that, and a joint no more than once round.)
    const Scalar steps = std::min(1 / longest, 8 / config_.max_step);
    const auto most = static_cast<size_t>(std::min(Scalar(4e9), kLooks + kLooksForStep * steps));
    size_t looked = 0;
    while (done < 1) {
      while (!(done + step > done)) // too short to add anything, which would never end
        step *= 2;
      const Scalar next = done + step >= 1 ? Scalar(1) : done + step;
      std::optional<Pose> pose = pose_at(next);
      if (++looked > most)
        pose.reset();
      if (pose && !Traits::finite(*pose))
        pose.reset();
      if (pose &&
          (too_far(*pose, move.pose) || !follows(*pose, move.pose, next - done, way, turns_of))) {
        const Scalar half = step / 2;
        if (!short_enough(done, next) && done + half > done) {
          step = half;
          continue;
        }
        pose.reset(); // a jump, however short the step
      }
      if (!advance(pose, next, way, move))
        break;
      done = next;
      step = std::min(step * 2, longest);
    }
    if (done > 0) // the poses on the way did without these, which nothing looks at there
      Traits::set_angles(linkage_, move.pose, Traits::arms_at(linkage_, move.pose.q));
    if (!(done < 1))
      finish(move);
  }

  /// Solve the poses a joint error makes of the next pose of a move. Whether none of
  /// them jumps from where it was.
  template <typename TurnsOf>
  bool follows(const Pose &pose, const Pose &last, const Scalar &share, Way &way,
               const TurnsOf &turns_of) const {
    const std::optional<Turns> turns = turns_of(pose, last, share);
    if (!turns || Traits::swings(linkage_, pose, *turns, false))
      return false;
    const auto arms = Traits::arms_of(linkage_, pose);
    solve_around(pose, arms, way.next());
    if (custom_)
      Traits::set_angles(linkage_, way.next().pose[0], arms);
    return !any_jumps(way.next(), way.poses[way.last], *turns);
  }

  /// Whether angles are small enough to tell a step from the next, for what they round by. (What is
  /// between larger ones comes out as nothing, and a move of nothing would be allowed.)
  bool tells_steps(const Joints &q) const {
    bool all = true;
    for (size_t i = 0; i < Traits::kJoints; i++)
      all = all && 2 * std::numeric_limits<Scalar>::epsilon() * std::abs(Traits::joint(q, i)) <=
                       config_.max_step;
    return all;
  }

  /// Start a move from a pose, which may be outside.
  bool begin(const Pose &from, Way &way, Move &move) const {
    move.pose = from;
    if (!valid_)
      return false;
    const auto arms = Traits::arms_at(linkage_, from.q);
    if (!tells_steps(from.q) || !Traits::matches(linkage_, from, arms)) {
      move.check = {.reason = Reason::NoPose};
      return false;
    }
    std::array<Scalar, Traits::kJoints> q{};
    for (size_t i = 0; i < q.size(); i++)
      q[i] = motor_angle(Traits::joint(from.q, i), i, Traits::joint(from.q, i));
    move.pose.q = Traits::joints(q);
    Poses &poses = way.poses[way.last];
    solve_around(from, arms, poses);
    way.missing = poses.missing;
    bool inside = way.missing == 0;
    Margins margins{};
    for (size_t i = 0; i < config_.limits.size() + kFirstLimit; i++) {
      measure(i, poses, Scalar(0), way.axis[i], margins);
      const Scalar least = worst(margins, poses, keep(i));
      if (!says_how_far(least)) {
        move.check = refusal(i, 0);
        return false;
      }
      inside = inside && least >= -rounding(i, from);
      for (size_t n = 0; n < poses.count; n++)
        way.least[i][poses.which[n]] = std::min(margins[n] - keep(i), Scalar(0));
    }
    move.inside = inside;
    move.check = {.reason = Reason::Inside};
    return true;
  }

  /// Whether a margin says how far outside it is: if not, nor does it say whether a
  /// move gets further out.
  static bool says_how_far(const Scalar &inside) {
    return inside > -std::numeric_limits<Scalar>::infinity(); // false for NaN
  }

  /// Go on to the next pose of a move, whose neighbours follows() has solved, if it is
  /// allowed.
  bool advance(const std::optional<Pose> &pose, const Scalar &fraction, Way &way,
               Move &move) const {
    if (!pose) {
      move.check = {.reason = Reason::NoPose};
      return false;
    }
    constexpr Scalar epsilon = std::numeric_limits<Scalar>::epsilon();
    const Poses &poses = way.next();
    bool inside = poses.missing == 0;
    Margins margins{};
    for (size_t i = 0; i < config_.limits.size() + kFirstLimit; i++) {
      measure(i, poses, Scalar(0), way.axis[i], margins);
      const Scalar allowance = rounding(i, *pose), kept = keep(i);
      bool allowed = true;
      for (size_t n = 0; n < poses.count; n++) {
        const Scalar m = margins[n] - kept;
        Scalar &least = way.least[i][poses.which[n]];
        if (((way.missing >> poses.which[n]) & 1) != 0) {
          // one that closes only now is nearer in than it was, wherever it is
          allowed = allowed && says_how_far(m);
          least = std::min(m, Scalar(0));
        } else {
          allowed = allowed && m >= least - allowance - Scalar(256) * epsilon * -least;
          least = std::min(std::max(least, m), Scalar(0));
        }
        inside = inside && m >= -allowance;
      }
      if (!allowed) {
        move.check = refusal(i, outside_by(i, margins, poses));
        return false;
      }
    }
    if ((poses.missing & ~way.missing) != 0) { // one that closed no longer does
      move.check = {.reason = Reason::NoPose};
      return false;
    }
    way.missing = poses.missing;
    way.last = 1 - way.last;
    move.inside = move.inside && inside;
    move.pose = *pose;
    move.fraction = fraction;
    return true;
  }

  /// The answer of a move that was allowed all the way.
  void finish(Move &move) const {
    move.fraction = 1;
    if (move.inside)
      return;
    const Check end = check_known(move.pose, Traits::arms_of(linkage_, move.pose));
    if (!end.ok())
      move.check = {.reason = Reason::Returning, .limit = end.limit, .margin = end.margin};
  }

  Linkage linkage_;
  Config config_;
  // worked out once, since neither changes
  std::string problem_{};
  bool valid_{false};
  bool custom_{false};     // whether there is a Custom limit
  uint32_t neighbours_{0}; // the poses that a joint error may make of one
  Scalar length_tolerance_{};
  Scalar farthest_step_{}; // the most a point moves between two poses of a move
  Arms turns_{};           // the unit vectors at the joint errors
  typename Traits::Stops stops_{};
  std::vector<Prepared> prepared_{};
  std::array<std::optional<Scalar>, Traits::kJoints> center_{};
};
} // namespace espp
