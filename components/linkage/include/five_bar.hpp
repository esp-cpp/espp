#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <concepts>
#include <cstddef>
#include <limits>
#include <numbers>
#include <optional>

#include "detail/linkage_math.hpp"
#include "linkage_types.hpp"
#include "matrix.hpp"
#include "vector2d.hpp"

namespace espp {
/**
 * @brief Kinematics of a planar five-bar linkage: two driven arms whose distal
 *        links meet at one shared joint, with the tool anywhere on arm A's
 *        distal link.
 *
 * \code{.unparsed}
 *            pivot_a                     pivot_b      (fixed, driven)
 *               \  q_a                  q_b  /
 *       proximal_a \                        / proximal_b
 *                knee_a                knee_b          (passive)
 *                     \ distal_a  distal_b /
 *                      \                  /
 *                       ---- joint -----               (passive, shared)
 *                              \
 *                               tool                   (on distal A)
 * \endcode
 *
 * Everything is in the linkage's own plane (u, v): positions in any length
 * unit (SI: m), angles in rad, counter-clockwise from +u. The joint angles
 * q = (q_a, q_b) are the proximal links' absolute directions in that plane;
 * JointMap converts a motor's reading to one.
 *
 * A five-bar has up to four assemblies for one tool position (each knee can
 * bend either way) and two for one pair of joint angles (the shared joint can
 * close on either side of the knee-to-knee line). A machine is built in one
 * of them and stays there: passing between them takes a knee going straight
 * or both distal links lining up, which the hardware either cannot do or must
 * not. So the branch is configuration, not a guess from the last pose: Config
 * names which way each knee bends and on which side the joint closes, and
 * forward() and inverse() apply the same three checks, so every pose either
 * returns is one the machine can be in, and forward(inverse(p)) is p.
 *
 * A knee that is straight to within a small tolerance (the reach boundary)
 * matches either bend, and a joint on the knee-to-knee line matches either
 * side (a parallel singularity: singularity() reports both).
 *
 * FiveBar knows the links as lines, not as parts: it does not check that the
 * links, their pins or anything mounted on them miss each other. A branch can
 * carry on through poses the machine cannot reach because one part would
 * pass through another (a crank's pin through the other crank, say), so a
 * machine still needs its own travel limits on top of the branch.
 *
 * The knee ranges (Config::knee_a / knee_b) are the passive knees' stops:
 * inverse() refuses a pose outside them, while forward() still returns it
 * (a live reading pressed a little past a stop is still where the linkage
 * is); within_knee_ranges() tells.
 *
 * Each query takes joint angles or a Pose. Given joint angles it solves
 * forward() again, which is most of the work, so in a control loop solve once
 * and ask about that pose:
 * \code
 * if (const auto pose = five.forward(q)) {
 *   const auto j = five.jacobian(*pose);
 *   const auto tau = five.joint_torques(*pose, load);
 * }
 * \endcode
 *
 * Header-only and no allocation. A FiveBar never changes after construction, so
 * tasks can share one. T is float on a microcontroller, double on a host or in
 * a simulation.
 *
 * \section five_bar_math The math
 *
 * Notation: the pivots \f$\mathbf{p}_A, \mathbf{p}_B\f$; the knees
 * \f$\mathbf{k}_A, \mathbf{k}_B\f$; the shared joint \f$\mathbf{c}\f$; the
 * tool \f$\mathbf{t}\f$. The link lengths are \f$a_1, a_2\f$ (proximal and
 * distal A) and \f$b_1, b_2\f$ (proximal and distal B), and the tool's offset
 * from the joint is \f$(o_x, o_y)\f$ (Config::tool). A unit direction is
 * \f$\mathbf{u}(\theta) = (\cos\theta, \sin\theta)\f$, a quarter turn
 * counter-clockwise is \f$(x, y)^\perp = (-y, x)\f$, and the 2D cross product
 * is \f$\mathbf{v} \times \mathbf{w} = v_x w_y - v_y w_x\f$ (positive when
 * \f$\mathbf{w}\f$ turns counter-clockwise from \f$\mathbf{v}\f$).
 *
 * <b>Forward kinematics</b> (forward()). The knees are where the joint angles
 * point the proximal links:
 * \f[
 *   \mathbf{k}_A = \mathbf{p}_A + a_1 \mathbf{u}(q_A), \qquad
 *   \mathbf{k}_B = \mathbf{p}_B + b_1 \mathbf{u}(q_B)
 * \f]
 * The joint is where the circle of radius \f$a_2\f$ about \f$\mathbf{k}_A\f$
 * meets the circle of radius \f$b_2\f$ about \f$\mathbf{k}_B\f$. With
 * \f$d = |\mathbf{k}_B - \mathbf{k}_A|\f$ and the unit vector
 * \f$\mathbf{n} = (\mathbf{k}_B - \mathbf{k}_A) / d\f$, they meet when
 * \f$|a_2 - b_2| \le d \le a_2 + b_2\f$, at
 * \f[
 *   s = \frac{a_2^2 - b_2^2 + d^2}{2d}, \qquad
 *   h = \sqrt{a_2^2 - s^2}, \qquad
 *   \mathbf{c} = \mathbf{k}_A + s\,\mathbf{n} + \sigma h\,\mathbf{n}^\perp
 * \f]
 * with \f$\sigma = +1\f$ for a joint that closes on the left of
 * \f$\mathbf{k}_A \to \mathbf{k}_B\f$ and \f$-1\f$ for one on the right
 * (Config::closure). The tool is rigid with distal A, whose unit direction is
 * \f$\mathbf{e}_A = (\mathbf{c} - \mathbf{k}_A) / a_2\f$:
 * \f[
 *   \mathbf{t} = \mathbf{c} + o_x \mathbf{e}_A + o_y \mathbf{e}_A^\perp
 * \f]
 * A knee's angle is the signed turn from its proximal link to its distal link,
 * \f$\phi_A = \mathrm{atan2}(\mathbf{u}(q_A) \times \mathbf{e}_A,\;
 * \mathbf{u}(q_A) \cdot \mathbf{e}_A)\f$ (and \f$\phi_B\f$ the same
 * with \f$\mathbf{e}_B = (\mathbf{c} - \mathbf{k}_B) / b_2\f$). Its sign
 * is the bend: \f$\phi > 0\f$ counter-clockwise (Bend::Ccw), \f$\phi < 0\f$
 * clockwise (Bend::Cw). forward() returns the pose only when both bends match
 * the configuration (for arm A the test uses the line from knee A to the tool,
 * which is distal A when the tool is on the joint).
 *
 * <b>Inverse kinematics</b> (inverse(), inverse_all()). Both arms are solved as
 * two-link arms. A two-link arm from pivot \f$\mathbf{p}\f$ with links
 * \f$l_1, l_2\f$ reaches a target \f$\mathbf{x}\f$, at distance
 * \f$\delta = |\mathbf{x} - \mathbf{p}|\f$ with
 * \f$|l_1 - l_2| \le \delta \le l_1 + l_2\f$, with its first link at
 * \f[
 *   q = \beta \pm \alpha, \qquad
 *   \beta = \mathrm{atan2}(x_y - p_y,\; x_x - p_x), \qquad
 *   \alpha = \arccos \frac{l_1^2 + \delta^2 - l_2^2}{2 l_1 \delta}
 * \f]
 * \f$+\alpha\f$ bends the knee clockwise and \f$-\alpha\f$ counter-clockwise;
 * at \f$\alpha = 0\f$ the arm is straight or folded and the two coincide.
 *
 * Arm A runs from \f$\mathbf{p}_A\f$ to the tool: its second link is the rigid
 * body from knee A to the tool, of length and angle (from distal A)
 * \f[
 *   r_A = \sqrt{(a_2 + o_x)^2 + o_y^2}, \qquad
 *   \gamma = \mathrm{atan2}(o_y,\; a_2 + o_x)
 * \f]
 * so \f$q_A\f$ is the two-link solution for \f$(\mathbf{p}_A, a_1, r_A,
 * \mathbf{t})\f$. Turning the knee-to-tool line back by \f$\gamma\f$ gives
 * distal A, and so the joint:
 * \f[
 *   \mathbf{e}_A = R(-\gamma)\,
 *     \frac{\mathbf{t} - \mathbf{k}_A}{|\mathbf{t} - \mathbf{k}_A|}, \qquad
 *   \mathbf{c} = \mathbf{k}_A + a_2 \mathbf{e}_A
 * \f]
 * where \f$R(\theta)\f$ rotates by \f$\theta\f$. Then \f$q_B\f$ is the two-link
 * solution for \f$(\mathbf{p}_B, b_1, b_2, \mathbf{c})\f$. Each sign of each
 * \f$\pm\alpha\f$ is one assembly: up to four, of which inverse() returns the
 * one in the configured assembly (both bends and the closure side, tested as in
 * forward()) with its knees inside their ranges.
 *
 * <b>The Jacobian</b> (jacobian(), joint_torques()). The knees move on their
 * circles:
 * \f[
 *   \frac{\partial \mathbf{k}_A}{\partial q_A} = a_1 \mathbf{u}(q_A)^\perp,
 *   \qquad
 *   \frac{\partial \mathbf{k}_B}{\partial q_B} = b_1 \mathbf{u}(q_B)^\perp
 * \f]
 * The distal links keep their lengths, so the joint moves across each one
 * relative to its knee:
 * \f$\mathbf{e}_A \cdot (d\mathbf{c} - d\mathbf{k}_A) = 0\f$ and
 * \f$\mathbf{e}_B \cdot (d\mathbf{c} - d\mathbf{k}_B) = 0\f$. That is a
 * 2x2 system for the joint's motion,
 * \f[
 *   \begin{bmatrix} \mathbf{e}_A^T \\ \mathbf{e}_B^T \end{bmatrix}
 *   d\mathbf{c} =
 *   \begin{bmatrix} \mathbf{e}_A \cdot d\mathbf{k}_A \\
 *                   \mathbf{e}_B \cdot d\mathbf{k}_B \end{bmatrix},
 *   \qquad
 *   \det = \mathbf{e}_A \times \mathbf{e}_B
 * \f]
 * solved for \f$\partial \mathbf{c} / \partial q_A\f$ (with
 * \f$d\mathbf{k}_B = 0\f$) and \f$\partial \mathbf{c} / \partial q_B\f$ (with
 * \f$d\mathbf{k}_A = 0\f$) by Cramer's rule. The determinant is zero when the
 * distal links line up: a parallel singularity, where the Jacobian is unbounded
 * and jacobian() returns nothing. Distal A turns by
 * \f$d\theta_A = \mathbf{e}_A^\perp \cdot (d\mathbf{c} - d\mathbf{k}_A) / a_2\f$,
 * which carries the tool around the joint:
 * \f[
 *   d\mathbf{t} = d\mathbf{c} + (o_x \mathbf{e}_A^\perp - o_y \mathbf{e}_A)\, d\theta_A,
 *   \qquad
 *   J = \begin{bmatrix} \frac{\partial \mathbf{t}}{\partial q_A} &
 *                       \frac{\partial \mathbf{t}}{\partial q_B} \end{bmatrix}
 * \f]
 * so \f$d\mathbf{t} = J\,d\mathbf{q}\f$. By virtual work
 * (\f$\boldsymbol{\tau} \cdot d\mathbf{q} = \mathbf{F} \cdot d\mathbf{t}\f$), the
 * joint torques that make the tool push with a force \f$\mathbf{F}\f$ are
 * \f$\boldsymbol{\tau} = J^T \mathbf{F}\f$.
 *
 * The other way (inverse_jacobian()), a tool motion \f$d\mathbf{t}\f$ gives the
 * joints' motion without inverting \f$J\f$. The knee-to-tool line, along
 * \f$\mathbf{e}_t = (\mathbf{t} - \mathbf{k}_A) / r_A\f$, keeps its length and
 * turns by \f$d\theta_A\f$:
 * \f[
 *   dq_A = \frac{\mathbf{e}_t \cdot d\mathbf{t}}{a_1\, \mathbf{u}(q_A) \times \mathbf{e}_t},
 *   \qquad
 *   d\theta_A = \frac{\mathbf{e}_t^\perp \cdot (d\mathbf{t} - d\mathbf{k}_A)}{r_A}
 * \f]
 * which carries the joint, and distal B keeps its length too:
 * \f[
 *   d\mathbf{c} = d\mathbf{t} + (\mathbf{c} - \mathbf{t})^\perp d\theta_A,
 *   \qquad
 *   dq_B = \frac{\mathbf{e}_B \cdot d\mathbf{c}}{b_1\, \mathbf{u}(q_B) \times \mathbf{e}_B}
 * \f]
 * It is unbounded where an arm is straight or folded (a serial singularity) and
 * not at a parallel one, where \f$J\f$ is.
 *
 * singularity() reports
 * \f$|\mathbf{u}(q_A) \times (\mathbf{t} - \mathbf{k}_A)| / |\mathbf{t} - \mathbf{k}_A|\f$,
 * \f$|\mathbf{u}(q_B) \times \mathbf{e}_B|\f$ (serial: an arm
 * straight or folded), \f$|\mathbf{e}_A \times \mathbf{e}_B|\f$
 * (parallel) and the condition number \f$\sigma_{max} / \sigma_{min}\f$ of
 * \f$J\f$.
 *
 * \section five_bar_ex1 Example
 * \snippet linkage_example.cpp five bar example
 */
template <std::floating_point T = float> class FiveBar {
public:
  using Vector = Vector2d<T>;                ///< A point or direction in the plane.
  using Bend = linkage::Bend;                ///< Which way a knee bends.
  using Side = linkage::Side;                ///< A side of a line.
  using AngleRange = linkage::AngleRange<T>; ///< A range of angles modulo 2 pi.

  /// @brief The linkage's geometry and the assembly it is built in.
  struct Config {
    Vector pivot_a{}; ///< arm A's driven pivot
    Vector pivot_b{}; ///< arm B's driven pivot
    T proximal_a{0};  ///< pivot A to knee A (> 0)
    T distal_a{0};    ///< knee A to the joint (> 0)
    T proximal_b{0};  ///< pivot B to knee B (> 0)
    T distal_b{0};    ///< knee B to the joint (> 0)
    /// The tool from the joint, rigid with distal A: x along it (away from
    /// knee A), y 90 degrees counter-clockwise of it. Zero: the tool is the joint.
    Vector tool{};
    /// Which way knee A bends: the line from knee A to the tool turns this way
    /// from proximal A (with the tool on the joint, distal A does).
    Bend bend_a{Bend::Ccw};
    Bend bend_b{Bend::Cw}; ///< Which way knee B bends: distal B turns this way from proximal B.
    /// The side of the line knee A -> knee B the joint closes on.
    Side closure{Side::Right};
    /// Knee A's travel: the signed angle from proximal A to distal A (0
    /// straight), modulo 2 pi; none for no stop.
    std::optional<AngleRange> knee_a{};
    std::optional<AngleRange> knee_b{}; ///< Knee B's travel, as knee_a.

    /// @brief The same linkage in another floating point type (a geometry kept
    ///        in double, for a microcontroller's float solver).
    template <std::floating_point U> typename FiveBar<U>::Config cast() const {
      const auto vector = [](const Vector &v) {
        return Vector2d<U>(static_cast<U>(v.x()), static_cast<U>(v.y()));
      };
      typename FiveBar<U>::Config c{.pivot_a = vector(pivot_a),
                                    .pivot_b = vector(pivot_b),
                                    .proximal_a = static_cast<U>(proximal_a),
                                    .distal_a = static_cast<U>(distal_a),
                                    .proximal_b = static_cast<U>(proximal_b),
                                    .distal_b = static_cast<U>(distal_b),
                                    .tool = vector(tool),
                                    .bend_a = bend_a,
                                    .bend_b = bend_b,
                                    .closure = closure};
      if (knee_a)
        c.knee_a = knee_a->template cast<U>();
      if (knee_b)
        c.knee_b = knee_b->template cast<U>();
      return c;
    }
  };

  /// @brief Every point of the linkage in one pose.
  struct Pose {
    Vector q{};       ///< the joint angles (q_a, q_b), rad
    Vector knee_a{};  ///< knee A
    Vector knee_b{};  ///< knee B
    Vector joint{};   ///< the shared joint
    Vector tool{};    ///< the tool
    T knee_angle_a{}; ///< signed angle from proximal A to distal A, rad in [-pi, pi]
    T knee_angle_b{}; ///< signed angle from proximal B to distal B, rad in [-pi, pi]
  };

  /// @brief One assembly for a tool position, with its branch labels.
  struct Solution {
    /// The pose. pose.tool is where it puts the tool: the position solved
    /// for, or just inside the reach when that was past it by no more than
    /// the solver's rounding tolerance.
    Pose pose{};
    Bend bend_a{Bend::Ccw};         ///< which way knee A bends in it
    Bend bend_b{Bend::Ccw};         ///< which way knee B bends in it
    Side closure{Side::Left};       ///< the side of knee A -> knee B its joint is on
    bool configured{false};         ///< its branch is the configured one (bends and closure)
    bool within_knee_ranges{false}; ///< its knees are inside the configured ranges
  };

  /// @brief Every assembly for a tool position (up to four).
  struct Solutions {
    std::array<Solution, 4> solutions{}; ///< the first `count` are set
    size_t count{0};                     ///< how many there are
    /// The first.
    const Solution *begin() const { return solutions.data(); }
    /// Past the last.
    const Solution *end() const { return solutions.data() + count; }
    /// How many.
    size_t size() const { return count; }
    /// Whether there are none (the position is out of reach).
    bool empty() const { return count == 0; }
  };

  /// @brief How close a pose is to a singularity.
  struct Singularity {
    /// |sin| of the angle between proximal A and the line from knee A to the
    /// tool: 0 when arm A is straight or folded (a serial singularity: the
    /// tool cannot move along that line, at the edge of the reach).
    T serial_a{};
    /// |sin| of the angle between proximal B and distal B: 0 when arm B is
    /// straight or folded.
    T serial_b{};
    /// |sin| of the angle between the two distal links: 0 when they line up
    /// (a parallel singularity: the joint can move with the motors held, and
    /// the motors' torques cannot resist a force across the links).
    T parallel{};
    /// The Jacobian's condition number (largest over smallest singular
    /// value): 1 for an isotropic pose, infinite at a singularity.
    T condition{};
    /// Whether any of the three is within tolerance of 0.
    bool is_singular(T tolerance) const {
      return serial_a <= tolerance || serial_b <= tolerance || parallel <= tolerance;
    }
  };

  /**
   * @brief Kinematics for a linkage.
   * @param config Its geometry and assembly; with an invalid one (see
   *        is_valid()) every solver returns nothing.
   */
  explicit FiveBar(const Config &config)
      : config_(config)
      , valid_(usable(config))
      , size_(config.proximal_a + config.distal_a + config.proximal_b + config.distal_b +
              config.tool.magnitude())
      , body_{config.distal_a + config.tool.x(), config.tool.y()}
      , reach_a_(body_.magnitude()) {
    if (!valid_)
      return;
    const T tolerance = linkage::detail::length_tolerance(size_);
    // with the tool on knee A, but for rounding, arm A has no direction from there and
    // no bend: 0 stands for that, and either bend is as good
    const bool on_knee = !(reach_a_ > tolerance);
    inverse_ = {.proximal_a = 1 / config.proximal_a,
                .distal_a = 1 / config.distal_a,
                .proximal_b = 1 / config.proximal_b,
                .distal_b = 1 / config.distal_b,
                .reach_a = on_knee ? T(0) : 1 / reach_a_};
    lengths_a_ = config.proximal_a * (on_knee ? size_ : reach_a_);
    lengths_b_ = config.proximal_b * config.distal_b;
    distals_ = {config.distal_a, config.distal_b, tolerance};
    arm_a_ = {config.proximal_a, reach_a_, tolerance};
    arm_b_ = {config.proximal_b, config.distal_b, tolerance};
  }

  /// @brief The configuration.
  const Config &config() const { return config_; }

  /**
   * @brief Whether the configuration is usable: the lengths finite and > 0,
   *        the pivots and the tool finite, the pivots apart and close enough
   *        for the two arms to meet, the knee ranges (if any) valid.
   */
  bool is_valid() const { return valid_; }

  /**
   * @brief Forward kinematics: the pose at a pair of joint angles.
   * @param q The joint angles (q_a, q_b), rad.
   * @return The pose, or nothing when the distal links cannot meet, the pose
   *         is not in the configured branch (a knee bent the other way), the
   *         angles are not finite or the configuration is invalid. A pose
   *         outside the knee ranges is returned (see within_knee_ranges()).
   */
  std::optional<Pose> forward(const Vector &q) const {
    if (!valid_ || !linkage::detail::finite(q))
      return std::nullopt;
    const Vector arm_a = arm_a_at(q.x()), arm_b = arm_b_at(q.y());
    Pose pose;
    if (!close(q, arm_a, arm_b, pose))
      return std::nullopt;
    set_knee_angles(pose, arm_a, arm_b);
    return pose;
  }

  /**
   * @brief Inverse kinematics in the configured branch.
   * @param tool The tool position.
   * @return The pose that puts the tool there in the configured branch with
   *         the knees inside their ranges (joint angles in [-pi, pi]; see
   *         JointMap::unwrap() for a motor's), or nothing when there is none.
   *         forward(pose.q) gives the same pose back. A position past the
   *         reach by no more than the rounding tolerance (a few hundred
   *         epsilon of the linkage's size) solves to the nearest pose in
   *         reach, and pose.tool says where that is.
   */
  std::optional<Pose> inverse(const Vector &tool) const {
    std::optional<Pose> found;
    assemblies(tool, [&](Pose &p, const Vector &u_a, const Vector &u_b) {
      if (!branch_matches(p))
        return false;
      set_joint_angles(p, u_a, u_b);
      set_knee_angles(p, u_a, u_b);
      if (within_knee_ranges(p))
        found = p;
      return found.has_value();
    });
    return found;
  }

  /**
   * @brief Every assembly that puts the tool at a position, labelled.
   * @param tool The tool position.
   * @return Up to four solutions (one per pair of knee bends), each with its
   *         branch labels and whether it is the configured branch and inside
   *         the knee ranges, those with the configured bends first; none when
   *         the position is out of reach.
   * @note At the reach boundary (a knee straight) that knee's two bends
   *       coincide and the pose is listed once, labelled with the configured
   *       bend. Near the boundary the knee's bend is the square root of a small
   *       difference, so in float the two merge within about sqrt(epsilon) of it.
   */
  Solutions inverse_all(const Vector &tool) const {
    Solutions out;
    const bool ccw_a = config_.bend_a == Bend::Ccw, ccw_b = config_.bend_b == Bend::Ccw;
    const bool left = config_.closure == Side::Left;
    assemblies(tool, [&](Pose &p, const Vector &u_a, const Vector &u_b) {
      set_joint_angles(p, u_a, u_b);
      set_knee_angles(p, u_a, u_b);
      // labels by the same tests as branch_matches(): within its tolerance a
      // knee or the joint takes the configured label
      const bool a = bends_a(p, ccw_a), b = bends_b(p, ccw_b), side = closes(p, left);
      out.solutions[out.count++] = {.pose = p,
                                    .bend_a = a == ccw_a ? Bend::Ccw : Bend::Cw,
                                    .bend_b = b == ccw_b ? Bend::Ccw : Bend::Cw,
                                    .closure = side == left ? Side::Left : Side::Right,
                                    .configured = a && b && side,
                                    .within_knee_ranges = within_knee_ranges(p)};
      return false; // all of them
    });
    return out;
  }

  /**
   * @brief Whether a pose's knees are inside the configured ranges.
   * @param pose A pose of this linkage.
   * @param margin How far past a stop still counts as inside, rad: 0 for a
   *        target (as inverse() checks), the settling error allowed there for
   *        a measured pose.
   * @return True inside, and for a knee with no range.
   */
  bool within_knee_ranges(const Pose &pose, T margin = T(0)) const {
    const T slack = margin + knee_tolerance();
    return (!config_.knee_a || config_.knee_a->contains(pose.knee_angle_a, slack)) &&
           (!config_.knee_b || config_.knee_b->contains(pose.knee_angle_b, slack));
  }

  /**
   * @brief The Jacobian: how the tool moves with the joint angles.
   * @param q The joint angles.
   * @return J with d(tool) = J d(q): column 0 for q_a, column 1 for q_b; or
   *         nothing when forward(q) has no pose or the distal links line up
   *         (a parallel singularity, where it is unbounded).
   */
  std::optional<Matrix2<T>> jacobian(const Vector &q) const {
    const auto pose = forward(q);
    if (!pose)
      return std::nullopt;
    return jacobian(*pose);
  }

  /**
   * @brief The Jacobian at a pose, without solving forward() again.
   * @param p A pose of this linkage (from forward() or inverse()).
   * @return As jacobian(q).
   */
  std::optional<Matrix2<T>> jacobian(const Pose &p) const {
    const auto &c = config_;
    // The knees move along their circles: d(knee) = proximal u_perp dq. The
    // joint keeps its distances to both knees: e_a . (d(joint) - d(knee_a))
    // = 0 and the same for B, two equations for d(joint). The tool turns
    // with distal A: d(tool) = d(joint) + (x e_a_perp - y e_a) d(theta_a),
    // with d(theta_a) = e_a_perp . (d(joint) - d(knee_a)) / distal_a.
    const Vector e_a = (p.joint - p.knee_a) * inverse_.distal_a;
    const Vector e_b = (p.joint - p.knee_b) * inverse_.distal_b;
    const T det = e_a.cross(e_b); // rows e_a, e_b
    if (std::abs(det) <= linkage::detail::straight_tolerance<T>())
      return std::nullopt;
    const T inverse_det = 1 / det;
    const Vector dk_a = (p.knee_a - c.pivot_a).perpendicular(); // per unit dq_a
    const Vector dk_b = (p.knee_b - c.pivot_b).perpendicular(); // per unit dq_b
    // solve [e_a; e_b] x = rhs by Cramer's rule
    const auto solve = [&](T r_a, T r_b) {
      return Vector{(r_a * e_b.y() - e_a.y() * r_b) * inverse_det,
                    (e_a.x() * r_b - r_a * e_b.x()) * inverse_det};
    };
    const Vector dj_a = solve(e_a.dot(dk_a), 0); // d(joint) / dq_a
    const Vector dj_b = solve(0, e_b.dot(dk_b)); // d(joint) / dq_b
    const Vector arm = e_a.perpendicular() * c.tool.x() - e_a * c.tool.y();
    const Vector e_a_perp = e_a.perpendicular();
    const Vector dt_a = dj_a + arm * (e_a_perp.dot(dj_a - dk_a) * inverse_.distal_a);
    const Vector dt_b = dj_b + arm * (e_a_perp.dot(dj_b) * inverse_.distal_a);
    return Matrix2<T>({dt_a.x(), dt_b.x(), dt_a.y(), dt_b.y()});
  }

  /**
   * @brief The inverse Jacobian: how the joint angles move with the tool.
   * @param q The joint angles.
   * @return K with d(q) = K d(tool): the joint speeds for a tool velocity are
   *         K v (a velocity feed-forward), and the force the tool pushes with
   *         for joint torques tau is K^T tau. Nothing when forward(q) has no
   *         pose or an arm is straight or folded (a serial singularity, where
   *         it is unbounded). Unlike jacobian() it exists where the distal
   *         links line up.
   */
  std::optional<Matrix2<T>> inverse_jacobian(const Vector &q) const {
    const auto pose = forward(q);
    if (!pose)
      return std::nullopt;
    return inverse_jacobian(*pose);
  }

  /**
   * @brief The inverse Jacobian at a pose, without solving forward() again.
   * @param p A pose of this linkage (from forward() or inverse()).
   * @return As inverse_jacobian(q).
   */
  std::optional<Matrix2<T>> inverse_jacobian(const Pose &p) const {
    const auto &c = config_;
    const Vector to_tool = p.tool - p.knee_a, to_joint = p.joint - p.knee_b;
    // proximal_a reach_a sin and proximal_b distal_b sin of each arm's bend
    const T sin_a = (p.knee_a - c.pivot_a).cross(to_tool);
    const T sin_b = (p.knee_b - c.pivot_b).cross(to_joint);
    if (!(std::abs(sin_a) > linkage::detail::straight_tolerance<T>() * lengths_a_) ||
        !(std::abs(sin_b) > linkage::detail::straight_tolerance<T>() * lengths_b_))
      return std::nullopt;
    const T inverse_a = 1 / sin_a, inverse_b = 1 / sin_b;
    const Vector dk_a = (p.knee_a - c.pivot_a).perpendicular(); // d(knee A) / dq_a
    const Vector to_joint_from_tool = (p.joint - p.tool).perpendicular();
    // the joint speeds for a tool velocity
    const auto rates = [&](const Vector &v) {
      const T dq_a = to_tool.dot(v) * inverse_a;
      const T turn =
          to_tool.perpendicular().dot(v - dk_a * dq_a) * (inverse_.reach_a * inverse_.reach_a);
      return Vector{dq_a, to_joint.dot(v + to_joint_from_tool * turn) * inverse_b};
    };
    const Vector ku = rates(Vector{1, 0}), kv = rates(Vector{0, 1});
    return Matrix2<T>({ku.x(), kv.x(), ku.y(), kv.y()});
  }

  /**
   * @brief The joint torques that make the tool push with a force (statics,
   *        by virtual work: tau = J^T F).
   * @param q The joint angles.
   * @param force The force the tool applies, in the linkage's plane.
   * @return (tau_a, tau_b), counter-clockwise positive; nothing where
   *         jacobian() has none or the force is not finite. To hold a load,
   *         pass the force that opposes it (for a weight m g pulling -v,
   *         force = (0, m g)).
   */
  std::optional<Vector> joint_torques(const Vector &q, const Vector &force) const {
    const auto pose = forward(q);
    if (!pose)
      return std::nullopt;
    return joint_torques(*pose, force);
  }

  /**
   * @brief The joint torques at a pose, without solving forward() again.
   * @param pose A pose of this linkage (from forward() or inverse()).
   * @param force The force the tool applies, in the linkage's plane.
   * @return As joint_torques(q, force).
   */
  std::optional<Vector> joint_torques(const Pose &pose, const Vector &force) const {
    if (!linkage::detail::finite(force))
      return std::nullopt;
    const auto j = jacobian(pose);
    if (!j)
      return std::nullopt;
    return j->transposed() * force;
  }

  /**
   * @brief How close the pose at a pair of joint angles is to a singularity.
   * @param q The joint angles.
   * @return The measures, or nothing when forward(q) has no pose.
   */
  std::optional<Singularity> singularity(const Vector &q) const {
    const auto pose = forward(q);
    if (!pose)
      return std::nullopt;
    return singularity(*pose);
  }

  /**
   * @brief How close a pose is to a singularity, without solving forward() again.
   * @param pose A pose of this linkage (from forward() or inverse()).
   * @return The measures.
   */
  Singularity singularity(const Pose &pose) const {
    const auto sines = sines_of(pose);
    Singularity s;
    s.serial_a = sines.serial_a;
    s.serial_b = sines.serial_b;
    s.parallel = sines.parallel;
    s.condition = std::numeric_limits<T>::infinity();
    if (const auto j = jacobian(pose)) {
      // the singular values of a 2x2 matrix from its Frobenius norm and determinant
      const T f = (*j)(0, 0) * (*j)(0, 0) + (*j)(0, 1) * (*j)(0, 1) + (*j)(1, 0) * (*j)(1, 0) +
                  (*j)(1, 1) * (*j)(1, 1);
      const T det = std::abs(j->determinant());
      const T big = std::sqrt((f + std::sqrt(std::max(f * f - 4 * det * det, T(0)))) / 2);
      if (big > 0 && det > 0)
        s.condition = big * big / det; // big / small, with small = det / big
    }
    return s;
  }

  /**
   * @brief Whether a pose is one this machine can be in: its points where its joint
   *        angles and the links put them, in the configured assembly. forward()'s
   *        and inverse()'s are; one of inverse_all()'s other assemblies, of another
   *        linkage or put together by hand may not be.
   * @param pose The pose. Its knee angles are looked at when they have a range.
   * @return True to 1/1000 of the linkage's size, and 0.002 rad of a knee angle,
   *         whether the knees are within their ranges or not. False when it is not
   *         finite. (Nearer than that to a singular pose, another assembly's is the
   *         same one.)
   */
  bool matches(const Pose &pose) const {
    return linkage::detail::finite(pose.q) &&
           fits(pose, arm_a_at(pose.q.x()), arm_b_at(pose.q.y()));
  }

protected:
  /// A Workspace solves many poses near one, and shares work between them.
  friend struct linkage::detail::Traits<FiveBar>;

  /// How far a knee's angle can round past its stop: inverse() and forward()
  /// reach the same pose by different arithmetic.
  static constexpr T knee_tolerance() { return T(64) * std::numeric_limits<T>::epsilon(); }
  /// Whether knee A (the line from it to the tool) or knee B bends a way.
  bool bends_a(const Pose &p, bool counter_clockwise) const {
    return linkage::detail::turns(p.knee_a - config_.pivot_a, p.tool - p.knee_a, lengths_a_,
                                  counter_clockwise);
  }
  bool bends_b(const Pose &p, bool counter_clockwise) const {
    return linkage::detail::turns(p.knee_b - config_.pivot_b, p.joint - p.knee_b, lengths_b_,
                                  counter_clockwise);
  }

  /// The configured branch: both knees bent the configured way, the joint on
  /// the configured side of the knee line. The same test for forward() and
  /// inverse(), so each returns only what the other does.
  bool branch_matches(const Pose &p) const {
    return bends_a(p, config_.bend_a == Bend::Ccw) && bends_b(p, config_.bend_b == Bend::Ccw) &&
           closes(p, config_.closure == Side::Left);
  }

  /// Whether a pose's joint is left (or right) of the line knee A -> knee B.
  static bool closes(const Pose &p, bool left) {
    return linkage::detail::on_side(p.knee_a, p.knee_b, p.joint, left);
  }

  /// A proximal link, from its pivot to its knee, at a joint angle.
  Vector arm_a_at(T q) const { return linkage::detail::direction(q) * config_.proximal_a; }
  Vector arm_b_at(T q) const { return linkage::detail::direction(q) * config_.proximal_b; }

  /// matches(), with the proximal links at its joint angles.
  bool fits(const Pose &pose, const Vector &arm_a, const Vector &arm_b) const {
    using namespace linkage::detail;
    const auto &c = config_;
    if (!valid_ || !finite(pose.q) || !finite(pose.knee_a) || !finite(pose.knee_b) ||
        !finite(pose.joint) || !finite(pose.tool))
      return false;
    const T tolerance = pose_tolerance(size_);
    const Vector e_a = (pose.joint - pose.knee_a) * inverse_.distal_a,
                 e_b = (pose.joint - pose.knee_b) * inverse_.distal_b;
    const Vector tool = pose.knee_a + e_a * body_.x() + e_a.perpendicular() * body_.y();
    // a knee is as good as straight for longer, the longer the link after it
    const T bend = 2 * straight_tolerance<T>();
    const T bend_a = std::max(tolerance, bend * reach_a_),
            bend_b = std::max(tolerance, bend * c.distal_b);
    const auto bent = [&](const std::optional<AngleRange> &range, T angle, const Vector &arm,
                          T inverse, const Vector &e) {
      return !range ||
             within(direction(angle), Vector{arm.dot(e), arm.cross(e)} * inverse, T(0.002));
    };
    return within(c.pivot_a + arm_a, pose.knee_a, tolerance) &&
           within(c.pivot_b + arm_b, pose.knee_b, tolerance) &&
           spans(pose.knee_a, pose.joint, c.distal_a, tolerance) &&
           spans(pose.knee_b, pose.joint, c.distal_b, tolerance) &&
           within(tool, pose.tool, tolerance) &&
           is_beside(pose.knee_a, pose.knee_b, pose.joint, c.closure == Side::Left, tolerance) &&
           is_beside(c.pivot_a, pose.knee_a, pose.tool, c.bend_a == Bend::Ccw, bend_a) &&
           is_beside(c.pivot_b, pose.knee_b, pose.joint, c.bend_b == Bend::Ccw, bend_b) &&
           bent(c.knee_a, pose.knee_angle_a, arm_a, inverse_.proximal_a, e_a) &&
           bent(c.knee_b, pose.knee_angle_b, arm_b, inverse_.proximal_b, e_b);
  }

  /// forward() from the proximal links at the joint angles, without the knee angles,
  /// which cost more than all of the rest. Whether there is a pose.
  bool close(const Vector &q, const Vector &arm_a, const Vector &arm_b, Pose &pose) const {
    const auto &c = config_;
    pose.q = q;
    pose.knee_a = c.pivot_a + arm_a;
    pose.knee_b = c.pivot_b + arm_b;
    // the joint: circle (knee A, distal A) meets circle (knee B, distal B), on
    // the configured side of knee A -> knee B
    if (!distals_.pin(pose.knee_a, pose.knee_b, c.closure == Side::Left, pose.joint))
      return false;
    const Vector e_a = (pose.joint - pose.knee_a) * inverse_.distal_a;
    pose.tool = pose.joint + e_a * c.tool.x() + e_a.perpendicular() * c.tool.y();
    // the rest of branch_matches(): it is on that side by how it was made
    return linkage::detail::turns(arm_a, pose.tool - pose.knee_a, lengths_a_,
                                  c.bend_a == Bend::Ccw) &&
           linkage::detail::turns(arm_b, pose.joint - pose.knee_b, lengths_b_,
                                  c.bend_b == Bend::Ccw);
  }

  /// Fill in a pose's joint angles, from the proximal links' directions.
  static void set_joint_angles(Pose &p, const Vector &u_a, const Vector &u_b) {
    p.q = Vector{linkage::detail::angle_of(u_a), linkage::detail::angle_of(u_b)};
  }
  /// Fill in a pose's knee angles, from its points and its proximal links, or their
  /// directions (of any length: less rounded than the difference of two points).
  static void set_knee_angles(Pose &p, const Vector &arm_a, const Vector &arm_b) {
    p.knee_angle_a = linkage::detail::angle_of(bend(arm_a, p.joint - p.knee_a));
    p.knee_angle_b = linkage::detail::angle_of(bend(arm_b, p.joint - p.knee_b));
  }
  /// A vector at the angle between two links, as long as their lengths multiplied.
  static Vector bend(const Vector &before, const Vector &after) {
    return Vector{before.dot(after), before.cross(after)};
  }

  /// Singularity's three sines.
  Singularity sines_of(const Pose &pose) const {
    const Vector a = pose.knee_a - config_.pivot_a, b = pose.knee_b - config_.pivot_b;
    const Vector e_a = (pose.joint - pose.knee_a) * inverse_.distal_a;
    const Vector e_b = (pose.joint - pose.knee_b) * inverse_.distal_b;
    return {.serial_a = std::abs(a.cross(pose.tool - pose.knee_a)) *
                        (inverse_.proximal_a * inverse_.reach_a),
            .serial_b = std::abs(b.cross(e_b)) * inverse_.proximal_b,
            .parallel = std::abs(e_a.cross(e_b))};
  }

  /// The configured assembly with the tool at a position, whether its knees are in
  /// their ranges or not, without the knee angles.
  std::optional<Pose> solve(const Vector &tool) const {
    std::optional<Pose> found;
    assemblies(tool, [&](Pose &p, const Vector &u_a, const Vector &u_b) {
      if (!branch_matches(p))
        return false;
      set_joint_angles(p, u_a, u_b);
      found = p;
      return true;
    });
    return found;
  }

  /**
   * Visit each assembly that puts the tool at a position (up to four), the
   * configured bends first, until `visit(pose, u_a, u_b)` returns true: the pose has
   * its points and no angles yet, and the others are its proximal links' directions.
   */
  template <typename Visit> void assemblies(const Vector &tool, const Visit &visit) const {
    const auto &c = config_;
    // Arm A is a two-link arm from pivot A to the tool: proximal A, then the
    // rigid distal body from knee A to the tool. With the tool on knee A, q_b
    // cannot be found from it.
    if (!valid_ || !linkage::detail::finite(tool) || !(inverse_.reach_a > 0))
      return;
    std::array<Vector, 2> u_a{}, u_b{};
    const size_t n_a = arm_a_.first_links(c.pivot_a, tool, c.bend_a == Bend::Ccw, u_a);
    for (size_t i = 0; i < n_a; i++) {
      Pose p;
      p.knee_a = c.pivot_a + u_a[i] * c.proximal_a;
      // a unit vector even just past the reach, where |tool - knee_a| is a
      // little more than reach_a: the pose then stays consistent (forward()
      // reproduces it) and its tool lands on the reach instead
      const Vector e = linkage::detail::to_unit(tool - p.knee_a, inverse_.reach_a);
      // turned back by the body's angle from distal A, atan2(body.y, body.x)
      const Vector distal_a = Vector{e.dot(body_), body_.cross(e)} * inverse_.reach_a;
      p.joint = p.knee_a + distal_a * c.distal_a;
      p.tool = p.joint + distal_a * c.tool.x() + distal_a.perpendicular() * c.tool.y();
      const size_t n_b = arm_b_.first_links(c.pivot_b, p.joint, c.bend_b == Bend::Ccw, u_b);
      for (size_t j = 0; j < n_b; j++) {
        p.knee_b = c.pivot_b + u_b[j] * c.proximal_b;
        if (visit(p, u_a[i], u_b[j]))
          return;
      }
    }
  }

  /// Whether a configuration is usable: is_valid().
  static bool usable(const Config &c) {
    if (!linkage::detail::positive(c.proximal_a) || !linkage::detail::positive(c.distal_a) ||
        !linkage::detail::positive(c.proximal_b) || !linkage::detail::positive(c.distal_b))
      return false;
    if (!linkage::detail::finite(c.pivot_a) || !linkage::detail::finite(c.pivot_b) ||
        !linkage::detail::finite(c.tool))
      return false;
    if ((c.knee_a && !c.knee_a->is_valid()) || (c.knee_b && !c.knee_b->is_valid()))
      return false;
    // each arm's end stays in a ring about its pivot: the rings must meet
    const T base = c.pivot_a.distance(c.pivot_b);
    const T far_a = c.proximal_a + c.distal_a, near_a = std::abs(c.proximal_a - c.distal_a);
    const T far_b = c.proximal_b + c.distal_b, near_b = std::abs(c.proximal_b - c.distal_b);
    return base > linkage::detail::tiny<T>() && base <= far_a + far_b && near_a <= base + far_b &&
           near_b <= base + far_a;
  }

  /// 1 / each length: a division costs a microcontroller as much as a dozen products.
  struct Inverse {
    T proximal_a{}, distal_a{}, proximal_b{}, distal_b{}, reach_a{};
  };

  Config config_;
  // worked out once, since the configuration never changes
  bool valid_{false};
  T size_{};      ///< its links' lengths added up, and the tool's offset
  Vector body_{}; ///< knee A to the tool, in distal A's frame (x along it)
  T reach_a_{};   ///< its length
  Inverse inverse_{};
  T lengths_a_{}; ///< proximal A's times the reach, and proximal B's times distal B's
  T lengths_b_{};
  linkage::detail::LinkPair<T> distals_{}; ///< knee A to the joint to knee B
  linkage::detail::LinkPair<T> arm_a_{};   ///< pivot A to knee A to the tool
  linkage::detail::LinkPair<T> arm_b_{};   ///< pivot B to knee B to the joint
};
} // namespace espp
