#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <numbers>
#include <optional>

#include "angle.hpp"
#include "matrix.hpp"
#include "vector2d.hpp"

namespace espp {
namespace linkage {
/// Which way a knee bends: the link after the knee turns counter-clockwise or
/// clockwise from the link before it.
enum class Bend : uint8_t {
  Ccw = 0, ///< the distal link turns counter-clockwise from the proximal one
  Cw = 1,  ///< the distal link turns clockwise from the proximal one
};

/// The side of a directed line a point is on.
enum class Side : uint8_t {
  Left = 0,  ///< counter-clockwise of the line's direction
  Right = 1, ///< clockwise of the line's direction
};

/**
 * @brief A range of angles taken modulo 2 pi, so a range across +-pi works.
 *
 * An angle is inside when it is min plus a turn of 0 to (max - min), after
 * adding any number of whole turns. A range of a whole turn or more contains
 * every angle.
 */
template <std::floating_point T> struct AngleRange {
  T min{-std::numbers::pi_v<T>}; ///< rad
  T max{std::numbers::pi_v<T>};  ///< rad (>= min)

  /// Both finite and min <= max.
  bool is_valid() const { return std::isfinite(min) && std::isfinite(max) && min <= max; }

  /// Whether an angle (rad, any number of turns) is inside the range.
  bool contains(T angle) const {
    constexpr T two_pi = 2 * std::numbers::pi_v<T>;
    if (!std::isfinite(angle) || !is_valid())
      return false;
    if (max - min >= two_pi)
      return true;
    T offset = std::fmod(angle - min, two_pi);
    if (offset < 0)
      offset += two_pi;
    return offset <= max - min;
  }
};
} // namespace linkage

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
 * Header-only, no allocation, no state beyond the configuration; T is float
 * on a microcontroller, double on a host or in a simulation.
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
 * \f$\boldsymbol{\tau} = J^T \mathbf{F}\f$. singularity() reports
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
      : config_(config) {}

  /// @brief The configuration.
  const Config &config() const { return config_; }

  /**
   * @brief Whether the configuration is usable: the lengths finite and > 0,
   *        the pivots and the tool finite, the pivots apart and close enough
   *        for the two arms to meet, the knee ranges (if any) valid.
   */
  bool is_valid() const {
    const auto &c = config_;
    const auto positive = [](T v) { return std::isfinite(v) && v > 0; };
    if (!positive(c.proximal_a) || !positive(c.distal_a) || !positive(c.proximal_b) ||
        !positive(c.distal_b))
      return false;
    if (!finite(c.pivot_a) || !finite(c.pivot_b) || !finite(c.tool))
      return false;
    if ((c.knee_a && !c.knee_a->is_valid()) || (c.knee_b && !c.knee_b->is_valid()))
      return false;
    const T base = c.pivot_a.distance(c.pivot_b);
    return base > tiny() && base <= c.proximal_a + c.distal_a + c.proximal_b + c.distal_b;
  }

  /**
   * @brief Forward kinematics: the pose at a pair of joint angles.
   * @param q The joint angles (q_a, q_b), rad.
   * @return The pose, or nothing when the distal links cannot meet, the pose
   *         is not in the configured branch (a knee bent the other way), the
   *         angles are not finite or the configuration is invalid. A pose
   *         outside the knee ranges is returned (see within_knee_ranges()).
   */
  std::optional<Pose> forward(const Vector &q) const {
    if (!is_valid() || !finite(q))
      return std::nullopt;
    const auto &c = config_;
    const Vector knee_a = c.pivot_a + direction(q.x()) * c.proximal_a;
    const Vector knee_b = c.pivot_b + direction(q.y()) * c.proximal_b;
    // the joint: circle (knee A, distal A) meets circle (knee B, distal B), on
    // the configured side of knee A -> knee B
    const Vector between = knee_b - knee_a;
    const T d = between.magnitude();
    const T tol = length_tolerance();
    if (d < tiny() || d > c.distal_a + c.distal_b + tol ||
        d < std::abs(c.distal_a - c.distal_b) - tol)
      return std::nullopt;
    const T along = (c.distal_a * c.distal_a - c.distal_b * c.distal_b + d * d) / (2 * d);
    const T h = std::sqrt(std::max(c.distal_a * c.distal_a - along * along, T(0)));
    const Vector unit = between / d;
    const T side = c.closure == Side::Left ? T(1) : T(-1);
    const Vector joint = knee_a + unit * along + unit.perpendicular() * (side * h);
    Pose pose = complete(q, knee_a, knee_b, joint);
    if (!branch_matches(pose))
      return std::nullopt;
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
    const auto all = inverse_all(tool);
    const auto it = std::find_if(all.begin(), all.end(), [](const Solution &s) {
      return s.configured && s.within_knee_ranges;
    });
    if (it == all.end())
      return std::nullopt;
    return it->pose;
  }

  /**
   * @brief Every assembly that puts the tool at a position, labelled.
   * @param tool The tool position.
   * @return Up to four solutions (one per pair of knee bends), each with its
   *         branch labels and whether it is the configured branch and inside
   *         the knee ranges; none when the position is out of reach.
   * @note At the reach boundary (a knee straight) that knee's two bends
   *       coincide and the pose is listed once, labelled with the configured
   *       bend. Near the boundary the knee's angle comes from acos, so in
   *       float the two merge within about sqrt(epsilon) of it.
   */
  Solutions inverse_all(const Vector &tool) const {
    Solutions out;
    if (!is_valid() || !finite(tool))
      return out;
    const auto &c = config_;
    // Arm A is a two-link arm from pivot A to the tool: proximal A, then the
    // rigid distal body from knee A to the tool (length reach_a, turned
    // gamma from distal A).
    const Vector body{c.distal_a + c.tool.x(), c.tool.y()};
    const T reach_a = body.magnitude();
    if (reach_a < tiny())
      return out; // the tool is on knee A: q_b cannot be found from it
    const T gamma = std::atan2(body.y(), body.x());
    std::array<T, 2> q_a{};
    const size_t n_a = two_link(c.pivot_a, c.proximal_a, reach_a, tool, q_a);
    for (size_t i = 0; i < n_a; i++) {
      const Vector knee_a = c.pivot_a + direction(q_a[i]) * c.proximal_a;
      // a unit vector even just past the reach, where |tool - knee_a| is a
      // little more than reach_a: the pose then stays consistent (forward()
      // reproduces it) and its tool lands on the reach instead
      const Vector to_tool = (tool - knee_a).normalized();
      const Vector distal_a = rotate(to_tool, -gamma);
      const Vector joint = knee_a + distal_a * c.distal_a;
      std::array<T, 2> q_b{};
      const size_t n_b = two_link(c.pivot_b, c.proximal_b, c.distal_b, joint, q_b);
      for (size_t j = 0; j < n_b; j++) {
        const Vector knee_b = c.pivot_b + direction(q_b[j]) * c.proximal_b;
        Solution s;
        s.pose = complete(Vector{q_a[i], q_b[j]}, knee_a, knee_b, joint);
        const Pose &p = s.pose;
        // labels by the same tests as branch_matches(): within its tolerance
        // a knee or the joint takes the configured label
        const bool ccw_a = c.bend_a == Bend::Ccw, ccw_b = c.bend_b == Bend::Ccw;
        const bool left = c.closure == Side::Left;
        const bool is_ccw_a =
            turns(p.knee_a - c.pivot_a, p.tool - p.knee_a, ccw_a) ? ccw_a : !ccw_a;
        const bool is_ccw_b =
            turns(p.knee_b - c.pivot_b, p.joint - p.knee_b, ccw_b) ? ccw_b : !ccw_b;
        const bool is_left = closes(p, left) ? left : !left;
        s.bend_a = is_ccw_a ? Bend::Ccw : Bend::Cw;
        s.bend_b = is_ccw_b ? Bend::Ccw : Bend::Cw;
        s.closure = is_left ? Side::Left : Side::Right;
        s.configured = branch_matches(p);
        s.within_knee_ranges = within_knee_ranges(s.pose);
        out.solutions[out.count++] = s;
      }
    }
    return out;
  }

  /// @brief Whether a pose's knees are inside the configured ranges (true
  ///        for a knee with no range).
  bool within_knee_ranges(const Pose &pose) const {
    return (!config_.knee_a || config_.knee_a->contains(pose.knee_angle_a)) &&
           (!config_.knee_b || config_.knee_b->contains(pose.knee_angle_b));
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
    if (!finite(force))
      return std::nullopt;
    const auto j = jacobian(q);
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
    const Vector u_a = direction(q.x()), u_b = direction(q.y());
    const Vector e_a = (pose->joint - pose->knee_a).normalized();
    const Vector e_b = (pose->joint - pose->knee_b).normalized();
    const Vector to_tool = (pose->tool - pose->knee_a).normalized();
    Singularity s;
    s.serial_a = std::abs(u_a.cross(to_tool));
    s.serial_b = std::abs(u_b.cross(e_b));
    s.parallel = std::abs(e_a.cross(e_b));
    s.condition = std::numeric_limits<T>::infinity();
    if (const auto j = jacobian(*pose)) {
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

protected:
  static Vector direction(T angle) { return Vector{std::cos(angle), std::sin(angle)}; }
  static Vector rotate(const Vector &v, T angle) {
    const T co = std::cos(angle), si = std::sin(angle);
    return Vector{co * v.x() - si * v.y(), si * v.x() + co * v.y()};
  }
  static bool finite(const Vector &v) { return std::isfinite(v.x()) && std::isfinite(v.y()); }
  static T tiny() { return std::numeric_limits<T>::min() * T(1e6); }

  /// The length scale of the linkage, for tolerances.
  T scale() const {
    const auto &c = config_;
    return c.proximal_a + c.distal_a + c.proximal_b + c.distal_b + c.tool.magnitude();
  }
  /// How far past a reach limit a length may be and still count as on it.
  T length_tolerance() const { return T(256) * std::numeric_limits<T>::epsilon() * scale(); }
  /// |sin| below which a knee counts as straight (either bend). The angle of
  /// a nearly straight knee is ill-conditioned (acos near 1), so this is
  /// about sqrt(epsilon).
  static T straight_tolerance() { return T(4) * std::sqrt(std::numeric_limits<T>::epsilon()); }
  /// |sin| below which the joint counts as on the knee-to-knee line (either
  /// side). The side is a cross product of well-conditioned vectors, so this
  /// is a few epsilon: a wider one would let inverse() return a pose of the
  /// other closure, which forward() of its angles does not reproduce.
  static T line_tolerance() { return T(64) * std::numeric_limits<T>::epsilon(); }
  /// Whether `after` turns counter-clockwise (or clockwise) from `before`, or
  /// the two are in line (to straight_tolerance()).
  static bool turns(const Vector &before, const Vector &after, bool counter_clockwise) {
    const T m = before.magnitude() * after.magnitude();
    if (!(m > 0))
      return true;
    const T s = before.cross(after) / m;
    if (std::abs(s) <= straight_tolerance())
      return true;
    return (s > 0) == counter_clockwise;
  }

  /// The configured branch: both knees bent the configured way, the joint on
  /// the configured side of the knee line. The same test for forward() and
  /// inverse(), so each returns only what the other does.
  bool branch_matches(const Pose &p) const {
    const auto &c = config_;
    if (!turns(p.knee_a - c.pivot_a, p.tool - p.knee_a, c.bend_a == Bend::Ccw))
      return false;
    if (!turns(p.knee_b - c.pivot_b, p.joint - p.knee_b, c.bend_b == Bend::Ccw))
      return false;
    return closes(p, c.closure == Side::Left);
  }

  /// Whether a pose's joint is left (or right) of the line knee A -> knee B,
  /// or on it (to line_tolerance()).
  static bool closes(const Pose &p, bool left) {
    const Vector knee_line = p.knee_b - p.knee_a;
    const Vector to_joint = p.joint - p.knee_a;
    const T m = knee_line.magnitude() * to_joint.magnitude();
    if (!(m > 0))
      return true;
    const T s = knee_line.cross(to_joint) / m;
    if (std::abs(s) <= line_tolerance())
      return true;
    return (s > 0) == left;
  }

  /// Fill a pose from its joint angles, knees and joint.
  Pose complete(const Vector &q, const Vector &knee_a, const Vector &knee_b,
                const Vector &joint) const {
    const auto &c = config_;
    Pose p;
    p.q = q;
    p.knee_a = knee_a;
    p.knee_b = knee_b;
    p.joint = joint;
    const Vector e_a = (joint - knee_a) / c.distal_a;
    p.tool = joint + e_a * c.tool.x() + e_a.perpendicular() * c.tool.y();
    const Vector u_a = direction(q.x()), u_b = direction(q.y());
    const Vector e_b = (joint - knee_b) / c.distal_b;
    p.knee_angle_a = std::atan2(u_a.cross(e_a), u_a.dot(e_a));
    p.knee_angle_b = std::atan2(u_b.cross(e_b), u_b.dot(e_b));
    return p;
  }

  /**
   * The two directions of a two-link arm's first link that put the end of
   * its second link at a target (one when the arm is straight or folded).
   * @return How many (0 when out of reach).
   */
  size_t two_link(const Vector &pivot, T first, T second, const Vector &target,
                  std::array<T, 2> &angles) const {
    const Vector to = target - pivot;
    const T d = to.magnitude();
    const T tol = length_tolerance();
    if (d < tiny() || d > first + second + tol || d < std::abs(first - second) - tol)
      return 0;
    const T cos_interior =
        std::clamp((first * first + d * d - second * second) / (2 * first * d), T(-1), T(1));
    const T interior = std::acos(cos_interior);
    const T base = std::atan2(to.y(), to.x());
    angles[0] = wrap_angle(base + interior);
    angles[1] = wrap_angle(base - interior);
    return interior > 0 ? 2 : 1;
  }

  /// The analytic Jacobian at a pose; nothing at a parallel singularity.
  std::optional<Matrix2<T>> jacobian(const Pose &p) const {
    const auto &c = config_;
    // The knees move along their circles: d(knee) = proximal u_perp dq. The
    // joint keeps its distances to both knees: e_a . (d(joint) - d(knee_a))
    // = 0 and the same for B, two equations for d(joint). The tool turns
    // with distal A: d(tool) = d(joint) + (x e_a_perp - y e_a) d(theta_a),
    // with d(theta_a) = e_a_perp . (d(joint) - d(knee_a)) / distal_a.
    const Vector e_a = (p.joint - p.knee_a) / c.distal_a;
    const Vector e_b = (p.joint - p.knee_b) / c.distal_b;
    const T det = e_a.cross(e_b); // rows e_a, e_b
    if (std::abs(det) <= straight_tolerance())
      return std::nullopt;
    const Vector dk_a = direction(p.q.x()).perpendicular() * c.proximal_a; // per unit dq_a
    const Vector dk_b = direction(p.q.y()).perpendicular() * c.proximal_b; // per unit dq_b
    // solve [e_a; e_b] x = rhs by Cramer's rule
    const auto solve = [&](T r_a, T r_b) {
      return Vector{(r_a * e_b.y() - e_a.y() * r_b) / det, (e_a.x() * r_b - r_a * e_b.x()) / det};
    };
    const Vector dj_a = solve(e_a.dot(dk_a), 0); // d(joint) / dq_a
    const Vector dj_b = solve(0, e_b.dot(dk_b)); // d(joint) / dq_b
    const Vector arm = e_a.perpendicular() * c.tool.x() - e_a * c.tool.y();
    const Vector e_a_perp = e_a.perpendicular();
    const Vector dt_a = dj_a + arm * (e_a_perp.dot(dj_a - dk_a) / c.distal_a);
    const Vector dt_b = dj_b + arm * (e_a_perp.dot(dj_b) / c.distal_a);
    return Matrix2<T>({dt_a.x(), dt_b.x(), dt_a.y(), dt_b.y()});
  }

  Config config_;
};
} // namespace espp
