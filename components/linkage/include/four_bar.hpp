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
#include "vector2d.hpp"

namespace espp {
/**
 * @brief Kinematics of a planar four-bar linkage: a driven crank, a coupler
 *        and a rocker, with the tool on the rocker or the coupler.
 *
 * \code{.unparsed}
 *          crank_pin ------ coupler ------ joint            (passive)
 *             /                              \
 *      crank /                                \ rocker ... tool
 *           / q                                \
 *        pivot_a (fixed, driven)            pivot_b (fixed, passive)
 * \endcode
 *
 * Everything is in the linkage's own plane (u, v): positions in any length
 * unit (SI: m), angles in rad, counter-clockwise from +u. The crank angle q is
 * the crank's absolute direction in that plane; JointMap converts a motor's
 * reading to one.
 *
 * At one crank angle the coupler and the rocker close in two ways, with the
 * joint on either side of the line from the crank's pin to the rocker's pivot.
 * A machine is built in one and can only leave it through a dead point (the
 * coupler and the rocker in line, where the crank's travel ends), so the side
 * is configuration: Config::closure. Config::from_points() reads it, and the
 * lengths, off one drawing of the machine.
 *
 * A parallelogram (opposite links equal: Config::parallelogram()) is the
 * exception. When its crank passes the line through the pivots all four links
 * line up, and it can carry on as a parallelogram or fold into the crossed form,
 * so there the side changes without the machine changing. For it closure names
 * the form instead, by the side with the crank counter-clockwise of pivot A ->
 * pivot B: Left the parallelogram, Right the crossed one, and either is followed
 * all the way round. In that line the crank alone does not hold the rocker
 * (singularity() says so): a machine that passes it needs something else to, such
 * as a second crank. Any other linkage whose links can all line up (the shortest
 * and longest as long as the other two) keeps its side there: keep its travel to
 * one side of it.
 *
 * The tool is rigid with the rocker (a wheel on a swing arm) or the coupler. A
 * tool on a part that a parallel link keeps at a fixed angle, such as a fork
 * that holds its wheel upright, sits at a constant offset from the pin that
 * carries it: Config::parallel_offset.
 *
 * With one motor the tool follows a curve, so the inverse takes one coordinate:
 * inverse(V(0, 1), h) is the pose whose tool is at height h. If the tool passes
 * that height more than once in Config::travel there is no one answer, and
 * inverse() gives none; inverse_all() lists them.
 *
 * Each query takes a crank angle or a Pose. Given an angle it solves forward()
 * again, so in a control loop solve once and ask about that pose.
 *
 * FourBar knows the links as lines, not as parts: it does not check that they
 * miss each other. Give the machine's own stops in Config::travel.
 *
 * Header-only and no allocation. A FourBar never changes after construction, so
 * tasks can share one. T is float on a microcontroller, double on a host or in
 * a simulation.
 *
 * \section four_bar_math The math
 *
 * Notation: the pivots \f$\mathbf{p}_A\f$ (crank) and \f$\mathbf{p}_B\f$
 * (rocker); the crank's pin \f$\mathbf{k}\f$; the joint \f$\mathbf{c}\f$; the
 * tool \f$\mathbf{t}\f$; the crank, coupler and rocker lengths \f$a, b, r\f$.
 * \f$\mathbf{u}(\theta) = (\cos\theta, \sin\theta)\f$,
 * \f$(x, y)^\perp = (-y, x)\f$ and
 * \f$\mathbf{v} \times \mathbf{w} = v_x w_y - v_y w_x\f$, as in FiveBar.
 *
 * <b>Forward kinematics</b> (forward()). The crank's pin is
 * \f$\mathbf{k} = \mathbf{p}_A + a\,\mathbf{u}(q)\f$. The joint is where the
 * circle of radius \f$b\f$ about \f$\mathbf{k}\f$ meets the circle of radius
 * \f$r\f$ about \f$\mathbf{p}_B\f$. With \f$d = |\mathbf{p}_B - \mathbf{k}|\f$ and
 * \f$\mathbf{n} = (\mathbf{p}_B - \mathbf{k}) / d\f$ they meet when
 * \f$|b - r| \le d \le b + r\f$, at
 * \f[
 *   s = \frac{b^2 - r^2 + d^2}{2d}, \qquad
 *   \mathbf{c} = \mathbf{k} + s\,\mathbf{n} \pm \sqrt{b^2 - s^2}\;\mathbf{n}^\perp
 * \f]
 * with + for a joint on the left of \f$\mathbf{k} \to \mathbf{p}_B\f$ and - for one
 * on the right (Config::closure). The coupler's and the rocker's directions are
 * \f$\mathbf{e}_b = (\mathbf{c} - \mathbf{k}) / b\f$ and
 * \f$\mathbf{e}_r = (\mathbf{c} - \mathbf{p}_B) / r\f$. With the tool's offset
 * \f$(o_x, o_y)\f$ (Config::tool) and the parallel offset \f$\mathbf{w}\f$,
 * \f[
 *   \mathbf{t} = \mathbf{c} + o_x \mathbf{e} + o_y \mathbf{e}^\perp + \mathbf{w}
 * \f]
 * where \f$\mathbf{e}\f$ is the direction of the link that carries the tool.
 *
 * <b>The Jacobian</b> (jacobian(), joint_torque()). The coupler keeps its length,
 * so the crank's pin and the joint move equally along it. With
 * \f$d\mathbf{k} = a\,\mathbf{u}(q)^\perp dq\f$ and
 * \f$d\mathbf{c} = r\,\mathbf{e}_r^\perp d\theta_r\f$ that gives the links' turn
 * rates:
 * \f[
 *   \frac{d\theta_r}{dq} =
 *     \frac{a\,(\mathbf{u}(q) \times \mathbf{e}_b)}{r\,(\mathbf{e}_r \times \mathbf{e}_b)},
 *   \qquad
 *   \frac{d\theta_b}{dq} =
 *     \frac{a\,(\mathbf{u}(q) \times \mathbf{e}_r)}{b\,(\mathbf{e}_r \times \mathbf{e}_b)}
 * \f]
 * A tool on the rocker turns about \f$\mathbf{p}_B\f$, and one on the coupler
 * about the moving pin, both without the parallel offset:
 * \f[
 *   \frac{d\mathbf{t}}{dq} =
 *     (\mathbf{t} - \mathbf{w} - \mathbf{p}_B)^\perp \frac{d\theta_r}{dq}
 *   \qquad \mbox{or} \qquad
 *   \frac{d\mathbf{t}}{dq} = a\,\mathbf{u}(q)^\perp +
 *     (\mathbf{t} - \mathbf{w} - \mathbf{k})^\perp \frac{d\theta_b}{dq}
 * \f]
 * By virtual work the crank torque that makes the tool push with a force
 * \f$\mathbf{F}\f$ is \f$\tau = \mathbf{F} \cdot d\mathbf{t}/dq\f$. Where
 * \f$\mathbf{e}_r \times \mathbf{e}_b = 0\f$ the coupler and the rocker line up: a
 * dead point, the end of the crank's travel, where the rates are unbounded.
 * Where \f$\mathbf{u}(q) \times \mathbf{e}_b = 0\f$ the crank and the coupler line
 * up: the rocker stops there and turns back, and any load on it needs no
 * torque.
 *
 * <b>Inverse kinematics</b> (inverse(), inverse_all()). Find q with
 * \f$\mathbf{n} \cdot \mathbf{t} = h\f$ for a unit axis \f$\mathbf{n}\f$. A tool on
 * the rocker stays on a circle about \f$\mathbf{p}_B + \mathbf{w}\f$, of radius
 * \f$R = \sqrt{(r + o_x)^2 + o_y^2}\f$, turned
 * \f$\gamma = \mathrm{atan2}(o_y, r + o_x)\f$ from the rocker, so the rocker's
 * direction is
 * \f[
 *   \theta_r = \mathrm{atan2}(n_y, n_x) - \gamma \pm
 *     \arccos \frac{h - \mathbf{n} \cdot (\mathbf{p}_B + \mathbf{w})}{R}
 * \f]
 * That fixes the joint, and the crank is the first link of a two-link arm
 * \f$(\mathbf{p}_A, a, b)\f$ that reaches it (see FiveBar). A point on the
 * coupler follows a curve of the sixth degree instead, with no such formula:
 * its crossings are bracketed along the travel and bisected, well over a hundred
 * forward solves, so keep that out of a fast loop.
 *
 * <b>A parallelogram</b> (\f$a = r\f$ and \f$b = |\mathbf{p}_B - \mathbf{p}_A|\f$)
 * needs none of this: the coupler keeps the direction of the pivots' line and the
 * rocker turns with the crank,
 * \f[
 *   \mathbf{c} = \mathbf{k} + (\mathbf{p}_B - \mathbf{p}_A), \qquad
 *   \frac{d\theta_r}{dq} = 1, \qquad \frac{d\theta_b}{dq} = 0
 * \f]
 * so every point of it moves on a circle with the crank's angle, its inverse is
 * in closed form whichever link carries the tool, and nothing is ill-conditioned
 * where the links line up. The crossed form's joint is that one mirrored in the
 * line \f$\mathbf{k} \to \mathbf{p}_B\f$.
 *
 * \section four_bar_ex1 Example
 * \snippet linkage_example.cpp four bar example
 */
template <std::floating_point T = float> class FourBar {
public:
  using Vector = Vector2d<T>;                ///< A point or direction in the plane.
  using Side = linkage::Side;                ///< A side of a line.
  using Link = linkage::Link;                ///< The link that carries the tool.
  using AngleRange = linkage::AngleRange<T>; ///< A range of angles modulo 2 pi.

  /// @brief The linkage's joints in one pose, as read off a drawing.
  struct Points {
    Vector pivot_a{};             ///< the crank's fixed, driven pivot
    Vector pivot_b{};             ///< the rocker's fixed pivot
    Vector crank_pin{};           ///< where the crank meets the coupler
    Vector joint{};               ///< where the coupler meets the rocker
    Vector tool_pin{};            ///< the point of the rocker or coupler that carries the tool
    Link tool_link{Link::Rocker}; ///< the link that point is on
    std::optional<Vector>
        tool{}; ///< the tool, if a parallel link holds it off its pin; else the pin
  };

  /// @brief The linkage's geometry and the assembly it is built in.
  struct Config {
    Vector pivot_a{}; ///< the crank's fixed, driven pivot
    Vector pivot_b{}; ///< the rocker's fixed pivot
    T crank{0};       ///< pivot A to the crank's pin (> 0)
    T coupler{0};     ///< the crank's pin to the joint (> 0)
    T rocker{0};      ///< pivot B to the joint (> 0)
    /// The side of the line crank pin -> pivot B the joint is on. (With opposite
    /// links equal: Left the parallelogram, Right the crossed form, at every
    /// crank angle.)
    Side closure{Side::Left};
    Link tool_link{Link::Rocker}; ///< the link the tool is rigid with
    /// The tool from the joint, rigid with tool_link: x along the link (away from
    /// its other end), y 90 degrees counter-clockwise of it. Zero: the joint.
    Vector tool{};
    /// Added to the tool in the plane, whatever the pose: the tool on a part a
    /// parallel link keeps at a fixed angle.
    Vector parallel_offset{};
    /// The crank's travel, modulo 2 pi; none for all of it.
    std::optional<AngleRange> travel{};

    /**
     * @brief The configuration of a linkage drawn in one pose.
     * @param p Its joints in that pose. Any pose will do, except a dead point
     *        (the coupler and rocker in line), which does not show the side.
     * @return The lengths, the closure and the tool; set travel separately.
     * @note It is a parallelogram only if the drawing's opposite links are equal
     *       to about a millionth of its size: parallelogram() makes them so.
     */
    static Config from_points(const Points &p) {
      const Vector end = p.tool_link == Link::Rocker ? p.pivot_b : p.crank_pin;
      const Vector along = (p.joint - end).normalized();
      const Vector offset = p.tool_pin - p.joint;
      Config c{.pivot_a = p.pivot_a,
               .pivot_b = p.pivot_b,
               .crank = p.pivot_a.distance(p.crank_pin),
               .coupler = p.crank_pin.distance(p.joint),
               .rocker = p.pivot_b.distance(p.joint),
               .closure = (p.pivot_b - p.crank_pin).cross(p.joint - p.crank_pin) >= 0 ? Side::Left
                                                                                      : Side::Right,
               .tool_link = p.tool_link,
               .tool = Vector{along.dot(offset), along.cross(offset)},
               .parallel_offset = p.tool ? *p.tool - p.tool_pin : Vector{}};
      if (c.opposite_links_equal()) { // which form, not which side
        const Vector parallel = p.crank_pin + (p.pivot_b - p.pivot_a);
        c.closure = p.joint.distance(parallel) <=
                            p.joint.distance(mirrored(parallel, p.crank_pin, p.pivot_b))
                        ? Side::Left
                        : Side::Right;
      }
      return c;
    }

    /**
     * @brief A parallelogram: the coupler keeps the direction of pivot A -> pivot
     *        B, whatever the crank does.
     * @param pivot_a The crank's fixed, driven pivot.
     * @param pivot_b The rocker's fixed pivot; the coupler is as long as they are
     *        apart.
     * @param arm The length of the crank and of the rocker.
     * @param tool The tool from the joint, rigid with \p tool_link (as
     *        Config::tool).
     * @param tool_link The link the tool is on.
     * @return The configuration; set travel separately.
     */
    static Config parallelogram(const Vector &pivot_a, const Vector &pivot_b, T arm,
                                const Vector &tool = Vector{},
                                linkage::Link tool_link = Link::Coupler) {
      return {.pivot_a = pivot_a,
              .pivot_b = pivot_b,
              .crank = arm,
              .coupler = pivot_a.distance(pivot_b),
              .rocker = arm,
              .closure = Side::Left,
              .tool_link = tool_link,
              .tool = tool};
    }

    /// @brief Whether opposite links are equal, to about a millionth of the
    ///        linkage's size: a parallelogram, or its crossed form.
    bool opposite_links_equal() const {
      const T base = pivot_a.distance(pivot_b);
      const T tolerance = T(2e-6) * (crank + coupler + rocker + base);
      return std::abs(crank - rocker) <= tolerance && std::abs(coupler - base) <= tolerance;
    }

    /// @brief The same linkage in another floating point type (a geometry kept
    ///        in double, for a microcontroller's float solver).
    template <std::floating_point U> typename FourBar<U>::Config cast() const {
      const auto vector = [](const Vector &v) {
        return Vector2d<U>(static_cast<U>(v.x()), static_cast<U>(v.y()));
      };
      typename FourBar<U>::Config c{.pivot_a = vector(pivot_a),
                                    .pivot_b = vector(pivot_b),
                                    .crank = static_cast<U>(crank),
                                    .coupler = static_cast<U>(coupler),
                                    .rocker = static_cast<U>(rocker),
                                    .closure = closure,
                                    .tool_link = tool_link,
                                    .tool = vector(tool),
                                    .parallel_offset = vector(parallel_offset)};
      if (travel)
        c.travel = travel->template cast<U>();
      return c;
    }
  };

  /// @brief Every point of the linkage in one pose.
  struct Pose {
    T q{};              ///< the crank angle, rad
    Vector crank_pin{}; ///< where the crank meets the coupler
    Vector joint{};     ///< where the coupler meets the rocker
    Vector tool{};      ///< the tool
    T coupler_angle{};  ///< direction from the crank's pin to the joint, rad in [-pi, pi]
    T rocker_angle{};   ///< direction from pivot B to the joint, rad in [-pi, pi]
  };

  /// @brief Every pose whose tool has a coordinate, by crank angle.
  struct Solutions {
    std::array<Pose, 8> poses{}; ///< the first `count` are set
    size_t count{0};             ///< how many there are
    /// The first.
    const Pose *begin() const { return poses.data(); }
    /// Past the last.
    const Pose *end() const { return poses.data() + count; }
    /// How many.
    size_t size() const { return count; }
    /// Whether there are none.
    bool empty() const { return count == 0; }
  };

  /// @brief How close a pose is to a singularity.
  struct Singularity {
    /// |sin| of the transmission angle, between the coupler and the rocker: 0 at
    /// a dead point, where the crank's travel ends and it cannot push the
    /// rocker on (or where a parallelogram's links line up, and it does not
    /// hold it). Designs usually stay above about 0.64 (40 degrees).
    T transmission{};
    /// |sin| of the angle between the crank and the coupler: 0 in toggle, where
    /// the rocker stops and turns back, and a load on it needs no crank torque.
    T toggle{};
    /// Whether either is within tolerance of 0.
    bool is_singular(T tolerance) const { return transmission <= tolerance || toggle <= tolerance; }
  };

  /**
   * @brief Kinematics for a linkage.
   * @param config Its geometry and assembly; with an invalid one (see
   *        is_valid()) every solver returns nothing.
   */
  explicit FourBar(const Config &config)
      : config_(config)
      , valid_(usable(config))
      , size_(config.crank + config.coupler + config.rocker +
              config.pivot_a.distance(config.pivot_b) + config.tool.magnitude())
      , length_tolerance_(linkage::detail::length_tolerance(size_))
      , base_(config.pivot_b - config.pivot_a)
      , equal_(config.opposite_links_equal()) {
    if (!valid_)
      return;
    inverse_ = {
        .crank = 1 / config.crank, .coupler = 1 / config.coupler, .rocker = 1 / config.rocker};
    links_ = {config.coupler, config.rocker, length_tolerance_};
    arm_ = {config.crank, config.coupler, length_tolerance_};
    swing_ = swing();
  }

  /// @brief The configuration.
  const Config &config() const { return config_; }

  /**
   * @brief Whether the configuration is usable: the lengths finite and > 0, the
   *        pivots, the tool and the offset finite, the pivots apart, the links
   *        able to close at some crank angle, the travel (if any) valid.
   */
  bool is_valid() const { return valid_; }

  /**
   * @brief Forward kinematics: the pose at a crank angle.
   * @param q The crank angle, rad.
   * @return The pose, or nothing when the coupler and rocker cannot meet there
   *         (past a dead point), the angle is not finite or the configuration is
   *         invalid. A pose outside the travel is returned (a live reading
   *         pressed a little past a stop is still where the linkage is; see
   *         within_travel()).
   */
  std::optional<Pose> forward(T q) const {
    if (!valid_ || !std::isfinite(q))
      return std::nullopt;
    Pose pose;
    if (!close(q, crank_at(q), pose))
      return std::nullopt;
    set_link_angles(pose);
    return pose;
  }

  /**
   * @brief Inverse kinematics: the pose whose tool has a coordinate.
   * @param axis The direction the coordinate is along (any length but 0):
   *        (0, 1) for the tool's height v.
   * @param value The tool's position along the axis, in length units.
   * @return The pose, its crank angle inside the travel (between its ends, or in
   *         [-pi, pi] with no travel), or nothing when the tool never gets there
   *         in the travel, or does more than once (see inverse_all(); a travel
   *         that ends where the tool turns back leaves one).
   *         forward(pose.q) gives the same pose. A value past the tool's reach
   *         by no more than the rounding tolerance (a few hundred epsilon of
   *         the linkage's size) solves to the nearest pose.
   * @note For a tool on the coupler this is a search (except a
   *       parallelogram's): see the class docs.
   */
  std::optional<Pose> inverse(const Vector &axis, T value) const {
    const auto all = inverse_all(axis, value);
    if (all.size() != 1)
      return std::nullopt;
    return all.poses[0];
  }

  /**
   * @brief Every pose in the travel whose tool has a coordinate.
   * @param axis As inverse().
   * @param value As inverse().
   * @return The poses, by crank angle; none when there are none. Two that meet,
   *         as the tool turns back (closer than about sqrt(epsilon) rad), are
   *         listed once. For a tool on the coupler, two that lie within a step of
   *         the search (5 degrees of the crank) may be missed, or one that close to
   *         where the links stop closing or the joint of a kite flips over.
   */
  Solutions inverse_all(const Vector &axis, T value) const {
    Solutions out;
    if (!valid_ || !linkage::detail::finite(axis) || !std::isfinite(value) ||
        !(axis.magnitude() > 0))
      return out;
    const Vector n = axis.normalized();
    if (parallel())
      solve_parallel(n, value, out);
    else if (config_.tool_link == Link::Rocker)
      solve_rocker(n, value, out);
    else
      search(n, value, out);
    std::sort(out.poses.begin(), out.poses.begin() + out.count,
              [](const Pose &a, const Pose &b) { return a.q < b.q; });
    return out;
  }

  /**
   * @brief Whether a pose's crank is inside the travel.
   * @param pose A pose of this linkage.
   * @param margin How far past a stop still counts as inside, rad: 0 for a
   *        target (as inverse() checks), the settling error allowed there for
   *        a measured pose.
   * @return True inside, and with no travel configured.
   */
  bool within_travel(const Pose &pose, T margin = T(0)) const {
    return !config_.travel || config_.travel->contains(pose.q, margin + travel_tolerance());
  }

  /**
   * @brief The Jacobian: how the tool moves with the crank.
   * @param q The crank angle.
   * @return d(tool) / dq: the tool's velocity per rad/s of the crank; or nothing
   *         when forward(q) has no pose or it is at a dead point, where this is
   *         unbounded (a parallelogram's is not, where its links line up).
   */
  std::optional<Vector> jacobian(T q) const {
    const auto pose = forward(q);
    if (!pose)
      return std::nullopt;
    return jacobian(*pose);
  }

  /**
   * @brief The Jacobian at a pose, without solving forward() again.
   * @param pose A pose of this linkage (from forward() or inverse()).
   * @return As jacobian(q).
   */
  std::optional<Vector> jacobian(const Pose &pose) const {
    const auto m = motion(pose);
    if (std::abs(m.sin_transmission) <= linkage::detail::straight_tolerance<T>())
      return std::nullopt;
    return m.tool / m.sin_transmission;
  }

  /**
   * @brief The crank torque that makes the tool push with a force (statics, by
   *        virtual work).
   * @param q The crank angle.
   * @param force The force the tool applies, in the linkage's plane.
   * @return The torque, counter-clockwise positive; nothing where jacobian() has
   *         none or the force is not finite. To hold a load, pass the force
   *         that opposes it (for a weight m g pulling -v, force = (0, m g)).
   */
  std::optional<T> joint_torque(T q, const Vector &force) const {
    const auto pose = forward(q);
    if (!pose)
      return std::nullopt;
    return joint_torque(*pose, force);
  }

  /**
   * @brief The crank torque at a pose, without solving forward() again.
   * @param pose A pose of this linkage (from forward() or inverse()).
   * @param force The force the tool applies, in the linkage's plane.
   * @return As joint_torque(q, force).
   */
  std::optional<T> joint_torque(const Pose &pose, const Vector &force) const {
    if (!linkage::detail::finite(force))
      return std::nullopt;
    const auto j = jacobian(pose);
    if (!j)
      return std::nullopt;
    return j->dot(force);
  }

  /**
   * @brief How close the pose at a crank angle is to a singularity.
   * @param q The crank angle.
   * @return The measures, or nothing when forward(q) has no pose.
   */
  std::optional<Singularity> singularity(T q) const {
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
    const auto &c = config_;
    const Vector coupler = pose.joint - pose.crank_pin;
    return {.transmission = std::abs((pose.joint - c.pivot_b).cross(coupler)) *
                            (inverse_.rocker * inverse_.coupler),
            .toggle = std::abs((pose.crank_pin - c.pivot_a).cross(coupler)) *
                      (inverse_.crank * inverse_.coupler)};
  }

  /**
   * @brief Whether a pose is one this machine can be in: its points where its crank
   *        angle and the links put them, on the configured side. forward()'s and
   *        inverse()'s are; one of another linkage or put together by hand may not
   *        be.
   * @param pose The pose. Its coupler and rocker angles are not looked at.
   * @return True to 1/1000 of the linkage's size, whether the crank is within its
   *         travel or not. False when it is not finite.
   */
  bool matches(const Pose &pose) const {
    return std::isfinite(pose.q) && fits(pose, crank_at(pose.q));
  }

protected:
  /// A Workspace solves many poses near one, and shares work between them.
  friend struct linkage::detail::Traits<FourBar>;

  /// The crank, from pivot A to its pin, at an angle.
  Vector crank_at(T q) const { return linkage::detail::direction(q) * config_.crank; }

  /// matches(), with the crank at its angle.
  bool fits(const Pose &pose, const Vector &crank) const {
    using namespace linkage::detail;
    const auto &c = config_;
    if (!valid_ || !std::isfinite(pose.q) || !finite(pose.crank_pin) || !finite(pose.joint) ||
        !finite(pose.tool))
      return false;
    const T tolerance = pose_tolerance(size_);
    if (!within(c.pivot_a + crank, pose.crank_pin, tolerance) ||
        !spans(pose.crank_pin, pose.joint, c.coupler, tolerance) ||
        !spans(c.pivot_b, pose.joint, c.rocker, tolerance))
      return false;
    return (parallel() ? within(pose.joint, pose.crank_pin + base_, tolerance)
                       : is_beside(pose.crank_pin, c.pivot_b, pose.joint,
                                   joint_left(pose.crank_pin), tolerance)) &&
           within(tool_at(pose.crank_pin, pose.joint), pose.tool, tolerance);
  }

  /// forward() from the crank at its angle, without the coupler's and the rocker's
  /// angles, which cost more than all of the rest. Whether there is a pose.
  bool close(T q, const Vector &crank, Pose &p) const {
    const auto &c = config_;
    p.q = q;
    p.crank_pin = c.pivot_a + crank;
    if (equal_) {
      // the parallelogram's joint, exact where the links line up as well
      p.joint = p.crank_pin + base_;
      if (!parallel()) {
        if (!((p.crank_pin - c.pivot_b).magnitude_squared() > linkage::detail::tiny<T>()))
          return false; // a crossed rhombus folded on itself: any joint would do
        p.joint = mirrored(p.joint, p.crank_pin, c.pivot_b);
      }
    } else if (!links_.pin(p.crank_pin, c.pivot_b, c.closure == Side::Left, p.joint)) {
      return false;
    }
    p.tool = tool_at(p.crank_pin, p.joint);
    return true;
  }

  /// Where the tool is, from the ends of the link that carries it.
  Vector tool_at(const Vector &crank_pin, const Vector &joint) const {
    const auto &c = config_;
    const Vector along = c.tool_link == Link::Rocker ? (joint - c.pivot_b) * inverse_.rocker
                                                     : (joint - crank_pin) * inverse_.coupler;
    return joint + along * c.tool.x() + along.perpendicular() * c.tool.y() + c.parallel_offset;
  }

  /// Fill in a pose's coupler and rocker angles, from its points.
  void set_link_angles(Pose &p) const {
    p.coupler_angle = linkage::detail::angle_of(p.joint - p.crank_pin);
    p.rocker_angle = linkage::detail::angle_of(p.joint - config_.pivot_b);
  }

  /// A point mirrored in the line from -> to.
  static Vector mirrored(const Vector &point, const Vector &from, const Vector &to) {
    const Vector along = to - from, v = point - from;
    return from + along * (2 * along.dot(v) / along.magnitude_squared()) - v;
  }
  /// Whether it is a parallelogram, not crossed.
  bool parallel() const { return equal_ && config_.closure == Side::Left; }
  /// Whether the joint is left of the line crank pin -> pivot B with the crank's
  /// pin here. Where a crossed parallelogram's links line up it changes sides.
  bool joint_left(const Vector &crank_pin) const {
    const bool left = config_.closure == Side::Left;
    return equal_ && base_.cross(crank_pin - config_.pivot_a) < 0 ? !left : left;
  }

  /// How far a crank angle can round past a stop: inverse() solves for it.
  static constexpr T travel_tolerance() { return T(64) * std::numeric_limits<T>::epsilon(); }
  /// How close two solutions may be and still be one: near where the tool turns
  /// back the crank angle is ill-conditioned.
  static T merge_tolerance() { return T(2) * linkage::detail::straight_tolerance<T>(); }

  /// d(tool) / dq as a fraction, so its sign is known even at a dead point.
  struct Motion {
    Vector tool{};        ///< the numerator
    T sin_transmission{}; ///< the denominator: rocker x coupler, unit vectors
  };
  Motion motion(const Pose &p) const {
    const auto &c = config_;
    const Vector crank = p.crank_pin - c.pivot_a;                            // a u
    const Vector along_coupler = (p.joint - p.crank_pin) * inverse_.coupler; // e_b
    const Vector along_rocker = (p.joint - c.pivot_b) * inverse_.rocker;     // e_r
    const T sine = along_rocker.cross(along_coupler);
    const Vector pin = p.tool - c.parallel_offset;
    if (parallel()) // the rocker turns with the crank, the coupler does not turn
      return {c.tool_link == Link::Rocker ? (pin - c.pivot_b).perpendicular()
                                          : crank.perpendicular(),
              T(1)};
    if (c.tool_link == Link::Rocker)
      return {(pin - c.pivot_b).perpendicular() * (crank.cross(along_coupler) * inverse_.rocker),
              sine};
    return {crank.perpendicular() * sine + (pin - p.crank_pin).perpendicular() *
                                               (crank.cross(along_rocker) * inverse_.coupler),
            sine};
  }

  /// Add the pose at a crank angle, if its tool is at the value, it is in the travel
  /// and not one already there. The tool is somewhere else where the joint flips over,
  /// as a kite's does (crank and base of one length, coupler and rocker of another)
  /// when the crank's pin passes pivot B.
  void add(T q, const Vector &n, T value, Solutions &out) const {
    if (config_.travel)
      q = unwrap_angle(q, (config_.travel->min + config_.travel->max) / 2);
    const auto pose = forward(q);
    if (!pose || !within_travel(*pose) || out.count == out.poses.size() ||
        std::abs(n.dot(pose->tool) - value) > linkage::detail::straight_tolerance<T>() * size_)
      return;
    if (std::any_of(out.begin(), out.end(), [&](const Pose &p) {
          return std::abs(angle_difference(p.q, q)) <= merge_tolerance();
        }))
      return;
    out.poses[out.count++] = *pose;
  }

  /// Visit the turns of a rigid body about a centre that put one of its points,
  /// at `arm` from the centre when not turned, at `value` along an axis.
  template <typename Visit>
  void turns_to(const Vector &n, T value, const Vector &centre, const Vector &arm,
                const Visit &visit) const {
    const T radius = arm.magnitude(), height = value - n.dot(centre);
    if (radius < linkage::detail::tiny<T>() || std::abs(height) > radius + length_tolerance_)
      return;
    const T turn = std::acos(std::clamp(height / radius, T(-1), T(1)));
    const T middle = std::atan2(n.y(), n.x()) - std::atan2(arm.y(), arm.x());
    visit(middle + turn);
    if (turn > 0) // not the top or the bottom of the circle
      visit(middle - turn);
  }

  /// inverse_all() for a parallelogram, in closed form: the coupler does not
  /// turn, and the rocker's direction is the crank's.
  void solve_parallel(const Vector &n, T value, Solutions &out) const {
    const auto &c = config_;
    const auto visit = [&](T q) { add(wrap_angle(q), n, value, out); };
    if (c.tool_link == Link::Rocker) {
      turns_to(n, value, c.pivot_b + c.parallel_offset, Vector{c.rocker + c.tool.x(), c.tool.y()},
               visit);
      return;
    }
    const Vector along = base_ * inverse_.coupler;
    const Vector tool = along * c.tool.x() + along.perpendicular() * c.tool.y();
    turns_to(n, value, c.pivot_b + tool + c.parallel_offset, Vector{c.crank, 0}, visit);
  }

  /// inverse_all() for a tool on the rocker, in closed form.
  void solve_rocker(const Vector &n, T value, Solutions &out) const {
    const auto &c = config_;
    turns_to(n, value, c.pivot_b + c.parallel_offset, Vector{c.rocker + c.tool.x(), c.tool.y()},
             [&](T rocker) {
               const Vector joint = c.pivot_b + linkage::detail::direction(rocker) * c.rocker;
               std::array<Vector, 2> cranks{};
               const size_t count = arm_.first_links(c.pivot_a, joint, true, cranks);
               for (size_t i = 0; i < count; i++) {
                 // the crank reaches that joint in either assembly: keep the machine's
                 const Vector pin = c.pivot_a + cranks[i] * c.crank;
                 if (linkage::detail::on_side(pin, c.pivot_b, joint, joint_left(pin)))
                   add(linkage::detail::angle_of(cranks[i]), n, value, out);
               }
             });
  }

  /// A crank angle tried by search().
  struct Sample {
    T q{};              ///< the crank angle
    bool closes{false}; ///< whether the linkage closes there
    T above{};          ///< how far the tool is past the value
    bool rising{false}; ///< whether that grows with q
    bool past() const { return above >= 0; }
  };

  /// inverse_all() by walking the travel: each step that crosses the value, or
  /// turns back towards it, is bisected. A step is 5 degrees, so two turns
  /// within one could be missed.
  void search(const Vector &n, T value, Solutions &out) const {
    constexpr T pi = std::numbers::pi_v<T>;
    constexpr int kSteps = 72;
    T first = -pi, span = 2 * pi;
    if (config_.travel) {
      first = config_.travel->min;
      span = std::min(config_.travel->max - config_.travel->min, span);
    }
    const auto sample = [&](T q) {
      Pose pose;
      if (!close(q, crank_at(q), pose))
        return Sample{.q = q};
      const auto m = motion(pose);
      return Sample{.q = q,
                    .closes = true,
                    .above = n.dot(pose.tool) - value,
                    .rising = n.dot(m.tool) * m.sin_transmission > 0};
    };
    // the last sample like `a` between it and `b`, by a test that a passes and b does not
    const auto bisect = [&](Sample a, Sample b, const auto &like_a) {
      for (int i = 0; i < std::numeric_limits<T>::digits; i++) {
        const Sample middle = sample((a.q + b.q) / 2);
        (like_a(middle) ? a : b) = middle;
      }
      return a;
    };
    // Only a change of side is a crossing: on a nearly straight path many
    // angles are within the rounding tolerance of one value. Where the tool
    // turns back, or at the end of a stretch, it may just miss the value: that
    // is a pose too when it is only this solve's own rounding (a few epsilon),
    // or, up to the whole tolerance, when there is no other (a value just past
    // the tool's reach).
    std::optional<Sample> near_miss;
    // (returns whether they are on two sides)
    const auto cross = [&](const Sample &a, const Sample &b) {
      if (a.past() == b.past())
        return false;
      add(bisect(a, b, [&](const Sample &s) { return s.past() == a.past(); }).q, n, value, out);
      return true;
    };
    const auto touch = [&](const Sample &s) {
      if (std::abs(s.above) <= length_tolerance_ / 32)
        add(s.q, n, value, out);
      else if (!near_miss || std::abs(s.above) < std::abs(near_miss->above))
        near_miss = s;
    };
    // between two samples where it closes, turning back at most once
    const auto step = [&](const Sample &a, const Sample &b) {
      if (cross(a, b))
        return true;
      // on one side at both, but heading for the value and back
      if (a.rising == b.rising || a.rising == a.past())
        return false;
      const Sample turn = bisect(a, b, [&](const Sample &s) { return s.rising == a.rising; });
      if (cross(a, turn)) {
        cross(turn, b);
        return true;
      }
      touch(turn);
      return false;
    };
    const auto closes = [](const Sample &s) { return s.closes; };
    Sample last = sample(first);
    bool starting = true; // at the start of a stretch that closes
    for (int i = 1; i <= kSteps; i++) {
      const Sample next = sample(first + span * static_cast<T>(i) / static_cast<T>(kSteps));
      if (last.closes || next.closes) {
        // where it stops closing in between is a dead point: search up to it
        const Sample from = last.closes ? last : bisect(next, last, closes);
        const Sample to = next.closes ? next : bisect(last, next, closes);
        const bool ending = !next.closes || i == kSteps;
        if (!step(from, to)) {
          if (starting || !last.closes)
            touch(from);
          if (ending)
            touch(to);
        }
      }
      starting = false;
      last = next;
    }
    if (out.empty() && near_miss && std::abs(near_miss->above) <= length_tolerance_)
      add(near_miss->q, n, value, out);
  }

  /// Whether a configuration is usable: is_valid().
  static bool usable(const Config &c) {
    using namespace linkage::detail;
    if (!positive(c.crank) || !positive(c.coupler) || !positive(c.rocker))
      return false;
    if (!finite(c.pivot_a) || !finite(c.pivot_b) || !finite(c.tool) || !finite(c.parallel_offset))
      return false;
    if (c.travel && !c.travel->is_valid())
      return false;
    // the crank's pin is from |base - crank| to base + crank away from pivot B,
    // and the coupler and rocker span |coupler - rocker| to coupler + rocker
    const T base = c.pivot_a.distance(c.pivot_b);
    return base > tiny<T>() && std::abs(base - c.crank) <= c.coupler + c.rocker &&
           std::abs(c.coupler - c.rocker) <= base + c.crank;
  }

  /// About the most the joint or the tool goes out and back as the crank turns, for each rad
  /// of it and with its pin 1 away from pivot B: less in proportion as that is further. The
  /// line between the two turns by crank / distance. And their distance d itself goes out
  /// and back by up to base * crank * turn^2 / (8 d), which turns the rocker by up to the
  /// root of 2 * coupler / (rocker * d) times that, where it is in line with the coupler;
  /// and the coupler the same with the two lengths swapped. (A tool about as far from the
  /// joint as that is from pivot B can go up to twice as far, since both add up, but that was
  /// less than a step wherever it was tried.)
  T swing() const {
    const auto &c = config_;
    const auto turn = [&](T link, T other) {
      return c.crank + std::sqrt(base_.magnitude() * c.crank * other / link) / 2;
    };
    const T tool = c.tool.magnitude(), rocker = turn(c.rocker, c.coupler);
    return std::max(c.rocker * rocker,
                    tool * (c.tool_link == Link::Rocker ? rocker : turn(c.coupler, c.rocker)));
  }

  /// 1 / each length: a division costs a microcontroller as much as a dozen products.
  struct Inverse {
    T crank{}, coupler{}, rocker{};
  };

  Config config_;
  // worked out once, since the configuration never changes
  bool valid_{false};
  T size_{};             ///< its links' lengths added up, the fixed one with them, and the tool's
  T length_tolerance_{}; ///< how far past a reach limit a length may be and still count as on it
  Vector base_{};        ///< pivot A to pivot B
  bool equal_{false};    ///< opposite links are equal: a parallelogram, or crossed
  Inverse inverse_{};
  T swing_{};                            ///< see swing()
  linkage::detail::LinkPair<T> links_{}; ///< the crank's pin to the joint to pivot B
  linkage::detail::LinkPair<T> arm_{};   ///< pivot A to the crank's pin to the joint
};
} // namespace espp
