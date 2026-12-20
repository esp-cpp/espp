#pragma once

#include <cmath>
#include <concepts>

#include "diff_drive_kinematics.hpp"
#include "drive_kinematics_types.hpp"

namespace espp {
/**
 * @brief A planar pose integrated from body-frame motion: odometry.
 *
 * Each step is a body displacement (Twist2d in m, m, rad), or a body velocity
 * over a time step. A step is integrated exactly for a constant twist over it
 * (the SE(2) exponential: a straight line, or an arc of constant curvature),
 * not by the first-order "move, then turn" rule, so the pose does not depend
 * on the step size while the base drives a steady arc.
 *
 * The pose starts where it is constructed (REP-105's odom frame: wherever the
 * base was then) and drifts with wheel slip, as any odometry does.
 *
 * \section planar_odometry_ex1 Example
 * \snippet drive_kinematics_example.cpp odometry example
 */
class PlanarOdometry {
public:
  /// @brief Odometry starting at the origin.
  PlanarOdometry() = default;

  /**
   * @brief Odometry starting at a pose.
   * @param start The starting pose. Its yaw is wrapped to [-pi, pi]; a pose
   *        that is not finite starts at the origin.
   */
  explicit PlanarOdometry(const Pose2d &start)
      : pose_(wrapped(start)) {}

  /// @brief The pose now.
  const Pose2d &pose() const { return pose_; }

  /// @brief Start again from a pose (its yaw wrapped to [-pi, pi]; a pose that
  ///        is not finite starts at the origin).
  void reset(const Pose2d &start = {}) { pose_ = wrapped(start); }

  /**
   * @brief Move by a displacement in the body's frame (what
   *        DiffDriveKinematics::displacement() and
   *        OmniDriveKinematics::displacement() give for a step's motor turns).
   * @param d The displacement over the step: vx and vy in m, wz in rad, in the
   *          body's frame at the start of the step.
   * @return The new pose; unchanged if the displacement is not finite.
   * @see integrate() for a velocity over a time step.
   */
  const Pose2d &move_by(const Twist2d &d) {
    if (!(std::isfinite(d.vx) && std::isfinite(d.vy) && std::isfinite(d.wz))) {
      return pose_;
    }
    const double th = d.wz;
    double dx, dy;
    if (std::abs(th) < 1e-9) {
      dx = d.vx;
      dy = d.vy;
    } else {
      // the SE(2) exponential: the chord of the arc. (1 - cos th) / th as
      // 2 sin^2(th / 2) / th, which keeps its precision for small turns
      const double s = std::sin(th) / th;
      const double h = std::sin(0.5 * th);
      const double c = 2.0 * h * h / th;
      dx = s * d.vx - c * d.vy;
      dy = c * d.vx + s * d.vy;
    }
    const double cy = std::cos(pose_.yaw), sy = std::sin(pose_.yaw);
    pose_.x += cy * dx - sy * dy;
    pose_.y += sy * dx + cy * dy;
    pose_.yaw = wrap_angle(pose_.yaw + th);
    return pose_;
  }

  /**
   * @brief Move at a body velocity for a time step.
   * @param velocity The body velocity (m/s, m/s, rad/s), constant over the step.
   * @param dt The step, s.
   * @return The new pose; unchanged if the velocity or step is not finite.
   */
  const Pose2d &integrate(const Twist2d &velocity, double dt) {
    return move_by(Twist2d{static_cast<float>(velocity.vx * dt),
                           static_cast<float>(velocity.vy * dt),
                           static_cast<float>(velocity.wz * dt)});
  }

protected:
  static Pose2d wrapped(Pose2d pose) {
    if (!(std::isfinite(pose.x) && std::isfinite(pose.y) && std::isfinite(pose.yaw))) {
      return {};
    }
    pose.yaw = wrap_angle(pose.yaw);
    return pose;
  }

  Pose2d pose_;
};

/**
 * @brief Odometry for a differential-drive base, from its two motors' angles.
 *
 * Feed it each motor's multiturn shaft angle as its controller reports it; it
 * integrates the turn since the last update through DiffDriveKinematics into
 * a PlanarOdometry.
 *
 * \section diff_drive_odometry_ex1 Example
 * \snippet drive_kinematics_example.cpp odometry example
 */
class DiffDriveOdometry {
public:
  /// @brief The base and how the odometry treats its motors' angles.
  struct Config {
    DiffDriveKinematics::Config kinematics; ///< The base's geometry and motor mounting.
    /// The most either motor may turn between two updates, rad at its shaft;
    /// a bigger jump (a multiturn count that wrapped, a controller that
    /// restarted) is taken as a resync, not as motion. 0 (or less, or not
    /// finite) for no limit, when one wrapped count moves the pose by as far
    /// as the count's range. Set it a few times above the most a motor turns
    /// between two updates (its top speed times the longest gap between
    /// updates; a skipped sample, one that is not finite, makes a gap twice
    /// as long), so no real step is dropped.
    double max_step_angle{0.0};
  };

  /**
   * @brief Odometry for a base, at the origin, with no limit on a step.
   * @param kinematics The base's geometry and motor mounting.
   * @note A template only so that a braced list, DiffDriveOdometry({...}),
   *       is not ambiguous: it is the Config constructor's.
   */
  template <typename KinematicsConfig>
    requires std::same_as<KinematicsConfig, DiffDriveKinematics::Config>
  explicit DiffDriveOdometry(const KinematicsConfig &kinematics)
      : DiffDriveOdometry(Config{.kinematics = kinematics}) {}

  /**
   * @brief Odometry for a base, at the origin.
   * @param config The base, and the most a motor may turn in one step.
   */
  explicit DiffDriveOdometry(const Config &config)
      : kinematics_(config.kinematics)
      , max_step_angle_(config.max_step_angle) {}

  /**
   * @brief Advance to new motor angles.
   * @param left The left motor's shaft angle, multiturn, rad.
   * @param right The right motor's shaft angle, multiturn, rad.
   * @return The pose.
   * @note The first update after construction or resync() only records the
   *       angles; the pose moves from the next one on. An update whose angles
   *       are not finite is ignored (the pose and the recorded angles stay as
   *       they were), and one that jumps further than max_step_angle only
   *       records the new angles.
   */
  const Pose2d &update(double left, double right) {
    if (!(std::isfinite(left) && std::isfinite(right))) {
      return odometry_.pose();
    }
    if (synced_) {
      const double dl = left - last_left_, dr = right - last_right_;
      const bool limited = std::isfinite(max_step_angle_) && max_step_angle_ > 0.0;
      if (!limited || (std::abs(dl) <= max_step_angle_ && std::abs(dr) <= max_step_angle_)) {
        odometry_.move_by(kinematics_.displacement(dl, dr));
      }
    }
    synced_ = true;
    last_left_ = left;
    last_right_ = right;
    return odometry_.pose();
  }

  /// @brief Forget the recorded angles, keeping the pose: call when a motor's
  /// angle restarts (its controller rebooted), so the jump is not taken for motion.
  void resync() { synced_ = false; }

  /// @brief The body velocity for two motor speeds (DiffDriveKinematics::twist()).
  Twist2d velocity(const DiffDriveKinematics::MotorSpeeds &motors) const {
    return kinematics_.twist(motors);
  }

  /// @brief The pose.
  const Pose2d &pose() const { return odometry_.pose(); }

  /// @brief Start again from a pose (the recorded angles are kept).
  void reset(const Pose2d &start = {}) { odometry_.reset(start); }

  /// @brief The kinematics.
  const DiffDriveKinematics &kinematics() const { return kinematics_; }

protected:
  DiffDriveKinematics kinematics_;
  double max_step_angle_{0.0};
  PlanarOdometry odometry_;
  bool synced_{false};
  double last_left_{0.0};
  double last_right_{0.0};
};
} // namespace espp
