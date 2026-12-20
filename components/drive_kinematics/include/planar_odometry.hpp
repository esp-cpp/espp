#pragma once

#include <cmath>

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
  /**
   * @brief Odometry starting at a pose.
   * @param start The starting pose; the origin by default. Its yaw is wrapped
   *        to [-pi, pi]; a pose that is not finite starts at the origin.
   */
  explicit PlanarOdometry(const Pose2d &start = {})
      : pose_(wrapped(start)) {}

  /// @brief The pose now.
  const Pose2d &pose() const { return pose_; }

  /// @brief Start again from a pose (its yaw wrapped to [-pi, pi]; a pose that
  ///        is not finite starts at the origin).
  void reset(const Pose2d &pose = {}) { pose_ = wrapped(pose); }

  /**
   * @brief Move by a displacement in the body's frame.
   * @param d The displacement over the step: vx and vy in m, wz in rad, in the
   *          body's frame at the start of the step.
   * @return The new pose; unchanged if the displacement is not finite.
   */
  const Pose2d &integrate(const Twist2d &d) {
    if (!(std::isfinite(d.vx) && std::isfinite(d.vy) && std::isfinite(d.wz))) {
      return pose_;
    }
    const double th = d.wz;
    double dx, dy;
    if (std::abs(th) < 1e-9) {
      dx = d.vx;
      dy = d.vy;
    } else {
      // the SE(2) exponential: the chord of the arc
      const double s = std::sin(th) / th;
      const double c = (1.0 - std::cos(th)) / th;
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
   * @param twist The body velocity (m/s, m/s, rad/s), constant over the step.
   * @param dt The step, s.
   * @return The new pose; unchanged if the twist or step is not finite.
   */
  const Pose2d &integrate(const Twist2d &twist, double dt) {
    return integrate(Twist2d{static_cast<float>(twist.vx * dt), static_cast<float>(twist.vy * dt),
                             static_cast<float>(twist.wz * dt)});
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
    /// finite) for no limit.
    double max_step_angle{0.0};
  };

  /**
   * @brief Odometry for a base, at the origin, with no limit on a step.
   * @param kinematics The base's geometry and motor mounting.
   */
  explicit DiffDriveOdometry(const DiffDriveKinematics::Config &kinematics)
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
        odometry_.integrate(kinematics_.displacement(dl, dr));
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
  void reset(const Pose2d &pose = {}) { odometry_.reset(pose); }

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
