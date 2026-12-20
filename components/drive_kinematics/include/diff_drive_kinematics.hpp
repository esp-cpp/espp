#pragma once

#include <algorithm>
#include <cmath>

#include "drive_kinematics_types.hpp"

namespace espp {
/**
 * @brief Kinematics of a differential-drive base: two driven wheels on one
 *        axle, steering by their speed difference.
 *
 * Converts between a body velocity (Twist2d: vx forward, wz counter-clockwise;
 * a differential drive cannot move sideways, so vy is ignored) and the speeds
 * of the two drive MOTORS, at the motors' own shafts (before the gear
 * reduction: gear_ratio times the wheel's speed):
 *
 *   wheel speed (rad/s): left  = (vx - wz * track_width / 2) / wheel_radius
 *                        right = (vx + wz * track_width / 2) / wheel_radius
 *   motor speed (rad/s): wheel speed * gear_ratio, negated for an inverted motor
 *
 * A motor is inverted when its positive direction (counter-clockwise looking at
 * its shaft, the right-hand rule) spins its wheel backward, as on a base whose
 * two motors face each other. Plain math, no allocation and no state: safe on a
 * microcontroller's control loop.
 *
 * See DiffDriveOdometry for the pose from the motors' angles.
 *
 * \section diff_drive_kinematics_ex1 Example
 * \snippet drive_kinematics_example.cpp diff drive example
 */
class DiffDriveKinematics {
public:
  /// @brief The base's geometry and how its motors are mounted.
  struct Config {
    float wheel_radius{0.0f}; ///< m (> 0)
    float track_width{0.0f};  ///< distance between the wheels' contact points, m (> 0)
    float gear_ratio{1.0f};   ///< motor turns per wheel turn (> 0)
    bool invert_left{false};  ///< the left motor's positive direction drives its wheel backward
    bool invert_right{false}; ///< the right motor's positive direction drives its wheel backward
    /// The fastest either motor may turn, rad/s at its shaft; 0 for no limit.
    /// motor_speeds() scales both motors down together to keep under it, so
    /// the base keeps its path's curvature and slows down instead.
    float max_motor_speed{0.0f};
  };

  /// @brief The two motors' speeds, rad/s at the motors' own shafts (before
  ///        the gear reduction: gear_ratio times the wheel's speed; with any
  ///        inversion): what a motor controller is told. For a controller that
  ///        works at its gearbox's output, set gear_ratio to 1.
  struct MotorSpeeds {
    float left{0.0f};  ///< rad/s
    float right{0.0f}; ///< rad/s
    /// Element-wise equality.
    bool operator==(const MotorSpeeds &) const = default;
  };

  /**
   * @brief Kinematics for a base.
   * @param config Its geometry and motor mounting.
   * @note With a radius, track width or gear ratio that is not finite and
   *       positive, is_valid() is false and every conversion gives zero.
   */
  explicit DiffDriveKinematics(const Config &config)
      : config_(config) {}

  /// @brief Whether the geometry is usable: radius, track width and gear ratio finite and > 0.
  bool is_valid() const {
    return finite_positive(config_.wheel_radius) && finite_positive(config_.track_width) &&
           finite_positive(config_.gear_ratio);
  }

  /// @brief The configuration.
  const Config &config() const { return config_; }

  /**
   * @brief The motor speeds for a body velocity (inverse kinematics).
   * @param velocity The body velocity; vy is ignored (but must be finite).
   * @return The motor speeds, scaled down together if one would pass
   *         max_motor_speed; zero if the geometry is invalid or the velocity
   *         is not finite, as OmniDriveKinematics::motor_speeds() does.
   */
  MotorSpeeds motor_speeds(const Twist2d &velocity) const {
    if (!is_valid() || !std::isfinite(velocity.vx) || !std::isfinite(velocity.vy) ||
        !std::isfinite(velocity.wz)) {
      return {};
    }
    const float half = 0.5f * config_.track_width * velocity.wz;
    const float scale = config_.gear_ratio / config_.wheel_radius;
    MotorSpeeds m{(velocity.vx - half) * scale * sign(config_.invert_left),
                  (velocity.vx + half) * scale * sign(config_.invert_right)};
    return desaturate(m, config_.max_motor_speed);
  }

  /**
   * @brief The body velocity for two motor speeds (forward kinematics).
   * @param motors The motor speeds, rad/s at the shafts, as their controllers report them.
   * @return The body velocity (vy is 0); zero if the geometry is invalid or a
   *         speed is not finite, as OmniDriveKinematics::twist() does.
   */
  Twist2d twist(const MotorSpeeds &motors) const {
    if (!is_valid() || !std::isfinite(motors.left) || !std::isfinite(motors.right)) {
      return {};
    }
    const float l = wheel_ground_speed(motors.left, config_.invert_left);
    const float r = wheel_ground_speed(motors.right, config_.invert_right);
    return Twist2d{0.5f * (l + r), 0.0f, (r - l) / config_.track_width};
  }

  /**
   * @brief The body's displacement over a step, from how far each motor turned.
   * @param left_delta The left motor's turn over the step, rad at its shaft.
   * @param right_delta The right motor's turn over the step, rad at its shaft.
   * @return The displacement in the body's frame at the start of the step: vx
   *         the distance along its path (m), wz the turn (rad). Apply it with
   *         PlanarOdometry::move_by(). Zero if the geometry is invalid or a turn
   *         is not finite.
   */
  Twist2d displacement(double left_delta, double right_delta) const {
    if (!is_valid() || !std::isfinite(left_delta) || !std::isfinite(right_delta)) {
      return {};
    }
    // the same map as twist(), on angles instead of speeds, in double: a
    // step's turn is the difference of two large multiturn angles
    const double per_rad = static_cast<double>(config_.wheel_radius) / config_.gear_ratio;
    const double l = left_delta * sign(config_.invert_left) * per_rad;
    const double r = right_delta * sign(config_.invert_right) * per_rad;
    return Twist2d{static_cast<float>(0.5 * (l + r)), 0.0f,
                   static_cast<float>((r - l) / config_.track_width)};
  }

  /**
   * @brief Scale two motor speeds down together so neither passes a limit.
   * @param motors The speeds.
   * @param max_speed The limit, rad/s; 0 (or less, or not finite) for none.
   * @return The speeds, both scaled by the same factor if one was over the
   *         limit: their ratio, and so the path's curvature, is kept. Zero if
   *         either speed is not finite (NaN or inf), with or without a limit:
   *         a command that is not a number stops the motors.
   */
  static MotorSpeeds desaturate(const MotorSpeeds &motors, float max_speed) {
    if (!std::isfinite(motors.left) || !std::isfinite(motors.right)) {
      return {};
    }
    if (!finite_positive(max_speed)) {
      return motors;
    }
    const float peak = std::max(std::abs(motors.left), std::abs(motors.right));
    if (peak <= max_speed) {
      return motors;
    }
    const float s = max_speed / peak;
    // (clamped too: the scaled peak can round to a hair over the limit)
    return {std::clamp(motors.left * s, -max_speed, max_speed),
            std::clamp(motors.right * s, -max_speed, max_speed)};
  }

protected:
  static bool finite_positive(float v) { return std::isfinite(v) && v > 0.0f; }
  static float sign(bool invert) { return invert ? -1.0f : 1.0f; }
  float wheel_ground_speed(float motor_speed, bool invert) const {
    return motor_speed * sign(invert) * config_.wheel_radius / config_.gear_ratio;
  }

  Config config_;
};
} // namespace espp
