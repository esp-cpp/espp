#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <numeric>

#include "drive_kinematics_types.hpp"
#include "matrix.hpp"

namespace espp {
/**
 * @brief Kinematics of a holonomic base on N omni (or mecanum-like) wheels,
 *        each of which pushes along one direction and rolls freely across it.
 *
 * Wheel i touches the ground at (x_i, y_i) in the body frame (REP-103: x
 * forward, y left) and drives its contact point along the unit direction
 * d_i = (cos(theta_i), sin(theta_i)), theta_i counter-clockwise from forward.
 * Its ground speed is the body velocity at its contact point, projected onto
 * that direction:
 *
 *   v_i = d_i . (v + wz x r_i) = cos(theta_i) (vx - wz y_i) + sin(theta_i) (vy + wz x_i)
 *
 * and its motor's speed is v_i / radius_i * gear_ratio_i, negated for an
 * inverted motor. Each wheel is a projection, so the inverse needs no matrix
 * inverse and works for any number of wheels. The forward kinematics (motor
 * speeds to body velocity) is the least-squares fit over all the wheels: with
 * more than three wheels it averages out wheels that disagree (slip), and its
 * residual says how much they do.
 *
 * The layout must make (vx, vy, wz) all reachable (is_full_rank()): at least
 * three wheels whose lines of action are not all parallel (the same way or
 * opposite ways) and do not all meet at one point.
 *
 * For a mecanum wheel, theta_i is the direction its rollers let it push: the
 * wheel's heading plus or minus the roller angle (45 degrees, usually), and its
 * effective radius is the wheel radius multiplied by cos(roller angle). (The
 * rollers let it slip across theta_i, so only its speed along theta_i is set:
 * a wheel turning at omega pushes its contact point along theta_i at
 * omega r cos(roller angle).) With 45 degree rollers that gives the usual
 * mecanum inverse: for the front-left wheel of an X layout at (lx, ly),
 * pushing along -45 degrees, omega = (vx - vy - (lx + ly) wz) / r.
 *
 * No allocation and no state beyond the configuration: safe on a
 * microcontroller's control loop.
 *
 * \section omni_drive_kinematics_ex1 Example
 * \snippet drive_kinematics_example.cpp omni drive example
 *
 * @tparam N The number of wheels (3 or more for a full-rank base).
 */
template <size_t N> class OmniDriveKinematics {
  static_assert(N >= 1, "a base needs a wheel");

public:
  /// @brief One wheel: where it touches the ground and which way it pushes.
  struct Wheel {
    float x{0.0f};              ///< contact point, m forward of the body origin
    float y{0.0f};              ///< contact point, m left of the body origin
    float roll_direction{0.0f}; ///< rad: the direction it drives its contact point, CCW from +x
    float radius{0.0f};         ///< m (> 0)
    float gear_ratio{1.0f};     ///< motor turns per wheel turn (> 0)
    bool invert{false};         ///< the motor's positive direction drives the wheel backward
  };

  /// @brief The base's wheels, and an optional motor speed limit.
  struct Config {
    std::array<Wheel, N> wheels{}; ///< the wheels, in the order motor speeds are given
    /// The fastest any motor may turn, rad/s at its shaft; 0 for no limit.
    /// motor_speeds() scales every motor down together to keep under it, so
    /// the base keeps its direction and slows down instead.
    float max_motor_speed{0.0f};
  };

  /// @brief Each motor's speed, rad/s at the motor's own shaft (before the gear
  ///        reduction: gear_ratio times the wheel's speed), in Config::wheels' order.
  using MotorSpeeds = std::array<float, N>;

  /// @brief What forward kinematics found.
  struct Estimate {
    Twist2d twist{};      ///< the body velocity that best explains the motor speeds
    float residual{0.0f}; ///< RMS of what it does not explain, m/s at the wheels (slip)
  };

  /**
   * @brief Kinematics for a base.
   * @param config Its wheels.
   */
  explicit OmniDriveKinematics(const Config &config)
      : config_(config) {
    valid_ = true;
    // the wheel's ground speed per unit (vx, vy, wz): its row of the Jacobian A
    std::array<std::array<double, 3>, N> rows{};
    // the wheel's ground distance per radian of its motor
    std::array<double, N> ground_per_motor{};
    for (size_t i = 0; i < N; i++) {
      const Wheel &w = config_.wheels[i];
      if (!(std::isfinite(w.radius) && w.radius > 0.0f && std::isfinite(w.gear_ratio) &&
            w.gear_ratio > 0.0f && std::isfinite(w.x) && std::isfinite(w.y) &&
            std::isfinite(w.roll_direction))) {
        valid_ = false;
      }
      // (in double: std::cos of a float is a float)
      const double th = w.roll_direction, x = w.x, y = w.y;
      const double c = std::cos(th), s = std::sin(th);
      rows[i] = {c, s, x * s - y * c};
      const double radius = w.radius, gear = w.gear_ratio;
      ground_per_motor[i] = sign(w.invert) * radius / gear;
      ground_per_motor_[i] = static_cast<float>(ground_per_motor[i]);
      for (size_t j = 0; j < 3; j++) {
        motor_per_twist_[i][j] = static_cast<float>(rows[i][j] * sign(w.invert) * gear / radius);
      }
    }
    if (!valid_) {
      return;
    }
    // the least-squares fit, (A^T A) t = A^T ground, solved once for each
    // motor: the columns of the pseudo-inverse, times the motor's scale
    Matrix3f64 normal;
    for (size_t r = 0; r < 3; r++) {
      for (size_t c = 0; c < 3; c++) {
        for (size_t i = 0; i < N; i++) {
          normal(r, c) += rows[i][r] * rows[i][c];
        }
      }
    }
    for (size_t i = 0; i < N; i++) {
      ColumnVector<double, 3> row;
      for (size_t j = 0; j < 3; j++) {
        row(j, 0) = rows[i][j];
      }
      // with symmetric pivoting, which sees rank loss: see Matrix::solve_symmetric
      const auto column = normal.solve_symmetric(row);
      if (!column) {
        return;
      }
      for (size_t j = 0; j < 3; j++) {
        twist_per_motor_[j][i] = (*column)(j, 0) * ground_per_motor[i];
        twist_per_motor_f_[j][i] = static_cast<float>(twist_per_motor_[j][i]);
      }
    }
    full_rank_ = true;
  }

  /// @brief Whether every wheel's radius, gear ratio and placement is usable.
  bool is_valid() const { return valid_; }

  /// @brief Whether the wheels can produce (and so measure) any body velocity.
  bool is_full_rank() const { return full_rank_; }

  /// @brief The configuration.
  const Config &config() const { return config_; }

  /**
   * @brief The motor speeds for a body velocity (inverse kinematics).
   * @param velocity The body velocity.
   * @return Each motor's speed, scaled down together if one would pass
   *         max_motor_speed; zero if the configuration is invalid or the
   *         velocity is not finite.
   */
  MotorSpeeds motor_speeds(const Twist2d &velocity) const {
    MotorSpeeds m{};
    if (!valid_) {
      return m;
    }
    for (size_t i = 0; i < N; i++) {
      const auto &k = motor_per_twist_[i];
      m[i] = k[0] * velocity.vx + k[1] * velocity.vy + k[2] * velocity.wz;
    }
    return desaturate(m, config_.max_motor_speed);
  }

  /**
   * @brief The body velocity that best explains the motor speeds (forward
   *        kinematics, least squares).
   * @param motors Each motor's speed, rad/s at its shaft.
   * @return The body velocity and the residual; zero if the configuration is
   *         invalid or not full rank, or a speed is not finite.
   */
  Estimate estimate(const MotorSpeeds &motors) const {
    Estimate e;
    if (!full_rank_) {
      return e;
    }
    const std::array<float, 3> t = fit(twist_per_motor_f_, motors);
    if (!finite(t)) {
      return e;
    }
    e.twist = Twist2d{t[0], t[1], t[2]};
    float sum = 0.0f;
    for (size_t i = 0; i < N; i++) {
      const auto &k = motor_per_twist_[i];
      const float slip =
          (motors[i] - (k[0] * t[0] + k[1] * t[1] + k[2] * t[2])) * ground_per_motor_[i];
      sum += slip * slip;
    }
    e.residual = std::sqrt(sum / static_cast<float>(N));
    return e;
  }

  /// @brief The body velocity for the motor speeds (estimate() without the residual).
  Twist2d twist(const MotorSpeeds &motors) const { return estimate(motors).twist; }

  /**
   * @brief The body's displacement over a step, from how far each motor turned.
   * @param deltas Each motor's turn over the step, rad at its shaft.
   * @return The displacement in the body's frame at the start of the step (m,
   *         m, rad); apply it with PlanarOdometry::move_by(). Zero if the
   *         configuration is invalid or not full rank, or a delta is not finite.
   */
  Twist2d displacement(const std::array<double, N> &deltas) const {
    // in double until the end, as DiffDriveKinematics::displacement(): a step's
    // turn is the difference of two large multiturn angles
    if (!full_rank_) {
      return {};
    }
    const std::array<double, 3> t = fit(twist_per_motor_, deltas);
    if (!finite(t)) {
      return {};
    }
    return Twist2d{static_cast<float>(t[0]), static_cast<float>(t[1]), static_cast<float>(t[2])};
  }

  /**
   * @brief Scale motor speeds down together so none passes a limit.
   * @param motors The speeds.
   * @param max_speed The limit, rad/s; 0 (or less, or not finite) for none.
   * @return The speeds, all scaled by one factor if any was over the limit.
   *         Zero if any speed is not finite (NaN or inf), with or without a
   *         limit: a command that is not a number stops the motors.
   */
  static MotorSpeeds desaturate(const MotorSpeeds &motors, float max_speed) {
    if (!std::all_of(motors.begin(), motors.end(), [](float m) { return std::isfinite(m); })) {
      return MotorSpeeds{};
    }
    if (!(std::isfinite(max_speed) && max_speed > 0.0f)) {
      return motors;
    }
    const float peak = std::accumulate(motors.begin(), motors.end(), 0.0f, [](float acc, float m) {
      return std::max(acc, std::abs(m));
    });
    if (peak <= max_speed) {
      return motors;
    }
    MotorSpeeds out{};
    const float s = max_speed / peak;
    // (clamped too: the scaled peak can round to a hair over the limit)
    std::transform(motors.begin(), motors.end(), out.begin(),
                   [s, max_speed](float m) { return std::clamp(m * s, -max_speed, max_speed); });
    return out;
  }

protected:
  static double sign(bool invert) { return invert ? -1.0 : 1.0; }

  /// The body motion the motors' speeds (or turns) fit best: the pseudo-inverse
  /// times them. Not finite if one of them is not.
  template <typename T>
  static std::array<T, 3> fit(const std::array<std::array<T, N>, 3> &twist_per_motor,
                              const std::array<T, N> &motors) {
    std::array<T, 3> t{};
    for (size_t j = 0; j < 3; j++) {
      for (size_t i = 0; i < N; i++) {
        t[j] += twist_per_motor[j][i] * motors[i];
      }
    }
    return t;
  }

  template <typename T> static bool finite(const std::array<T, 3> &t) {
    return std::isfinite(t[0]) && std::isfinite(t[1]) && std::isfinite(t[2]);
  }

  Config config_;
  // Both directions as matrices, worked out once in double. Speeds then take
  // only float multiplies (a microcontroller's FPU is single precision, so
  // double arithmetic runs in software there); displacement() alone uses double.
  std::array<std::array<float, 3>, N> motor_per_twist_{};   ///< motor speed per (vx, vy, wz)
  std::array<float, N> ground_per_motor_{};                 ///< ground speed per motor speed
  std::array<std::array<float, N>, 3> twist_per_motor_f_{}; ///< the least-squares fit
  std::array<std::array<double, N>, 3> twist_per_motor_{};  ///< the same, in double
  bool valid_{false};
  bool full_rank_{false};
};
} // namespace espp
