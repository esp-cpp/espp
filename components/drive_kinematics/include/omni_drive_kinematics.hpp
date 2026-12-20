#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <numeric>

#include "drive_kinematics_types.hpp"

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
    for (size_t i = 0; i < N; i++) {
      const Wheel &w = config_.wheels[i];
      if (!(std::isfinite(w.radius) && w.radius > 0.0f && std::isfinite(w.gear_ratio) &&
            w.gear_ratio > 0.0f && std::isfinite(w.x) && std::isfinite(w.y) &&
            std::isfinite(w.roll_direction))) {
        valid_ = false;
      }
      // the wheel's ground speed per unit (vx, vy, wz): its row of the Jacobian
      // (in double: std::cos of a float is a float)
      const double th = w.roll_direction, x = w.x, y = w.y;
      const double c = std::cos(th), s = std::sin(th);
      rows_[i] = {c, s, x * s - y * c};
    }
    full_rank_ = valid_ && solve_normal({0.0, 0.0, 0.0}, nullptr);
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
      const Wheel &w = config_.wheels[i];
      const double ground =
          rows_[i][0] * velocity.vx + rows_[i][1] * velocity.vy + rows_[i][2] * velocity.wz;
      m[i] = static_cast<float>(ground / w.radius * w.gear_ratio * sign(w.invert));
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
    std::array<double, N> m{};
    std::copy(motors.begin(), motors.end(), m.begin());
    return fit(m);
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
    return fit(deltas).twist;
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

  /// The least-squares fit of motor turns (or speeds) in double; zero if the
  /// configuration is not full rank or a value is not finite.
  Estimate fit(const std::array<double, N> &motors) const {
    Estimate e;
    if (!full_rank_) {
      return e;
    }
    std::array<double, N> ground{};
    for (size_t i = 0; i < N; i++) {
      const Wheel &w = config_.wheels[i];
      ground[i] = motors[i] * sign(w.invert) * w.radius / w.gear_ratio;
      if (!std::isfinite(ground[i])) {
        return e;
      }
    }
    std::array<double, 3> atb{0.0, 0.0, 0.0};
    for (size_t i = 0; i < N; i++) {
      for (size_t j = 0; j < 3; j++) {
        atb[j] += rows_[i][j] * ground[i];
      }
    }
    std::array<double, 3> t{};
    solve_normal(atb, &t);
    e.twist = Twist2d{static_cast<float>(t[0]), static_cast<float>(t[1]), static_cast<float>(t[2])};
    double sum = 0.0;
    for (size_t i = 0; i < N; i++) {
      const double predicted = rows_[i][0] * t[0] + rows_[i][1] * t[1] + rows_[i][2] * t[2];
      sum += (ground[i] - predicted) * (ground[i] - predicted);
    }
    e.residual = static_cast<float>(std::sqrt(sum / static_cast<double>(N)));
    return e;
  }

  /// Solve (A^T A) t = atb by elimination with symmetric (diagonal) pivoting:
  /// each pivot is the largest remaining diagonal entry, so a direction the
  /// wheels cannot see shows as a pivot near zero (partial pivoting on an
  /// off-diagonal entry could hide it, as with float angles of pi, whose sines
  /// are not quite 0).
  /// @return false if A^T A is (numerically) singular: the base is not full rank.
  bool solve_normal(const std::array<double, 3> &atb, std::array<double, 3> *out) const {
    double m[3][3] = {};
    double b[3] = {atb[0], atb[1], atb[2]};
    for (size_t r = 0; r < 3; r++) {
      for (size_t c = 0; c < 3; c++) {
        for (size_t i = 0; i < N; i++) {
          m[r][c] += rows_[i][r] * rows_[i][c];
        }
      }
    }
    const double scale = std::max({m[0][0], m[1][1], m[2][2]});
    if (!(scale > 0.0)) {
      return false;
    }
    size_t perm[3] = {0, 1, 2};
    for (size_t k = 0; k < 3; k++) {
      size_t p = k;
      for (size_t r = k + 1; r < 3; r++) {
        if (m[r][r] > m[p][p]) {
          p = r;
        }
      }
      // (relative to the largest diagonal: a singular value ratio of 1e-6)
      if (!(m[p][p] > 1e-12 * scale)) {
        return false;
      }
      if (p != k) {
        // swap row and column p and k, which keeps the matrix symmetric
        for (size_t c = 0; c < 3; c++) {
          std::swap(m[k][c], m[p][c]);
        }
        for (size_t r = 0; r < 3; r++) {
          std::swap(m[r][k], m[r][p]);
        }
        std::swap(b[k], b[p]);
        std::swap(perm[k], perm[p]);
      }
      for (size_t r = k + 1; r < 3; r++) {
        const double f = m[r][k] / m[k][k];
        for (size_t c = k; c < 3; c++) {
          m[r][c] -= f * m[k][c];
        }
        b[r] -= f * b[k];
      }
    }
    if (out) {
      double x[3] = {};
      for (size_t k = 3; k-- > 0;) {
        double v = b[k];
        for (size_t c = k + 1; c < 3; c++) {
          v -= m[k][c] * x[c];
        }
        x[k] = v / m[k][k];
      }
      for (size_t k = 0; k < 3; k++) {
        (*out)[perm[k]] = x[k];
      }
    }
    return true;
  }

  Config config_;
  std::array<std::array<double, 3>, N> rows_{};
  bool valid_{false};
  bool full_rank_{false};
};
} // namespace espp
