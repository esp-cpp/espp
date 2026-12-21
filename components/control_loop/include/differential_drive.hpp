#pragma once

#include <algorithm>
#include <cmath>
#include <mutex>

#include "base_component.hpp"
#include "control_loop.hpp"
#include "diff_drive_kinematics.hpp"
#include "planar_odometry.hpp"
#include "trajectory_planner.hpp"

namespace espp {
/**
 * @brief A differential-drive base: a joystick-style target through an
 *        espp::TrajectoryPlanner, then a speed loop per wheel (two
 *        espp::ControlLoop, each with its own simulated motor or the real
 *        one), then the wheel speeds back to the chassis' linear / angular
 *        velocity and its pose.
 *
 *   target (linear, angular in [-1, 1])
 *     -> TrajectoryPlanner (velocity, acceleration and jerk limits): v, w
 *     -> wheel speeds (DiffDriveKinematics::motor_speeds()):
 *        left = (v - w track / 2) / r, right = (v + w track / 2) / r
 *     -> two wheel loops (PID / ADRC on a DC motor model, or real wheels)
 *     -> measured wheel speeds -> v, w (DiffDriveKinematics::twist())
 *     -> pose (PlanarOdometry: each step integrated exactly as an arc)
 *
 * The wheel loops work at the wheels (rad/s of the wheel, not of a motor
 * before its gearbox), so the kinematics have a gear ratio of 1 and no
 * inverted motor: a real wheel's measure / actuate callbacks convert.
 *
 * Call step() once per period: the wheel loops run every period, the planner
 * every planning period (a whole number of periods). Like ControlLoop it has
 * its own clock, so a simulated run is deterministic and can run faster than
 * real time. espp::DriveService serves it to the Drive Lab web app.
 *
 * \section differential_drive_ex1 DifferentialDrive Example
 * \snippet drive_example.cpp differential drive example
 */
class DifferentialDrive : public BaseComponent {
public:
  /// The base's geometry.
  struct Geometry {
    float wheel_radius{0.05f}; ///< m (> 0)
    float track_width{0.3f};   ///< distance between the wheels' contact points, m (> 0)
    /// Both finite and > 0.
    bool is_valid() const {
      return std::isfinite(wheel_radius) && wheel_radius > 0.0f && std::isfinite(track_width) &&
             track_width > 0.0f;
    }
    bool operator==(const Geometry &) const = default;
    /// The kinematics of a base with this geometry, at its wheels (gear
    /// ratio 1, no inverted motor, no speed limit).
    DiffDriveKinematics::Config kinematics() const {
      return {.wheel_radius = wheel_radius, .track_width = track_width};
    }
  };

  /// Every signal of the base at the end of one step.
  struct Sample {
    double time{0.0};           ///< s
    float target_linear{0.0f};  ///< the planner's target speed (m/s; the stick times the limit)
    float target_angular{0.0f}; ///< the planner's target turn rate (rad/s)
    float planned_linear{0.0f}; ///< the planner's output (m/s)
    float planned_angular{0.0f};
    float linear{0.0f};          ///< from the measured wheel speeds (m/s)
    float angular{0.0f};         ///< (rad/s)
    ControlLoop::Sample left{};  ///< the left wheel loop (rad/s)
    ControlLoop::Sample right{}; ///< the right wheel loop (rad/s)
    float x{0.0f};               ///< pose, m
    float y{0.0f};               ///< m
    float heading{0.0f};         ///< rad, wrapped to (-pi, pi]
  };

  /// Configuration of a DifferentialDrive.
  struct Config {
    float period{0.001f}; ///< wheel loop period (s, > 0)
    /// The planner (velocity limits, driving / stopping profiles, the
    /// planning period); it always runs in manual mode here (auto_start and
    /// output_callback are ignored).
    TrajectoryPlanner::Config planner{
        .max_linear_velocity = 1.0f,
        .max_angular_velocity = 3.0f,
        .driving_profile = {.max_linear_acceleration = 1.0f, .max_angular_acceleration = 4.0f},
        .stopping_profile = {.max_linear_acceleration = 2.0f, .max_angular_acceleration = 8.0f},
        .max_centripetal_acceleration = 0.0f,
        .planning_period = std::chrono::milliseconds(20)};
    /// Each wheel's loop: controller and simulated motor (rad/s). Its period,
    /// reference and callbacks are set by the drive.
    ControlLoop::Config wheel{
        .controller = {.type = ControlLoop::ControllerType::Pid,
                       .pid = {.kp = 2.0f,
                               .ki = 20.0f,
                               .kd = 0.0f,
                               .integrator_min = -12.0f,
                               .integrator_max = 12.0f,
                               .output_min = -12.0f,
                               .output_max = 12.0f}},
        .plant = {.model = Plant::Model::dc_motor(0.002f, 0.001f, 0.05f, 1.0f, 0.001f),
                  .effects = {.input_min = -12.0f, .input_max = 12.0f}},
        .input = {"voltage", "V"},
        .output = {"wheel speed", "rad/s"}};
    Geometry geometry{};                     ///< wheel radius and track width
    ControlLoop::measure_fn left_measure{};  ///< real left wheel: speed (rad/s) (with left_actuate)
    ControlLoop::actuate_fn left_actuate{};  ///< real left wheel: apply the output
    ControlLoop::measure_fn right_measure{}; ///< real right wheel: speed (rad/s)
    ControlLoop::actuate_fn right_actuate{}; ///< real right wheel: apply the output
    espp::Logger::Verbosity log_level{espp::Logger::Verbosity::WARN}; ///< log verbosity
  };

  /// Create the base at rest at the origin, heading along +x.
  explicit DifferentialDrive(const Config &config)
      : BaseComponent("DifferentialDrive", config.log_level)
      , period_(std::isfinite(config.period) && config.period > 0.0f ? config.period : 0.001f)
      , geometry_(config.geometry.is_valid() ? config.geometry : Geometry{})
      , kinematics_(geometry_.kinematics())
      , planner_(manual(config.planner))
      , left_(wheel(config, config.left_measure, config.left_actuate))
      , right_(wheel(config, config.right_measure, config.right_actuate)) {
    update_planning_steps(config.planner);
  }

  /// Whether the wheels are simulated.
  bool simulated() const { return left_.simulated() && right_.simulated(); }

  /// The wheel loop period (s).
  float period() const { return period_; }

  /**
   * @brief Advance the base by one period.
   * @return Every signal at the end of the step (the previous sample while
   *         stopped).
   */
  Sample step() {
    std::lock_guard<std::recursive_mutex> lk(mutex_);
    if (!running_)
      return sample_;
    if (steps_ % planning_steps_ == 0) {
      planner_.update(static_cast<float>(planning_steps_) * period_);
      const auto cmd = planner_.output();
      const auto wheels =
          kinematics_.motor_speeds(Twist2d{cmd.linear_velocity, 0.0f, cmd.angular_velocity});
      set_wheel_speed(left_, wheels.left);
      set_wheel_speed(right_, wheels.right);
    }
    steps_++;
    const auto l = left_.step();
    const auto r = right_.step();
    // zero (and the pose unchanged) if a real wheel reports a speed that is not finite
    const Twist2d body = kinematics_.twist({.left = l.measurement, .right = r.measurement});
    const Pose2d &pose = odometry_.integrate(body, period_);
    time_ += time_step_;
    const auto cmd = planner_.output();
    const auto [tl, ta] = planner_.get_target();
    const auto &pc = planner_.get_config();
    const float v_limit = tl < 0.0f && pc.max_reverse_linear_velocity > 0.0f
                              ? pc.max_reverse_linear_velocity
                              : pc.max_linear_velocity;
    sample_ = {.time = time_,
               .target_linear = tl * v_limit,
               .target_angular = ta * pc.max_angular_velocity,
               .planned_linear = cmd.linear_velocity,
               .planned_angular = cmd.angular_velocity,
               .linear = body.vx,
               .angular = body.wz,
               .left = l,
               .right = r,
               .x = static_cast<float>(pose.x),
               .y = static_cast<float>(pose.y),
               .heading = static_cast<float>(pose.yaw)};
    return sample_;
  }

  /// The sample the last step() returned.
  Sample last_sample() const {
    std::lock_guard<std::recursive_mutex> lk(mutex_);
    return sample_;
  }

  /// Time since the last reset (s).
  double time() const {
    std::lock_guard<std::recursive_mutex> lk(mutex_);
    return time_;
  }

  /// Set the target: linear and angular in [-1, 1] (a joystick), clamped.
  /// Non-finite values are ignored (false).
  bool set_target(float linear, float angular) {
    if (!std::isfinite(linear) || !std::isfinite(angular))
      return false;
    std::lock_guard<std::recursive_mutex> lk(mutex_);
    planner_.set_target(std::clamp(linear, -1.0f, 1.0f), std::clamp(angular, -1.0f, 1.0f));
    return true;
  }

  /// The target, normalized as set_target() takes it.
  std::pair<float, float> target() const {
    std::lock_guard<std::recursive_mutex> lk(mutex_);
    return planner_.get_target();
  }

  /// Change the planner's limits (the planning period must be at least one
  /// wheel period); false (and no change) when the planner refuses them.
  bool set_planner(const TrajectoryPlanner::Config &config) {
    std::lock_guard<std::recursive_mutex> lk(mutex_);
    if (!(config.planning_period.count() >= period_) || !planner_.set_config(manual(config), false))
      return false;
    update_planning_steps(config);
    return true;
  }

  /// The planner's configuration.
  TrajectoryPlanner::Config planner() const {
    std::lock_guard<std::recursive_mutex> lk(mutex_);
    return planner_.get_config();
  }

  /// Both wheels' controller; false (and no change) when invalid.
  bool set_wheel_controller(const ControlLoop::ControllerConfig &config) {
    std::lock_guard<std::recursive_mutex> lk(mutex_);
    if (!config.is_valid())
      return false;
    left_.set_controller(config);
    right_.set_controller(config);
    return true;
  }

  /// The wheels' controller configuration.
  ControlLoop::ControllerConfig wheel_controller() const {
    std::lock_guard<std::recursive_mutex> lk(mutex_);
    return left_.controller();
  }

  /// Both wheels' simulated motor (they restart at rest); false for real
  /// wheels or an invalid plant.
  bool set_wheel_plant(const Plant::Config &config) {
    std::lock_guard<std::recursive_mutex> lk(mutex_);
    if (!simulated() || !config.model.is_valid() || !config.effects.is_valid())
      return false;
    return left_.set_plant(config) && right_.set_plant(config);
  }

  /// The wheels' simulated motor (nullopt for real wheels).
  std::optional<Plant::Config> wheel_plant() const {
    std::lock_guard<std::recursive_mutex> lk(mutex_);
    return left_.plant();
  }

  /// Rename the wheel loops' signals.
  void set_wheel_signals(const ControlLoop::Signal &input, const ControlLoop::Signal &output) {
    std::lock_guard<std::recursive_mutex> lk(mutex_);
    left_.set_signals(input, output);
    right_.set_signals(input, output);
  }
  /// The wheel motors' input (the controller output).
  ControlLoop::Signal wheel_input_signal() const { return left_.input_signal(); }
  /// The wheel motors' output (the wheel speed).
  ControlLoop::Signal wheel_output_signal() const { return left_.output_signal(); }

  /// Change the geometry; false (and no change) when invalid.
  bool set_geometry(const Geometry &geometry) {
    if (!geometry.is_valid())
      return false;
    std::lock_guard<std::recursive_mutex> lk(mutex_);
    geometry_ = geometry;
    kinematics_ = DiffDriveKinematics(geometry_.kinematics());
    return true;
  }

  /// The geometry.
  Geometry geometry() const {
    std::lock_guard<std::recursive_mutex> lk(mutex_);
    return geometry_;
  }

  /// The kinematics the drive converts between the chassis and its wheels with.
  DiffDriveKinematics kinematics() const {
    std::lock_guard<std::recursive_mutex> lk(mutex_);
    return kinematics_;
  }

  /// The pose (odometry from the measured wheel speeds) since the last reset,
  /// in double; the sample's x, y and heading are it in float.
  Pose2d pose() const {
    std::lock_guard<std::recursive_mutex> lk(mutex_);
    return odometry_.pose();
  }

  /// Disturbances on the simulated wheel motors' inputs (a slope, a drag on
  /// one side); false for real wheels or non-finite values.
  bool set_disturbance(float left, float right) {
    std::lock_guard<std::recursive_mutex> lk(mutex_);
    if (!simulated() || !std::isfinite(left) || !std::isfinite(right))
      return false;
    return left_.set_disturbance(left) && right_.set_disturbance(right);
  }

  /// The disturbances on the left and right wheel motors.
  std::pair<float, float> disturbance() const {
    std::lock_guard<std::recursive_mutex> lk(mutex_);
    return {left_.disturbance(), right_.disturbance()};
  }

  /// Run or stop (stopping real wheels zeroes their outputs).
  void set_running(bool running) {
    std::lock_guard<std::recursive_mutex> lk(mutex_);
    running_ = running;
    left_.set_running(running);
    right_.set_running(running);
  }

  /// Whether the base is running.
  bool running() const {
    std::lock_guard<std::recursive_mutex> lk(mutex_);
    return running_;
  }

  /// Back to the origin at rest: time 0, the target and planner zeroed, the
  /// wheels at rest (the configurations are kept).
  void reset() {
    std::lock_guard<std::recursive_mutex> lk(mutex_);
    planner_.reset();
    left_.reset();
    right_.reset();
    set_wheel_speed(left_, 0.0f);
    set_wheel_speed(right_, 0.0f);
    odometry_.reset();
    time_ = 0.0;
    steps_ = 0;
    sample_ = {};
  }

protected:
  static TrajectoryPlanner::Config manual(TrajectoryPlanner::Config config) {
    config.auto_start = false;
    config.output_callback = nullptr;
    return config;
  }

  ControlLoop::Config wheel(const Config &config, const ControlLoop::measure_fn &measure,
                            const ControlLoop::actuate_fn &actuate) const {
    auto w = config.wheel;
    w.period = period_;
    w.reference = {.waveform = ControlLoop::Waveform::Constant, .offset = 0.0f};
    w.measure = measure && actuate ? measure : nullptr;
    w.actuate = measure && actuate ? actuate : nullptr;
    w.start_running = true;
    return w;
  }

  static void set_wheel_speed(ControlLoop &loop, float speed) {
    loop.set_reference({.waveform = ControlLoop::Waveform::Constant, .offset = speed});
  }

  void update_planning_steps(const TrajectoryPlanner::Config &config) {
    planning_steps_ = std::max<uint64_t>(
        1, static_cast<uint64_t>(std::llround(config.planning_period.count() / period_)));
  }

  mutable std::recursive_mutex mutex_;
  const float period_;
  const double time_step_{std::round(static_cast<double>(period_) * 1e6) * 1e-6};
  Geometry geometry_;
  DiffDriveKinematics kinematics_;
  PlanarOdometry odometry_;
  TrajectoryPlanner planner_;
  ControlLoop left_;
  ControlLoop right_;
  uint64_t planning_steps_{20};
  uint64_t steps_{0};
  bool running_{true};
  double time_{0.0};
  Sample sample_{};
};
} // namespace espp
