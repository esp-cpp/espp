#pragma once

#include <algorithm>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <functional>
#include <memory>
#include <mutex>
#include <utility>

#include "base_component.hpp"
#include "task.hpp"
#include "timer.hpp"

namespace espp {

/**
 *  @brief Converts normalized joystick velocity commands into smooth,
 *         dynamically feasible chassis motion commands (v, w).
 *
 *  The planner is drive-system independent -- it does not know about wheel
 *  geometry or kinematics. It only enforces velocity, acceleration, and
 *  jerk limits on chassis-level commands. The downstream kinematics layer
 *  converts (v_ref, w_ref) into individual motor commands.
 *
 *  ### Algorithm
 *  The jerk-limited mode uses a discrete optimal-control approach: at each
 *  step the planner computes the minimum velocity-change distance needed to
 *  decelerate the current acceleration to zero, then decides whether to
 *  accelerate, maintain, or decelerate to land exactly on the target without
 *  overshoot -- equivalent to a time-optimal S-curve under jerk and
 *  acceleration constraints.
 *
 *  ### Profiles
 *  Motion limits are grouped into two MotionProfile objects inside Config:
 *  - **driving_profile** -- used whenever the target is non-zero.
 *  - **stopping_profile** -- used when the target is (0, 0). Setting jerk to 0
 *    gives a trapezoidal stop; higher acceleration gives faster, firmer braking.
 *
 *  A MotionProfile selects its mode automatically:
 *  - **Trapezoidal**: `max_linear_jerk == 0 && max_angular_jerk == 0`
 *  - **S-curve**: either jerk field is non-zero
 *
 *  ### Timing
 *  Two independent timers run internally:
 *  - **planning timer** -- calls `update()` at `planning_period` (default 20 ms / 50 Hz).
 *    Recommended range: 5-200 ms on microcontrollers.
 *  - **callback task** -- fires `output_callback` on every `update()` that produces a
 *    new output value (CV-notified by the planning timer); no separate period needed.
 *
 *  This class is thread-safe: set_target(), get_target(), output(), stop(),
 *  and reset() may be called from different threads concurrently.
 *
 * \section trajectory_planner_ex0 Quick-Start: Full Public API
 * \snippet trajectory_planner_example.cpp trajectory_planner quickstart
 * \section trajectory_planner_ex1 S-Curve Driving / Trapezoidal Stop
 * \snippet trajectory_planner_example.cpp trajectory_planner example
 * \section trajectory_planner_ex2 High-Speed S-Curve with Centripetal Limiting
 * \snippet trajectory_planner_example.cpp trajectory_planner jerk example
 * \section trajectory_planner_ex3 Constraint Validation
 * \snippet trajectory_planner_example.cpp trajectory_planner validation
 */
class TrajectoryPlanner : public BaseComponent {
public:
  /**
   * @brief Chassis motion command produced by the planner.
   */
  struct MotionCommand {
    float linear_velocity = 0.0f;  /**< Linear velocity reference (m/s). */
    float angular_velocity = 0.0f; /**< Angular velocity reference (rad/s). */
  };

  /**
   * @brief Callback invoked at the end of every update() call with the latest
   *        smoothed MotionCommand. Use to feed the output directly into a
   *        kinematics layer without polling output().
   * @note  The callback is called without holding the internal mutex, so it is
   *        safe to call set_target(), stop(), or output() from within it.
   */
  typedef std::function<void(const MotionCommand &)> output_callback_t;

  /**
   * @brief Acceleration and jerk limits for one phase of motion.
   *
   * Set max_linear_jerk / max_angular_jerk to 0 for a trapezoidal (ramp)
   * profile, or to a positive value for an S-curve profile. The choice is per
   * axis: a profile may be jerk-limited on one axis and trapezoidal on the
   * other.
   *
   * @note Using a trapezoidal stopping profile (jerk = 0) is recommended to
   *       avoid S-curve overshoot past zero when the planner decelerates from
   *       a jerk-limited driving phase. The hand-off between the profiles is
   *       continuous: the next step always resumes from the acceleration
   *       actually applied on the previous one, and an acceleration beyond the
   *       new profile's limit is wound back at that profile's jerk limit.
   */
  struct MotionProfile {
    float max_linear_acceleration = 0.0f;  /**< Linear acceleration limit (m/s^2). */
    float max_angular_acceleration = 0.0f; /**< Angular acceleration limit (rad/s^2). */
    float max_linear_jerk = 0.0f;          /**< Linear jerk limit (m/s^3). 0 = trapezoidal. */
    float max_angular_jerk = 0.0f;         /**< Angular jerk limit (rad/s^3). 0 = trapezoidal. */
  };

  /**
   * @brief Configuration for the TrajectoryPlanner.
   */
  struct Config {
    float max_linear_velocity = 1.0f;         /**< Maximum forward linear velocity (m/s): the
                                                   speed at full forward stick. */
    float max_reverse_linear_velocity = 0.0f; /**< Maximum reverse linear velocity (m/s): the
                                                   speed at full reverse stick. 0 = the same as
                                                   max_linear_velocity (symmetric). */
    float max_angular_velocity = 3.14159f;    /**< Maximum angular velocity magnitude (rad/s). */
    espp::TrajectoryPlanner::MotionProfile
        driving_profile; /**< Accel/jerk limits used when target != (0, 0). */
    espp::TrajectoryPlanner::MotionProfile stopping_profile; /**< Accel/jerk limits used when target
                                         == (0, 0). Set jerk to 0 here for a clean trapezoidal stop
                                         with no overshoot. Higher acceleration than the
                                         driving profile gives faster, firmer braking. */
    bool enforce_motion_envelope = false;      /**< When true, enforces (v/vmax)^2+(w/wmax)^2<=1 on
                                                   output to prevent infeasible combined commands. */
    float max_centripetal_acceleration = 0.1f; /**< Maximum centripetal acceleration |v*w| (m/s^2).
                                                   0 disables the limit. Both v and w are scaled
                                                   proportionally when the limit is exceeded. */
    espp::TrajectoryPlanner::output_callback_t output_callback =
        nullptr; /**< Optional callback invoked after each update()
with the latest MotionCommand output.
Leave as nullptr to disable. */
    // --- Periodic task configuration ---
    std::chrono::duration<float> planning_period = std::chrono::milliseconds(20); /**< Planner
                                                     update rate (default 50 Hz). Recommended: 5-200
                                                     ms on microcontrollers. */
    espp::Task::BaseConfig planning_task_config = {
        .name = "TP_planning",
        .stack_size_bytes = 4096,
        .priority = 0,
        .core_id = -1}; /**< Underlying task config for the timer. */
    espp::Task::BaseConfig callback_task_config = {
        .name = "TP_cb",
        .stack_size_bytes = 8192,
        .priority = 0,
        .core_id = -1};     /**< Underlying task config for the callback timer. */
    bool auto_start = true; /**< Start the planning task in the constructor. false = manual
                                 mode: nothing runs until start_task(), or you call update(dt)
                                 yourself (a simulation, or your own control loop); the
                                 output_callback is only called by the task. */
    espp::Logger::Verbosity log_level = espp::Logger::Verbosity::WARN; /**< Logger verbosity. */
  };

  /**
   * @brief Construct the planner with the given configuration.
   *        The periodic update task is started automatically unless
   *        Config::auto_start is false.
   * @param config Configuration parameters.
   */
  explicit TrajectoryPlanner(const Config &config);

  /**
   * @brief Destructor. Stops the periodic update task before destruction.
   */
  ~TrajectoryPlanner();

  /**
   * @brief Update the planner configuration.
   * @param config New configuration parameters.
   * @param reset_state If true (default), resets velocity/acceleration state to zero.
   * @return true if the configuration was successfully applied.
   */
  bool set_config(const Config &config, bool reset_state = true);

  /**
   * @brief Get the current configuration.
   * @return Const reference to the active Config.
   */
  const Config &get_config() const;

  /**
   * @brief Set the desired chassis velocity target using normalized joystick inputs.
   *
   * Both inputs are in the range [-1, +1] and are scaled internally:
   * @code
   *   v_target  = linear  * max_linear_velocity          (linear >= 0)
   *   v_target  = linear  * max_reverse_linear_velocity  (linear < 0; = max_linear_velocity when 0)
   *   w_target  = angular * max_angular_velocity
   * @endcode
   * Values outside [-1, +1] are clamped before scaling.
   *
   * @param linear  Normalized linear velocity command  [-1, +1].
   *                +1 = full forward, -1 = full reverse.
   * @param angular Normalized angular velocity command [-1, +1].
   *                +1 = full left turn, -1 = full right turn.
   */
  void set_target(float linear, float angular);

  /**
   * @brief Get the current normalized velocity target.
   * @note  If enforce_motion_envelope is enabled the stored target may differ
   *        from the value passed to set_target() (it is projected onto the unit circle).
   *        A negative linear target is normalized by the reverse limit, so -1 is
   *        full reverse stick whatever the two limits are.
   * @return Pair of {linear, angular} in [-1, +1].
   */
  std::pair<float, float> get_target() const;

  /**
   * @brief Get the current smoothed motion command.
   * @return MotionCommand containing the trajectory-limited (v_ref, w_ref).
   */
  espp::TrajectoryPlanner::MotionCommand output() const;

  /**
   * @brief Command the planner to decelerate to a full stop.
   *
   * Equivalent to set_target(0, 0). The planner ramps down respecting all
   * configured limits rather than cutting output immediately.
   */
  void stop();

  /**
   * @brief Reset velocity, acceleration state, and target to zero immediately.
   *
   * The next call to output() will return (0, 0). Use after an emergency stop
   * or before re-initialising with a new configuration.
   */
  void reset();

  /**
   * @brief Check whether the periodic update task is currently running.
   * @return true if the task is running.
   */
  bool is_running() const;

  /**
   * @brief Start the periodic planning and callback timers.
   *
   * The planning timer calls update() at Config::planning_period.
   * The callback task fires output_callback whenever update() produces new output.
   * Has no effect if the timers are already running.
   *
   * @return true if both timers were started successfully.
   */
  bool start_task();

  /**
   * @brief Stop the periodic planning and callback timers (joins their tasks).
   *
   * The planner can be started again with start_task(); the destructor stops
   * them itself.
   *
   * @return true if the task was stopped, false if it was not running.
   */
  bool stop_task();

  /**
   * @brief Advance the planner by one time step.
   *
   * Called by the periodic task. Without the task (Config::auto_start false,
   * or after stop_task()), call it yourself from your own control loop or a
   * simulation, then read output(): a deterministic, clock-free step.
   *
   * @param dt Time step in seconds. Must be > 0; ignored otherwise.
   */
  void update(float dt);

protected:
  /// The reverse linear velocity limit in force (max_reverse_linear_velocity, or
  /// max_linear_velocity when it is 0). Call with mutex_ held.
  float reverse_velocity_limit_locked() const;

  /// Internal motion state tracked between update() calls.
  struct State {
    float v = 0.0f;   /**< Current linear velocity (m/s). */
    float w = 0.0f;   /**< Current angular velocity (rad/s). */
    float a_v = 0.0f; /**< Linear acceleration (m/s^2) applied on the last update(), in either
                           profile mode (0 once a stop has completed). */
    float a_w = 0.0f; /**< Angular acceleration (rad/s^2) applied on the last update(), in either
                           profile mode (0 once a stop has completed). */
  };
  friend struct fmt::formatter<State>;

  Config config_ = {}; /**< Active configuration. */
  State state_ = {};
  float target_v_ = 0.0f;
  float target_w_ = 0.0f;
  /// The output callback, shared so the callback task can take a snapshot under
  /// mutex_ without copying the std::function itself. Copying or destroying a
  /// std::function that wraps a python callable takes the GIL (pybind11), and a
  /// thread that holds the GIL may be waiting for mutex_ in set_target() /
  /// output(): no GIL work may ever happen while mutex_ is held.
  std::shared_ptr<const output_callback_t> output_callback_;
  std::unique_ptr<espp::Timer> timer_ = nullptr;
  std::unique_ptr<espp::Task> callback_task_ =
      nullptr; // woken by CV from update(), falls back to timeout
  std::mutex callback_wake_m_;
  std::condition_variable callback_wake_cv_;
  bool callback_wake_flag_{false};
  bool callback_stop_flag_{false};
  std::chrono::steady_clock::time_point last_update_time_ = std::chrono::steady_clock::now();
  mutable std::recursive_mutex mutex_;
};

} // namespace espp

#include "trajectory_planner_formatters.hpp"
