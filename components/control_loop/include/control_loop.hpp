#pragma once

#include <array>
#include <cmath>
#include <functional>
#include <mutex>
#include <optional>
#include <string>

#include "adrc.hpp"
#include "base_component.hpp"
#include "control_loop_types.hpp"
#include "pid.hpp"
#include "plant.hpp"

namespace espp {
/**
 * @brief One single-input single-output control loop: a reference generator,
 *        a controller (PID, first- or second-order linear ADRC, or open loop)
 *        and the plant it controls -- a simulated espp::Plant, or the real
 *        hardware through two callbacks.
 *
 * Call step() once per control period (from a timer task on a device, or in a
 * loop in a simulation, where it runs as fast as it is called: the loop has
 * its own clock, so a simulated run is deterministic). Each step reads the
 * reference at the loop time, measures the plant, updates the controller and
 * applies its output, and returns a Sample with every signal of the loop.
 *
 * Everything can be changed while it runs (from another task): the controller
 * and its parameters, the reference, the simulated plant and a disturbance on
 * its input. An espp::ControlLoopService exposes it to a host (the Control Lab
 * web app), so the same console tunes a simulated loop, a virtual device in
 * the browser, or a real motor's loop.
 *
 * \section control_loop_ex1 ControlLoop Example
 * \snippet control_loop_example.cpp control loop example
 */
class ControlLoop : public BaseComponent {
public:
  using ControllerType = control_loop::ControllerType;
  using ControllerConfig = control_loop::ControllerConfig;
  using PidParams = control_loop::PidParams;
  using AdrcParams = control_loop::AdrcParams;
  using Reference = control_loop::Reference;
  using Waveform = control_loop::Waveform;

  /// Reads the measurement from the real plant (a sensor).
  using measure_fn = std::function<float()>;
  /// Applies the controller output to the real plant (an actuator).
  using actuate_fn = std::function<void(float output)>;

  /// The name and unit of a plant signal, for displays.
  struct Signal {
    std::string name{}; ///< e.g. "speed"
    std::string unit{}; ///< e.g. "rad/s"
  };

  /// Every signal of the loop at the end of one step.
  struct Sample {
    double time{
        0.0}; ///< loop time at the end of the step (s; double: a long run keeps microseconds)
    float reference{0.0f};   ///< the reference during the step
    float measurement{0.0f}; ///< the plant's (measured) output
    float output{0.0f};      ///< the controller output applied during the step
    float error{0.0f};       ///< reference - the measurement the controller used
    /// The controller's internals: PID p, i, d terms; first-order ADRC z1
    /// (output estimate), z2 (disturbance estimate), 0; second-order ADRC z1,
    /// z2 (rate estimate), z3 (disturbance estimate); open loop 0, 0, 0.
    std::array<float, 3> terms{};
    float plant_output{
        0.0f};               ///< simulated: the true output (no sensor effects); else = measurement
    float disturbance{0.0f}; ///< simulated: the disturbance on the plant input; else 0
  };

  /// Configuration of a ControlLoop.
  struct Config {
    float period{0.001f};          ///< control period (s, > 0)
    ControllerConfig controller{}; ///< the controller and the parameters of every type
    Reference reference{};         ///< the reference generator
    /// The simulated plant, used unless both `measure` and `actuate` are set.
    Plant::Config plant{.model = Plant::Model::first_order(1.0f, 0.5f)};
    measure_fn measure{nullptr}; ///< real hardware: read the measurement (with `actuate`)
    actuate_fn actuate{nullptr}; ///< real hardware: apply the output (with `measure`)
    Signal input{"input", ""};   ///< the plant input (the controller output), for displays
    Signal output{"output", ""}; ///< the plant output (the measurement), for displays
    bool start_running{true};    ///< run from construction (else wait for set_running(true))
    espp::Logger::Verbosity log_level{espp::Logger::Verbosity::WARN}; ///< log verbosity
  };

  /**
   * @brief Create the loop.
   * @param config The configuration; invalid parts (period, controller,
   *        reference, plant) are replaced by the defaults and logged.
   */
  explicit ControlLoop(const Config &config)
      : BaseComponent("ControlLoop", config.log_level)
      , period_(std::isfinite(config.period) && config.period > 0.0f ? config.period : 0.001f)
      , measure_(config.measure)
      , actuate_(config.actuate)
      , input_(config.input)
      , output_(config.output)
      , running_(config.start_running)
      , pid_(pid_config(PidParams{}))
      , adrc1_(adrc_config<LinearAdrcFirstOrder>(AdrcParams{}))
      , adrc2_(adrc_config<LinearAdrcSecondOrder>(AdrcParams{})) {
    if (period_ != config.period)
      logger_.error("invalid period {}, using {} s", config.period, period_);
    if (!set_controller(config.controller))
      logger_.error("invalid controller configuration, using the defaults");
    if (!set_reference(config.reference))
      logger_.error("invalid reference, using the defaults");
    if (simulated()) {
      plant_.emplace(config.plant);
      if (!config.plant.model.is_valid() || !config.plant.effects.is_valid())
        logger_.error("invalid plant, using a zero-order plant");
    }
  }

  /// Whether the plant is simulated (no measure / actuate callbacks).
  bool simulated() const { return !(measure_ && actuate_); }

  /// The control period (s).
  float period() const { return period_; }

  /// The plant input's (the controller output's) name and unit.
  Signal input_signal() const {
    std::lock_guard<std::recursive_mutex> lk(mutex_);
    return input_;
  }
  /// The plant output's (the measurement's) name and unit.
  Signal output_signal() const {
    std::lock_guard<std::recursive_mutex> lk(mutex_);
    return output_;
  }
  /// Rename the plant's signals (e.g. with a new simulated plant's).
  void set_signals(const Signal &input, const Signal &output) {
    std::lock_guard<std::recursive_mutex> lk(mutex_);
    input_ = input;
    output_ = output;
  }

  /**
   * @brief Advance the loop by one period (a no-op while stopped).
   * @return The loop's signals at the end of the step (the previous sample
   *         while stopped).
   */
  Sample step() {
    std::lock_guard<std::recursive_mutex> lk(mutex_);
    if (!running_)
      return sample_;
    const float dt = period_;
    const float r = reference_.value_at(time_ - reference_start_);
    const float y = plant_ ? measurement_ : measure_();
    const float e = r - y;
    float u = 0.0f;
    std::array<float, 3> terms{};
    switch (controller_.type) {
    case ControllerType::OpenLoop:
      u = r;
      break;
    case ControllerType::Pid: {
      const auto &g = controller_.pid;
      u = pid_.update(e, dt);
      terms = {g.kp * e, pid_.get_integrator(), g.kd * (e - previous_error_) / dt};
      break;
    }
    case ControllerType::AdrcFirstOrder: {
      u = adrc1_.update(r, y, dt);
      const auto s = adrc1_.get_state();
      terms = {s.z1, s.z2, 0.0f};
      break;
    }
    case ControllerType::AdrcSecondOrder: {
      u = adrc2_.update(r, y, dt);
      const auto s = adrc2_.get_state();
      terms = {s.z1, s.z2, s.z3};
      break;
    }
    }
    previous_error_ = e;
    float measured = 0.0f, true_output = 0.0f;
    if (plant_) {
      measured = plant_->step(u, dt, disturbance_);
      true_output = plant_->output();
      measurement_ = measured;
    } else {
      actuate_(u);
      measured = true_output = y;
    }
    time_ += time_step_; // the period to the microsecond: a float period would drift the clock
    sample_ = {.time = time_,
               .reference = r,
               .measurement = measured,
               .output = u,
               .error = e,
               .terms = terms,
               .plant_output = true_output,
               .disturbance = plant_ ? disturbance_ : 0.0f};
    return sample_;
  }

  /// The sample the last step() returned.
  Sample last_sample() const {
    std::lock_guard<std::recursive_mutex> lk(mutex_);
    return sample_;
  }

  /// Loop time since the last reset (s).
  double time() const {
    std::lock_guard<std::recursive_mutex> lk(mutex_);
    return time_;
  }

  /**
   * @brief Change the controller (and the parameters of every type).
   * @return false (and no change) when the configuration is invalid.
   * @note Changing the type, or the parameters of the type in use, clears
   *       that controller's state; the loop time goes on.
   */
  bool set_controller(const ControllerConfig &config) {
    if (!config.is_valid())
      return false;
    std::lock_guard<std::recursive_mutex> lk(mutex_);
    const bool type_changed = config.type != controller_.type;
    if (type_changed || config.pid != controller_.pid)
      pid_.change_gains(pid_config(config.pid), true);
    if (type_changed || config.adrc_first_order != controller_.adrc_first_order) {
      adrc1_.set_config(adrc_config<LinearAdrcFirstOrder>(config.adrc_first_order));
      adrc1_.clear(measurement_);
    }
    if (type_changed || config.adrc_second_order != controller_.adrc_second_order) {
      adrc2_.set_config(adrc_config<LinearAdrcSecondOrder>(config.adrc_second_order));
      adrc2_.clear(measurement_);
    }
    controller_ = config;
    return true;
  }

  /// The controller configuration.
  ControllerConfig controller() const {
    std::lock_guard<std::recursive_mutex> lk(mutex_);
    return controller_;
  }

  /**
   * @brief Change the reference; false (and no change) when it is invalid.
   * @note The reference starts now: its time (its `delay`, and the phase of a
   *       periodic waveform) counts from this call, so setting a step again
   *       steps again.
   */
  bool set_reference(const Reference &reference) {
    if (!reference.is_valid())
      return false;
    std::lock_guard<std::recursive_mutex> lk(mutex_);
    reference_ = reference;
    reference_start_ = time_;
    return true;
  }

  /// The reference.
  Reference reference() const {
    std::lock_guard<std::recursive_mutex> lk(mutex_);
    return reference_;
  }

  /**
   * @brief Replace the simulated plant (it starts at rest).
   * @return false (and no change) when the plant is not simulated or the
   *         configuration is invalid.
   */
  bool set_plant(const Plant::Config &config) {
    std::lock_guard<std::recursive_mutex> lk(mutex_);
    if (!plant_ || !plant_->set_config(config))
      return false;
    measurement_ = 0.0f;
    return true;
  }

  /// The simulated plant's configuration (nullopt for real hardware).
  std::optional<Plant::Config> plant() const {
    std::lock_guard<std::recursive_mutex> lk(mutex_);
    if (!plant_)
      return std::nullopt;
    return plant_->get_config();
  }

  /// Set the disturbance added to the simulated plant's input; false (and
  /// no change) for real hardware or a non-finite value.
  bool set_disturbance(float disturbance) {
    std::lock_guard<std::recursive_mutex> lk(mutex_);
    if (!plant_ || !std::isfinite(disturbance))
      return false;
    disturbance_ = disturbance;
    return true;
  }

  /// The disturbance on the simulated plant's input.
  float disturbance() const {
    std::lock_guard<std::recursive_mutex> lk(mutex_);
    return disturbance_;
  }

  /**
   * @brief Run or stop the loop.
   * @note Stopping a real plant applies an output of 0 once (from this call).
   */
  void set_running(bool running) {
    std::lock_guard<std::recursive_mutex> lk(mutex_);
    if (running_ && !running && actuate_ && !plant_)
      actuate_(0.0f);
    running_ = running;
  }

  /// Whether the loop is running.
  bool running() const {
    std::lock_guard<std::recursive_mutex> lk(mutex_);
    return running_;
  }

  /// Back to time 0: the controllers cleared, the simulated plant at rest and
  /// the reference restarted (the reference, controller and plant
  /// configurations are kept).
  void reset() {
    std::lock_guard<std::recursive_mutex> lk(mutex_);
    time_ = 0.0;
    reference_start_ = 0.0;
    previous_error_ = 0.0f;
    if (plant_)
      plant_->reset();
    measurement_ = 0.0f;
    pid_.clear();
    adrc1_.clear();
    adrc2_.clear();
    sample_ = {};
  }

protected:
  static Pid::Config pid_config(const PidParams &p) {
    return {.kp = p.kp,
            .ki = p.ki,
            .kd = p.kd,
            .integrator_min = p.integrator_min,
            .integrator_max = p.integrator_max,
            .output_min = p.output_min,
            .output_max = p.output_max,
            .log_level = espp::Logger::Verbosity::WARN};
  }
  template <class Adrc> static typename Adrc::Config adrc_config(const AdrcParams &p) {
    return {.b0 = p.b0,
            .controller_bandwidth = p.controller_bandwidth,
            .observer_bandwidth = p.observer_bandwidth,
            .output_min = p.output_min,
            .output_max = p.output_max,
            .log_level = espp::Logger::Verbosity::WARN};
  }

  mutable std::recursive_mutex mutex_;
  const float period_;
  const double time_step_{std::round(static_cast<double>(period_) * 1e6) * 1e-6};
  measure_fn measure_;
  actuate_fn actuate_;
  Signal input_;
  Signal output_;
  bool running_;
  ControllerConfig controller_{};
  Reference reference_{};
  Pid pid_;
  LinearAdrcFirstOrder adrc1_;
  LinearAdrcSecondOrder adrc2_;
  std::optional<Plant> plant_;
  double time_{0.0};
  double reference_start_{0.0}; // the loop time the reference was set at
  float measurement_{0.0f};     // simulated: the plant's last measurement
  float previous_error_{0.0f};
  float disturbance_{0.0f};
  Sample sample_{};
};
} // namespace espp
