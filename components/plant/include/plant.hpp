#pragma once

#include <complex>
#include <cstdint>
#include <deque>
#include <limits>
#include <mutex>
#include <span>
#include <string>
#include <vector>

#include "base_component.hpp"

namespace espp {
/**
 * @brief A simulated plant: a single-input single-output, continuous-time,
 *        linear time-invariant model with the usual non-ideal effects of real
 *        hardware around it, stepped with exact zero-order-hold sampling.
 *
 * Use it to run a controller (Pid, the ADRC controllers, a TrajectoryPlanner
 * driving wheel loops, ...) against something that behaves like the real
 * system: in a host test, in a simulation, in a virtual device in the
 * browser, or on a microcontroller with no hardware attached.
 *
 * The model is a state-space realization (A, B, C, D). Build one from the
 * forms control tools use -- a transfer function, zeros / poles / gain, a
 * state-space model, or a physical template (first order, second order, DC
 * motor, mass-spring-damper) -- with the Model builders. They use the same
 * realization as scipy.signal.tf2ss, so a model built here and one built in
 * Python agree. The JSON plant spec (`espp.plant/1`, see the component's
 * README) describes the same models and effects as data.
 *
 * Each step() holds the input constant for dt (zero-order hold, as a digital
 * controller's output is) and advances the state with the exact discrete
 * model for that dt, so a step is exact for any dt, however stiff the plant.
 * Around the linear model:
 *
 * - the actuator: input limits (saturation), then a rate limit, then a
 *   deadband (dead zone: 0 inside +/- deadband, shifted toward 0 outside),
 *   then a transport delay;
 * - a disturbance added to the plant input after the actuator (a load
 *   torque, a push, a leak);
 * - the sensor: Gaussian measurement noise (seeded, reproducible), then
 *   quantization (an encoder's counts, an ADC's LSB).
 *
 * \section plant_ex1 Plant Example
 * \snippet plant_example.cpp plant example
 */
class Plant : public BaseComponent {
public:
  /// The highest model order (number of states) a Plant accepts.
  static constexpr size_t kMaxOrder = 16;

  /**
   * @brief A continuous-time SISO state-space model:
   *        dx/dt = A x + B u, y = C x + D u.
   */
  struct Model {
    std::vector<float> a{}; ///< A, n x n, row-major.
    std::vector<float> b{}; ///< B, n x 1.
    std::vector<float> c{}; ///< C, 1 x n.
    float d{0.0f};          ///< D, 1 x 1 (direct feedthrough).

    /// The number of states n (0: a pure gain, y = D u).
    size_t order() const { return b.size(); }

    /// Whether the matrix sizes agree, n <= kMaxOrder and every entry is finite.
    bool is_valid() const;

    /**
     * @brief The model of a transfer function num(s) / den(s).
     * @param num Numerator coefficients, highest power of s first.
     * @param den Denominator coefficients, highest power of s first.
     * @param error If not null, receives the reason when there is no model.
     * @return The controllable canonical realization (scipy.signal.tf2ss's),
     *         or an empty model with order() 0 and d NaN when the transfer
     *         function is improper, has a zero denominator, or is above
     *         kMaxOrder (check is_valid()).
     */
    static Model transfer_function(std::span<const float> num, std::span<const float> den,
                                   std::string *error = nullptr);

    /**
     * @brief The model of gain * prod(s - zeros) / prod(s - poles).
     * @param zeros The zeros; complex ones must come in conjugate pairs.
     * @param poles The poles; complex ones must come in conjugate pairs.
     * @param gain The gain k.
     * @param error If not null, receives the reason when there is no model.
     * @return The model, or an invalid one (see transfer_function()).
     */
    static Model zeros_poles_gain(std::span<const std::complex<float>> zeros,
                                  std::span<const std::complex<float>> poles, float gain,
                                  std::string *error = nullptr);

    /// gain / (time_constant s + 1).
    static Model first_order(float gain, float time_constant);

    /// gain wn^2 / (s^2 + 2 zeta wn s + wn^2).
    static Model second_order(float gain, float natural_frequency, float damping_ratio);

    /**
     * @brief A brushed DC motor: input voltage (V), output speed (rad/s) or
     *        position (rad).
     * @param inertia Rotor (and load) inertia J (kg m^2).
     * @param damping Viscous friction b (N m s).
     * @param motor_constant Torque and back-EMF constant K (N m / A = V s).
     * @param resistance Armature resistance R (ohm).
     * @param inductance Armature inductance L (H).
     * @param position true: the output is the shaft angle, false: its speed.
     * @return K / ((J s + b)(L s + R) + K^2), times 1/s for the position.
     */
    static Model dc_motor(float inertia, float damping, float motor_constant, float resistance,
                          float inductance, bool position = false);

    /// Input force (N), output position (m): 1 / (mass s^2 + damping s + stiffness).
    static Model mass_spring_damper(float mass, float damping, float stiffness);
  };

  /// The non-ideal effects around the linear model (all off by default).
  struct Effects {
    float input_min{-std::numeric_limits<float>::infinity()}; ///< Actuator saturation, low.
    float input_max{std::numeric_limits<float>::infinity()};  ///< Actuator saturation, high.
    float input_rate_limit{0.0f}; ///< Max actuator slew (input units / s); 0 = none.
    float deadband{0.0f};         ///< Actuator dead zone half-width; 0 = none.
    float delay{0.0f};            ///< Input transport delay (s); 0 = none.
    float noise{0.0f};            ///< Measurement noise standard deviation; 0 = none.
    float quantization{0.0f};     ///< Measurement resolution; 0 = continuous.
    uint32_t seed{1};             ///< Noise generator seed (same seed, same noise).

    /// Whether input_min <= input_max (neither NaN) and the other values are
    /// finite and >= 0.
    bool is_valid() const;
  };

  /// Configuration of a Plant.
  struct Config {
    Model model{};                                                    ///< The linear model.
    Effects effects{};                                                ///< The effects around it.
    espp::Logger::Verbosity log_level{espp::Logger::Verbosity::WARN}; ///< Log verbosity.
  };

  /**
   * @brief Create a plant at rest (zero state, zero input).
   * @param config The model and effects; an invalid model is replaced by a
   *        zero-order model with D = 0 (and logged).
   */
  explicit Plant(const Config &config);

  /**
   * @brief Change the model and effects.
   * @param config The new configuration.
   * @param reset_state Also reset() the plant (the state is kept only when the
   *        order does not change).
   * @return false (and no change) when the model or the effects are invalid.
   */
  bool set_config(const Config &config, bool reset_state = true);

  /// The active configuration.
  Config get_config() const;

  /**
   * @brief Back to rest: zero state, time 0, no delayed or rate-limited input,
   *        and the noise generator reseeded.
   */
  void reset();

  /**
   * @brief Set the state (e.g. an initial position); extra values are
   *        ignored, missing ones are 0.
   * @param values The new state vector.
   */
  void set_state(std::span<const float> values);

  /**
   * @brief Hold the input for dt and advance the plant.
   * @param input The commanded input (before the actuator effects).
   * @param dt How long to hold it, in seconds (<= 0: nothing advances, the
   *        measurement is taken again).
   * @param disturbance Added to the plant input after the actuator.
   * @return The measurement at the end of the step (with noise and quantization).
   */
  float step(float input, float dt, float disturbance = 0.0f);

  /// The true output y = C x + D u at the end of the last step (no sensor effects).
  float output() const;

  /// The measurement step() last returned.
  float measurement() const;

  /// The input that reached the linear model on the last step (after the
  /// actuator effects and the delay, without the disturbance).
  float applied_input() const;

  /// The state at the end of the last step.
  std::vector<float> state() const;

  /// Simulated time since the last reset(), in seconds.
  float time() const;

protected:
  bool update_discretization(float dt);
  float actuate(float input, float dt);
  float delayed(float input);
  float sense(float y);
  float gaussian();

  mutable std::mutex mutex_;
  Config config_;
  std::vector<float> x_;
  // the exact discrete model for dt_ (Ad row-major, Bd)
  float dt_{-1.0f};
  std::vector<float> ad_, bd_;
  std::vector<float> next_;  // step()'s scratch state
  double time_{0.0};         // double: a long run must not coarsen the delay line's timing
  float rate_limited_{0.0f}; // the rate limiter's output
  float applied_{0.0f};
  float output_{0.0f};
  float measurement_{0.0f};
  struct Delayed {
    double time;
    float value;
  };
  std::deque<Delayed> delay_line_;
  uint32_t rng_{1};
  bool spare_valid_{false};
  float spare_{0.0f};
};
} // namespace espp
