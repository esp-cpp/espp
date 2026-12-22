// Hand-written pybind11 bindings for the control components: `plant` (a
// simulated SISO plant), `adrc` (the linear and Han ADRC controllers and the
// Han tracking differentiator) and `control_loop` (ControlLoop and
// DifferentialDrive). Kept out of the generated pybind_espp.cpp because litgen
// cannot bind Plant's span / complex builders, the control_loop:: value types
// ControlLoop re-exports through aliases, or configs whose defaults are other
// bound types (a Plant::Model, a TrajectoryPlanner::Config).
//
// Exposes, at the top level of `espp`:
//   Plant (+ Model, Effects, Config)
//   HanTrackingDifferentiator, LinearAdrcFirstOrder, LinearAdrcSecondOrder,
//   HanAdrcFirstOrder, HanAdrcSecondOrder (each + Config, State)
//   ControlLoop (+ ControllerType, Waveform, PidParams, AdrcParams,
//     ControllerConfig, Reference, Signal, Sample, Config)
//   DifferentialDrive (+ Geometry, Sample, Config)
//
// Every Config takes keyword arguments only (the C++ configs are built with
// designated initializers, never positionally). Must run after
// py_init_module_espp (Logger.Verbosity, BaseComponent, TrajectoryPlanner) and
// py_init_planar (DiffDriveKinematics, Pose2d).

#include <complex>
#include <string>
#include <vector>

#include <pybind11/complex.h>
#include <pybind11/functional.h>
#include <pybind11/operators.h>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include "format.hpp"

#include "adrc.hpp"
#include "control_loop.hpp"
#include "differential_drive.hpp"
#include "plant.hpp"

namespace py = pybind11;

namespace {

using Verbosity = espp::Logger::Verbosity;

/// copy.copy() / copy.deepcopy() for a value type.
template <typename T, typename... Extra> void add_copy(py::class_<T, Extra...> &c) {
  c.def("__copy__", [](const T &v) { return v; })
      .def(
          "__deepcopy__", [](const T &v, py::dict) { return v; }, py::arg("memo"));
}

// --- plant ------------------------------------------------------------------

void bind_plant(py::module &m) {
  using espp::Plant;
  py::class_<Plant, espp::BaseComponent> plant(
      m, "Plant",
      "A simulated plant: a single-input single-output, continuous-time, linear time-invariant "
      "model with actuator (saturation, rate limit, deadband, delay), disturbance and sensor "
      "(noise, quantization) effects around it, stepped with exact zero-order-hold sampling.");
  plant.attr("MAX_ORDER") = Plant::kMaxOrder;

  py::class_<Plant::Model> model(
      plant, "Model",
      "A continuous-time SISO state-space model: dx/dt = A x + B u, y = C x + D u. The builders "
      "use scipy.signal.tf2ss's realization, so a model built here and one built with scipy "
      "agree.");
  model
      .def(py::init([](std::vector<float> a, std::vector<float> b, std::vector<float> c, float d) {
             return Plant::Model{std::move(a), std::move(b), std::move(c), d};
           }),
           py::kw_only(), py::arg("a") = std::vector<float>{}, py::arg("b") = std::vector<float>{},
           py::arg("c") = std::vector<float>{}, py::arg("d") = 0.0f)
      .def_readwrite("a", &Plant::Model::a, "A, n x n, row-major")
      .def_readwrite("b", &Plant::Model::b, "B, n x 1")
      .def_readwrite("c", &Plant::Model::c, "C, 1 x n")
      .def_readwrite("d", &Plant::Model::d, "D, 1 x 1 (direct feedthrough)")
      .def("order", &Plant::Model::order, "The number of states n (0: a pure gain, y = D u).")
      .def("is_valid", &Plant::Model::is_valid,
           "Whether the matrix sizes agree, n <= Plant.MAX_ORDER and every entry is finite.")
      .def_static(
          "transfer_function",
          [](const std::vector<float> &num, const std::vector<float> &den) {
            std::string error;
            auto model = Plant::Model::transfer_function(num, den, &error);
            if (!model.is_valid())
              throw py::value_error(error.empty() ? "invalid transfer function" : error);
            return model;
          },
          py::arg("num"), py::arg("den"),
          "The model of num(s) / den(s), coefficients highest power of s first. Raises "
          "ValueError when the transfer function is improper, has a zero denominator or is above "
          "Plant.MAX_ORDER.")
      .def_static(
          "zeros_poles_gain",
          [](const std::vector<std::complex<float>> &zeros,
             const std::vector<std::complex<float>> &poles, float gain) {
            std::string error;
            auto model = Plant::Model::zeros_poles_gain(zeros, poles, gain, &error);
            if (!model.is_valid())
              throw py::value_error(error.empty() ? "invalid zeros / poles / gain" : error);
            return model;
          },
          py::arg("zeros"), py::arg("poles"), py::arg("gain"),
          "The model of gain * prod(s - zeros) / prod(s - poles); complex zeros and poles must "
          "come in conjugate pairs. Raises ValueError otherwise.")
      .def_static("first_order", &Plant::Model::first_order, py::arg("gain"),
                  py::arg("time_constant"), "gain / (time_constant s + 1).")
      .def_static("second_order", &Plant::Model::second_order, py::arg("gain"),
                  py::arg("natural_frequency"), py::arg("damping_ratio"),
                  "gain wn^2 / (s^2 + 2 zeta wn s + wn^2).")
      .def_static("dc_motor", &Plant::Model::dc_motor, py::arg("inertia"), py::arg("damping"),
                  py::arg("motor_constant"), py::arg("resistance"), py::arg("inductance"),
                  py::arg("position") = false,
                  "A brushed DC motor: input voltage (V), output speed (rad/s), or the shaft "
                  "angle (rad) with position=True. K / ((J s + b)(L s + R) + K^2).")
      .def_static("mass_spring_damper", &Plant::Model::mass_spring_damper, py::arg("mass"),
                  py::arg("damping"), py::arg("stiffness"),
                  "Input force (N), output position (m): 1 / (m s^2 + c s + k).")
      .def("__repr__", [](const Plant::Model &mo) {
        return fmt::format("Plant.Model(a={}, b={}, c={}, d={})", mo.a, mo.b, mo.c, mo.d);
      });
  add_copy(model);

  const Plant::Effects de{};
  py::class_<Plant::Effects> effects(plant, "Effects",
                                     "The non-ideal effects around the linear model (all off by "
                                     "default).");
  effects
      .def(py::init([](float input_min, float input_max, float input_rate_limit, float deadband,
                       float delay, float noise, float quantization, uint32_t seed) {
             return Plant::Effects{input_min, input_max, input_rate_limit, deadband,
                                   delay,     noise,     quantization,     seed};
           }),
           py::kw_only(), py::arg("input_min") = de.input_min, py::arg("input_max") = de.input_max,
           py::arg("input_rate_limit") = de.input_rate_limit, py::arg("deadband") = de.deadband,
           py::arg("delay") = de.delay, py::arg("noise") = de.noise,
           py::arg("quantization") = de.quantization, py::arg("seed") = de.seed)
      .def_readwrite("input_min", &Plant::Effects::input_min, "actuator saturation, low")
      .def_readwrite("input_max", &Plant::Effects::input_max, "actuator saturation, high")
      .def_readwrite("input_rate_limit", &Plant::Effects::input_rate_limit,
                     "max actuator slew (input units / s); 0 = none")
      .def_readwrite("deadband", &Plant::Effects::deadband, "actuator dead zone half-width")
      .def_readwrite("delay", &Plant::Effects::delay, "input transport delay (s)")
      .def_readwrite("noise", &Plant::Effects::noise, "measurement noise standard deviation")
      .def_readwrite("quantization", &Plant::Effects::quantization,
                     "measurement resolution; 0 = continuous")
      .def_readwrite("seed", &Plant::Effects::seed, "noise seed (same seed, same noise)")
      .def("is_valid", &Plant::Effects::is_valid,
           "Whether input_min <= input_max (neither NaN) and the other values are finite and "
           ">= 0.");
  add_copy(effects);

  py::class_<Plant::Config> config(plant, "Config", "Configuration of a Plant.");
  config
      .def(py::init(
               [](const Plant::Model &model, const Plant::Effects &effects, Verbosity log_level) {
                 return Plant::Config{model, effects, log_level};
               }),
           py::kw_only(), py::arg("model") = Plant::Model{}, py::arg("effects") = Plant::Effects{},
           py::arg("log_level") = Verbosity::WARN)
      .def_readwrite("model", &Plant::Config::model, "the linear model")
      .def_readwrite("effects", &Plant::Config::effects, "the effects around it")
      .def_readwrite("log_level", &Plant::Config::log_level, "log verbosity");
  add_copy(config);

  plant
      .def(py::init<const Plant::Config &>(), py::arg("config"),
           "A plant at rest (zero state, zero input). An invalid model is replaced by a "
           "zero-order model with D = 0 (and logged).")
      .def("set_config", &Plant::set_config, py::arg("config"), py::arg("reset_state") = true,
           "Change the model and effects; False (and no change) when either is invalid.")
      .def("get_config", &Plant::get_config, "The active configuration.")
      .def("reset", &Plant::reset,
           "Back to rest: zero state, time 0, no delayed or rate-limited input, the noise "
           "reseeded.")
      .def(
          "set_state", [](Plant &p, const std::vector<float> &values) { p.set_state(values); },
          py::arg("values"), "Set the state; extra values are ignored, missing ones are 0.")
      .def("step", &Plant::step, py::arg("input"), py::arg("dt"), py::arg("disturbance") = 0.0f,
           "Hold the input for dt seconds and advance; returns the measurement at the end of "
           "the step (with noise and quantization).")
      .def("output", &Plant::output, "The true output y = C x + D u (no sensor effects).")
      .def("measurement", &Plant::measurement, "The measurement step() last returned.")
      .def("applied_input", &Plant::applied_input,
           "The input that reached the linear model on the last step (after the actuator "
           "effects and the delay, without the disturbance).")
      .def("state", &Plant::state, "The state at the end of the last step.")
      .def("time", &Plant::time, "Simulated time since the last reset(), s.");
}

// --- adrc -------------------------------------------------------------------

/// The methods every ADRC controller has.
template <typename A> void add_adrc_common(py::class_<A, espp::BaseComponent> &c) {
  c.def(py::init<const typename A::Config &>(), py::arg("config"))
      .def("set_config", &A::set_config, py::arg("config"), py::arg("reset_state") = true,
           "Change the configuration (and clear the state unless reset_state is False).")
      .def("get_state", &A::get_state, "The observer and controller state.")
      .def("get_config", &A::get_config, "The configuration.");
}

/// update(reference, measurement, dt) and __call__ for a first-order controller.
template <typename A> void add_first_order(py::class_<A, espp::BaseComponent> &c) {
  add_adrc_common(c);
  c.def("clear", &A::clear, py::arg("measurement") = 0.0f,
        "Reset the observer to a measurement, with no disturbance estimate.")
      .def("update", &A::update, py::arg("reference"), py::arg("measurement"), py::arg("dt"),
           "Advance by dt seconds; returns the (clamped) output.")
      .def("__call__", &A::operator(), py::arg("reference"), py::arg("measurement"), py::arg("dt"),
           "update().");
}

/// update() with and without a reference rate, and __call__, for a second-order controller.
template <typename A> void add_second_order(py::class_<A, espp::BaseComponent> &c) {
  add_adrc_common(c);
  c.def("clear", &A::clear, py::arg("measurement") = 0.0f, py::arg("measurement_rate") = 0.0f,
        "Reset the observer to a measurement and its rate, with no disturbance estimate.")
      .def("update", py::overload_cast<float, float, float, float>(&A::update),
           py::arg("reference"), py::arg("reference_rate"), py::arg("measurement"), py::arg("dt"),
           "Advance by dt seconds toward a reference moving at reference_rate.")
      .def("update", py::overload_cast<float, float, float>(&A::update), py::arg("reference"),
           py::arg("measurement"), py::arg("dt"),
           "Advance by dt seconds toward a reference (its rate taken as 0).")
      .def("__call__", &A::operator(), py::arg("reference"), py::arg("measurement"), py::arg("dt"),
           "update(reference, measurement, dt).");
}

void bind_adrc(py::module &m) {
  using espp::HanAdrcFirstOrder;
  using espp::HanAdrcSecondOrder;
  using espp::HanTrackingDifferentiator;
  using espp::LinearAdrcFirstOrder;
  using espp::LinearAdrcSecondOrder;

  // --- Han tracking differentiator
  py::class_<HanTrackingDifferentiator, espp::BaseComponent> td(
      m, "HanTrackingDifferentiator",
      "Han tracking differentiator: smooths a reference and estimates its rate.");
  using TdConfig = HanTrackingDifferentiator::Config;
  py::class_<TdConfig> td_config(td, "Config", "Configuration of the tracking differentiator.");
  td_config
      .def(py::init([](float tracking_bandwidth, float filter_factor, Verbosity log_level) {
             return TdConfig{tracking_bandwidth, filter_factor, log_level};
           }),
           py::kw_only(), py::arg("tracking_bandwidth"), py::arg("filter_factor") = 5.0f,
           py::arg("log_level") = Verbosity::WARN)
      .def_readwrite("tracking_bandwidth", &TdConfig::tracking_bandwidth,
                     "tracking aggressiveness, r")
      .def_readwrite("filter_factor", &TdConfig::filter_factor, "multiplier of dt for h0")
      .def_readwrite("log_level", &TdConfig::log_level, "log verbosity");
  add_copy(td_config);
  using TdState = HanTrackingDifferentiator::State;
  py::class_<TdState> td_state(td, "State", "State of the tracking differentiator.");
  td_state.def(py::init<>())
      .def_readwrite("position", &TdState::position, "smoothed reference")
      .def_readwrite("rate", &TdState::rate, "its estimated rate")
      .def("__repr__", [](const TdState &s) {
        return fmt::format("HanTrackingDifferentiator.State(position={}, rate={})", s.position,
                           s.rate);
      });
  add_copy(td_state);
  td.def(py::init<const TdConfig &>(), py::arg("config"))
      .def("set_config", &HanTrackingDifferentiator::set_config, py::arg("config"),
           py::arg("reset_state") = true, "Change the configuration.")
      .def("clear", &HanTrackingDifferentiator::clear, py::arg("value") = 0.0f,
           "Reset to a value at rest.")
      .def("update", &HanTrackingDifferentiator::update, py::arg("target"), py::arg("dt"),
           "Advance toward a target by dt seconds; returns the state.")
      .def("get_state", &HanTrackingDifferentiator::get_state, "The state.")
      .def("get_config", &HanTrackingDifferentiator::get_config, "The configuration.");

  // --- linear first order
  {
    py::class_<LinearAdrcFirstOrder, espp::BaseComponent> c(
        m, "LinearAdrcFirstOrder",
        "First-order linear ADRC: a linear extended state observer estimates the output and "
        "the total disturbance, and a proportional law cancels the disturbance.");
    using Config = LinearAdrcFirstOrder::Config;
    py::class_<Config> config(c, "Config", "Configuration of a LinearAdrcFirstOrder.");
    config
        .def(py::init([](float b0, float controller_bandwidth, float observer_bandwidth,
                         float output_min, float output_max, Verbosity log_level) {
               return Config{b0,         controller_bandwidth, observer_bandwidth,
                             output_min, output_max,           log_level};
             }),
             py::kw_only(), py::arg("b0"), py::arg("controller_bandwidth"),
             py::arg("observer_bandwidth"), py::arg("output_min"), py::arg("output_max"),
             py::arg("log_level") = Verbosity::WARN)
        .def_readwrite("b0", &Config::b0, "estimated plant input gain")
        .def_readwrite("controller_bandwidth", &Config::controller_bandwidth, "rad/s")
        .def_readwrite("observer_bandwidth", &Config::observer_bandwidth, "rad/s")
        .def_readwrite("output_min", &Config::output_min, "output lower limit")
        .def_readwrite("output_max", &Config::output_max, "output upper limit")
        .def_readwrite("log_level", &Config::log_level, "log verbosity");
    add_copy(config);
    using State = LinearAdrcFirstOrder::State;
    py::class_<State> state(c, "State", "Observer and controller state.");
    state.def(py::init<>())
        .def_readwrite("measurement", &State::measurement, "last measurement")
        .def_readwrite("reference", &State::reference, "last reference")
        .def_readwrite("z1", &State::z1, "output estimate")
        .def_readwrite("z2", &State::z2, "total disturbance estimate")
        .def_readwrite("output", &State::output, "last output");
    add_copy(state);
    add_first_order(c);
  }

  // --- linear second order
  {
    py::class_<LinearAdrcSecondOrder, espp::BaseComponent> c(
        m, "LinearAdrcSecondOrder",
        "Second-order linear ADRC: a linear extended state observer estimates the output, its "
        "rate and the total disturbance, and a PD law cancels the disturbance.");
    using Config = LinearAdrcSecondOrder::Config;
    py::class_<Config> config(c, "Config", "Configuration of a LinearAdrcSecondOrder.");
    config
        .def(py::init([](float b0, float controller_bandwidth, float observer_bandwidth,
                         float output_min, float output_max, Verbosity log_level) {
               return Config{b0,         controller_bandwidth, observer_bandwidth,
                             output_min, output_max,           log_level};
             }),
             py::kw_only(), py::arg("b0"), py::arg("controller_bandwidth"),
             py::arg("observer_bandwidth"), py::arg("output_min"), py::arg("output_max"),
             py::arg("log_level") = Verbosity::WARN)
        .def_readwrite("b0", &Config::b0, "estimated plant input gain")
        .def_readwrite("controller_bandwidth", &Config::controller_bandwidth, "rad/s")
        .def_readwrite("observer_bandwidth", &Config::observer_bandwidth, "rad/s")
        .def_readwrite("output_min", &Config::output_min, "output lower limit")
        .def_readwrite("output_max", &Config::output_max, "output upper limit")
        .def_readwrite("log_level", &Config::log_level, "log verbosity");
    add_copy(config);
    using State = LinearAdrcSecondOrder::State;
    py::class_<State> state(c, "State", "Observer and controller state.");
    state.def(py::init<>())
        .def_readwrite("measurement", &State::measurement, "last measurement")
        .def_readwrite("reference", &State::reference, "last reference")
        .def_readwrite("reference_rate", &State::reference_rate, "last reference rate")
        .def_readwrite("z1", &State::z1, "output estimate")
        .def_readwrite("z2", &State::z2, "rate estimate")
        .def_readwrite("z3", &State::z3, "total disturbance estimate")
        .def_readwrite("output", &State::output, "last output");
    add_copy(state);
    add_second_order(c);
  }

  // --- Han first order
  {
    py::class_<HanAdrcFirstOrder, espp::BaseComponent> c(
        m, "HanAdrcFirstOrder",
        "First-order Han (nonlinear) ADRC: a tracking differentiator, a nonlinear (fal) "
        "observer and a nonlinear feedback law.");
    using Config = HanAdrcFirstOrder::Config;
    const TdConfig default_td = Config{}.tracking_config;
    py::class_<Config> config(c, "Config", "Configuration of a HanAdrcFirstOrder.");
    config
        .def(py::init([](float b0, float controller_gain, float observer_bandwidth,
                         float output_min, float output_max, float observer_alpha,
                         float controller_alpha, float fal_delta, bool use_tracking_differentiator,
                         const TdConfig &tracking_config, Verbosity log_level) {
               return Config{.b0 = b0,
                             .controller_gain = controller_gain,
                             .observer_bandwidth = observer_bandwidth,
                             .observer_alpha = observer_alpha,
                             .controller_alpha = controller_alpha,
                             .fal_delta = fal_delta,
                             .use_tracking_differentiator = use_tracking_differentiator,
                             .tracking_config = tracking_config,
                             .output_min = output_min,
                             .output_max = output_max,
                             .log_level = log_level};
             }),
             py::kw_only(), py::arg("b0"), py::arg("controller_gain"),
             py::arg("observer_bandwidth"), py::arg("output_min"), py::arg("output_max"),
             py::arg("observer_alpha") = 0.5f, py::arg("controller_alpha") = 0.8f,
             py::arg("fal_delta") = 0.01f, py::arg("use_tracking_differentiator") = true,
             py::arg("tracking_config") = default_td, py::arg("log_level") = Verbosity::WARN)
        .def_readwrite("b0", &Config::b0, "estimated plant input gain")
        .def_readwrite("controller_gain", &Config::controller_gain, "nonlinear feedback gain")
        .def_readwrite("observer_bandwidth", &Config::observer_bandwidth, "rad/s")
        .def_readwrite("observer_alpha", &Config::observer_alpha,
                       "fal() exponent of the observer's disturbance state")
        .def_readwrite("controller_alpha", &Config::controller_alpha,
                       "fal() exponent of the feedback")
        .def_readwrite("fal_delta", &Config::fal_delta, "fal()'s linear region half-width")
        .def_readwrite("use_tracking_differentiator", &Config::use_tracking_differentiator,
                       "smooth the reference through the tracking differentiator")
        .def_readwrite("tracking_config", &Config::tracking_config,
                       "the tracking differentiator's configuration")
        .def_readwrite("output_min", &Config::output_min, "output lower limit")
        .def_readwrite("output_max", &Config::output_max, "output upper limit")
        .def_readwrite("log_level", &Config::log_level, "log verbosity");
    add_copy(config);
    using State = HanAdrcFirstOrder::State;
    py::class_<State> state(c, "State", "Observer and controller state.");
    state.def(py::init<>())
        .def_readwrite("measurement", &State::measurement, "last measurement")
        .def_readwrite("reference", &State::reference, "last reference")
        .def_readwrite("td_reference", &State::td_reference, "smoothed reference")
        .def_readwrite("z1", &State::z1, "output estimate")
        .def_readwrite("z2", &State::z2, "total disturbance estimate")
        .def_readwrite("output", &State::output, "last output");
    add_copy(state);
    add_first_order(c);
    c.def("get_tracking_state", &HanAdrcFirstOrder::get_tracking_state,
          "The tracking differentiator's state.");
  }

  // --- Han second order
  {
    py::class_<HanAdrcSecondOrder, espp::BaseComponent> c(
        m, "HanAdrcSecondOrder",
        "Second-order Han (nonlinear) ADRC: a tracking differentiator, a nonlinear (fal) "
        "observer and a nonlinear PD feedback law.");
    using Config = HanAdrcSecondOrder::Config;
    const TdConfig default_td = Config{}.tracking_config;
    py::class_<Config> config(c, "Config", "Configuration of a HanAdrcSecondOrder.");
    config
        .def(py::init([](float b0, float position_gain, float rate_gain, float observer_bandwidth,
                         float output_min, float output_max, float observer_alpha1,
                         float observer_alpha2, float controller_alpha1, float controller_alpha2,
                         float fal_delta, bool use_tracking_differentiator,
                         const TdConfig &tracking_config, Verbosity log_level) {
               return Config{.b0 = b0,
                             .position_gain = position_gain,
                             .rate_gain = rate_gain,
                             .observer_bandwidth = observer_bandwidth,
                             .observer_alpha1 = observer_alpha1,
                             .observer_alpha2 = observer_alpha2,
                             .controller_alpha1 = controller_alpha1,
                             .controller_alpha2 = controller_alpha2,
                             .fal_delta = fal_delta,
                             .use_tracking_differentiator = use_tracking_differentiator,
                             .tracking_config = tracking_config,
                             .output_min = output_min,
                             .output_max = output_max,
                             .log_level = log_level};
             }),
             py::kw_only(), py::arg("b0"), py::arg("position_gain"), py::arg("rate_gain"),
             py::arg("observer_bandwidth"), py::arg("output_min"), py::arg("output_max"),
             py::arg("observer_alpha1") = 0.5f, py::arg("observer_alpha2") = 0.25f,
             py::arg("controller_alpha1") = 0.8f, py::arg("controller_alpha2") = 1.5f,
             py::arg("fal_delta") = 0.01f, py::arg("use_tracking_differentiator") = true,
             py::arg("tracking_config") = default_td, py::arg("log_level") = Verbosity::WARN)
        .def_readwrite("b0", &Config::b0, "estimated plant input gain")
        .def_readwrite("position_gain", &Config::position_gain, "position error gain")
        .def_readwrite("rate_gain", &Config::rate_gain, "rate error gain")
        .def_readwrite("observer_bandwidth", &Config::observer_bandwidth, "rad/s")
        .def_readwrite("observer_alpha1", &Config::observer_alpha1,
                       "fal() exponent of the observer's rate state")
        .def_readwrite("observer_alpha2", &Config::observer_alpha2,
                       "fal() exponent of the observer's disturbance state")
        .def_readwrite("controller_alpha1", &Config::controller_alpha1,
                       "fal() exponent of the position error")
        .def_readwrite("controller_alpha2", &Config::controller_alpha2,
                       "fal() exponent of the rate error")
        .def_readwrite("fal_delta", &Config::fal_delta, "fal()'s linear region half-width")
        .def_readwrite("use_tracking_differentiator", &Config::use_tracking_differentiator,
                       "smooth the reference through the tracking differentiator")
        .def_readwrite("tracking_config", &Config::tracking_config,
                       "the tracking differentiator's configuration")
        .def_readwrite("output_min", &Config::output_min, "output lower limit")
        .def_readwrite("output_max", &Config::output_max, "output upper limit")
        .def_readwrite("log_level", &Config::log_level, "log verbosity");
    add_copy(config);
    using State = HanAdrcSecondOrder::State;
    py::class_<State> state(c, "State", "Observer and controller state.");
    state.def(py::init<>())
        .def_readwrite("measurement", &State::measurement, "last measurement")
        .def_readwrite("reference", &State::reference, "last reference")
        .def_readwrite("td_reference", &State::td_reference, "smoothed reference")
        .def_readwrite("td_reference_rate", &State::td_reference_rate, "its rate")
        .def_readwrite("z1", &State::z1, "output estimate")
        .def_readwrite("z2", &State::z2, "rate estimate")
        .def_readwrite("z3", &State::z3, "total disturbance estimate")
        .def_readwrite("output", &State::output, "last output");
    add_copy(state);
    add_second_order(c);
    c.def("get_tracking_state", &HanAdrcSecondOrder::get_tracking_state,
          "The tracking differentiator's state.");
  }
}

// --- control_loop -----------------------------------------------------------

std::string sample_repr(const char *name, const espp::ControlLoop::Sample &s) {
  return fmt::format("{}(time={}, reference={}, measurement={}, output={}, error={})", name, s.time,
                     s.reference, s.measurement, s.output, s.error);
}

void bind_control_loop(py::module &m) {
  using espp::ControlLoop;
  py::class_<ControlLoop, espp::BaseComponent> loop(
      m, "ControlLoop",
      "One SISO control loop: a reference generator, a controller (PID, first- or second-order "
      "linear ADRC, or open loop) and the plant it controls, a simulated Plant or real "
      "hardware through measure / actuate callbacks. Call step() once per period; the loop has "
      "its own clock, so a simulated run is deterministic.");

  py::enum_<ControlLoop::ControllerType>(loop, "ControllerType", "The controller closing the loop.")
      .value("open_loop", ControlLoop::ControllerType::OpenLoop,
             "no feedback: the output is the reference")
      .value("pid", ControlLoop::ControllerType::Pid, "espp.Pid")
      .value("adrc_first_order", ControlLoop::ControllerType::AdrcFirstOrder,
             "espp.LinearAdrcFirstOrder")
      .value("adrc_second_order", ControlLoop::ControllerType::AdrcSecondOrder,
             "espp.LinearAdrcSecondOrder");

  py::enum_<ControlLoop::Waveform>(loop, "Waveform", "The reference waveform.")
      .value("constant", ControlLoop::Waveform::Constant, "offset")
      .value("step", ControlLoop::Waveform::Step, "offset, then offset + amplitude after delay")
      .value("square", ControlLoop::Waveform::Square,
             "after delay: offset + amplitude for half a period, then offset")
      .value("sine", ControlLoop::Waveform::Sine,
             "after delay: offset + amplitude sin(2 pi t / period)")
      .value("triangle", ControlLoop::Waveform::Triangle,
             "after delay: offset up to offset + amplitude and back, each period");

  using PidParams = ControlLoop::PidParams;
  const PidParams dp{};
  py::class_<PidParams> pid(loop, "PidParams", "PID gains and limits (espp.Pid.Config).");
  pid.def(py::init([](float kp, float ki, float kd, float integrator_min, float integrator_max,
                      float output_min, float output_max) {
            return PidParams{kp, ki, kd, integrator_min, integrator_max, output_min, output_max};
          }),
          py::kw_only(), py::arg("kp") = dp.kp, py::arg("ki") = dp.ki, py::arg("kd") = dp.kd,
          py::arg("integrator_min") = dp.integrator_min,
          py::arg("integrator_max") = dp.integrator_max, py::arg("output_min") = dp.output_min,
          py::arg("output_max") = dp.output_max)
      .def_readwrite("kp", &PidParams::kp, "proportional gain")
      .def_readwrite("ki", &PidParams::ki, "integral gain (per second)")
      .def_readwrite("kd", &PidParams::kd, "derivative gain (seconds)")
      .def_readwrite("integrator_min", &PidParams::integrator_min, "integrator lower bound")
      .def_readwrite("integrator_max", &PidParams::integrator_max, "integrator upper bound")
      .def_readwrite("output_min", &PidParams::output_min, "output lower limit")
      .def_readwrite("output_max", &PidParams::output_max, "output upper limit")
      .def("is_valid", &PidParams::is_valid,
           "All finite, integrator_min <= integrator_max and output_min < output_max.")
      .def(py::self == py::self)
      .def(py::self != py::self);
  add_copy(pid);

  using AdrcParams = ControlLoop::AdrcParams;
  const AdrcParams da{};
  py::class_<AdrcParams> adrc(loop, "AdrcParams",
                              "Linear ADRC parameters (espp.LinearAdrcFirstOrder / "
                              "SecondOrder.Config).");
  adrc.def(
          py::init([](float b0, float controller_bandwidth, float observer_bandwidth,
                      float output_min, float output_max) {
            return AdrcParams{b0, controller_bandwidth, observer_bandwidth, output_min, output_max};
          }),
          py::kw_only(), py::arg("b0") = da.b0,
          py::arg("controller_bandwidth") = da.controller_bandwidth,
          py::arg("observer_bandwidth") = da.observer_bandwidth,
          py::arg("output_min") = da.output_min, py::arg("output_max") = da.output_max)
      .def_readwrite("b0", &AdrcParams::b0, "estimated plant input gain (not 0)")
      .def_readwrite("controller_bandwidth", &AdrcParams::controller_bandwidth,
                     "closed-loop bandwidth, rad/s (> 0)")
      .def_readwrite("observer_bandwidth", &AdrcParams::observer_bandwidth,
                     "observer bandwidth, rad/s (> 0)")
      .def_readwrite("output_min", &AdrcParams::output_min, "output lower limit")
      .def_readwrite("output_max", &AdrcParams::output_max, "output upper limit")
      .def("is_valid", &AdrcParams::is_valid,
           "All finite, b0 != 0, both bandwidths > 0 and output_min < output_max.")
      .def(py::self == py::self)
      .def(py::self != py::self);
  add_copy(adrc);

  using ControllerConfig = ControlLoop::ControllerConfig;
  const ControllerConfig dc{};
  py::class_<ControllerConfig> controller(
      loop, "ControllerConfig",
      "The controller in use and the parameters of every type (switching keeps each one's "
      "tuning).");
  controller
      .def(py::init([](ControlLoop::ControllerType type, const PidParams &pid,
                       const AdrcParams &adrc_first_order, const AdrcParams &adrc_second_order) {
             return ControllerConfig{type, pid, adrc_first_order, adrc_second_order};
           }),
           py::kw_only(), py::arg("type") = dc.type, py::arg("pid") = dc.pid,
           py::arg("adrc_first_order") = dc.adrc_first_order,
           py::arg("adrc_second_order") = dc.adrc_second_order)
      .def_readwrite("type", &ControllerConfig::type, "the controller in use")
      .def_readwrite("pid", &ControllerConfig::pid, "used by ControllerType.pid")
      .def_readwrite("adrc_first_order", &ControllerConfig::adrc_first_order,
                     "used by ControllerType.adrc_first_order")
      .def_readwrite("adrc_second_order", &ControllerConfig::adrc_second_order,
                     "used by ControllerType.adrc_second_order")
      .def("is_valid", &ControllerConfig::is_valid,
           "The type is known and the parameters of the type in use are valid.")
      .def(py::self == py::self)
      .def(py::self != py::self);
  add_copy(controller);

  using Reference = ControlLoop::Reference;
  const Reference dr{};
  py::class_<Reference> reference(
      loop, "Reference",
      "The reference generator: a waveform in time since the reference was set.");
  reference
      .def(py::init([](ControlLoop::Waveform waveform, float offset, float amplitude, float period,
                       float delay) {
             return Reference{waveform, offset, amplitude, period, delay};
           }),
           py::kw_only(), py::arg("waveform") = dr.waveform, py::arg("offset") = dr.offset,
           py::arg("amplitude") = dr.amplitude, py::arg("period") = dr.period,
           py::arg("delay") = dr.delay)
      .def_readwrite("waveform", &Reference::waveform, "the shape")
      .def_readwrite("offset", &Reference::offset, "the value before delay, and the base")
      .def_readwrite("amplitude", &Reference::amplitude, "the waveform's height")
      .def_readwrite("period", &Reference::period, "s (square, sine, triangle; > 0)")
      .def_readwrite("delay", &Reference::delay, "s from being set to the waveform's start")
      .def("is_valid", &Reference::is_valid,
           "All finite, a known waveform, period > 0 and delay >= 0.")
      .def("value_at", &Reference::value_at, py::arg("t"),
           "The reference t seconds after it was set.")
      .def(py::self == py::self)
      .def(py::self != py::self);
  add_copy(reference);

  using Signal = ControlLoop::Signal;
  py::class_<Signal> signal(loop, "Signal", "The name and unit of a plant signal, for displays.");
  signal
      .def(py::init([](std::string name, std::string unit) {
             return Signal{std::move(name), std::move(unit)};
           }),
           py::arg("name") = std::string{}, py::arg("unit") = std::string{})
      .def_readwrite("name", &Signal::name, "e.g. 'speed'")
      .def_readwrite("unit", &Signal::unit, "e.g. 'rad/s'")
      .def("__eq__",
           [](const Signal &a, const Signal &b) { return a.name == b.name && a.unit == b.unit; })
      .def("__repr__", [](const Signal &s) {
        return fmt::format("ControlLoop.Signal(name='{}', unit='{}')", s.name, s.unit);
      });
  add_copy(signal);

  using Sample = ControlLoop::Sample;
  py::class_<Sample> sample(loop, "Sample", "Every signal of the loop at the end of one step.");
  sample.def(py::init<>())
      .def_readonly("time", &Sample::time, "loop time at the end of the step, s")
      .def_readonly("reference", &Sample::reference, "the reference during the step")
      .def_readonly("measurement", &Sample::measurement, "the plant's (measured) output")
      .def_readonly("output", &Sample::output, "the controller output applied during the step")
      .def_readonly("error", &Sample::error, "reference - the measurement the controller used")
      .def_readonly("terms", &Sample::terms,
                    "the controller's internals: PID p, i, d terms; first-order ADRC z1, z2, 0; "
                    "second-order ADRC z1, z2, z3; open loop 0, 0, 0")
      .def_readonly("plant_output", &Sample::plant_output,
                    "simulated: the true output (no sensor effects); else the measurement")
      .def_readonly("disturbance", &Sample::disturbance,
                    "simulated: the disturbance on the plant input; else 0")
      .def("__repr__", [](const Sample &s) { return sample_repr("ControlLoop.Sample", s); });
  add_copy(sample);

  using Config = ControlLoop::Config;
  const Config d{};
  py::class_<Config> config(loop, "Config", "Configuration of a ControlLoop.");
  config
      .def(
          py::init([](float period, const ControllerConfig &controller, const Reference &reference,
                      const espp::Plant::Config &plant, ControlLoop::measure_fn measure,
                      ControlLoop::actuate_fn actuate, const Signal &input, const Signal &output,
                      bool start_running, Verbosity log_level) {
            return Config{
                period, controller, reference,     plant,    std::move(measure), std::move(actuate),
                input,  output,     start_running, log_level};
          }),
          py::kw_only(), py::arg("period") = d.period, py::arg("controller") = d.controller,
          py::arg("reference") = d.reference, py::arg("plant") = d.plant,
          py::arg("measure") = py::none(), py::arg("actuate") = py::none(),
          py::arg("input") = d.input, py::arg("output") = d.output,
          py::arg("start_running") = d.start_running, py::arg("log_level") = d.log_level)
      .def_readwrite("period", &Config::period, "control period, s (> 0)")
      .def_readwrite("controller", &Config::controller, "the controller and every type's tuning")
      .def_readwrite("reference", &Config::reference, "the reference generator")
      .def_readwrite("plant", &Config::plant,
                     "the simulated plant, used unless both measure and actuate are set")
      .def_readwrite("measure", &Config::measure,
                     "real hardware: () -> float, read the measurement (with actuate)")
      .def_readwrite("actuate", &Config::actuate,
                     "real hardware: (output: float) -> None, apply the output (with measure)")
      .def_readwrite("input", &Config::input, "the plant input's name and unit")
      .def_readwrite("output", &Config::output, "the plant output's name and unit")
      .def_readwrite("start_running", &Config::start_running,
                     "run from construction (else wait for set_running(True))")
      .def_readwrite("log_level", &Config::log_level, "log verbosity");
  add_copy(config);

  loop.def(py::init<const Config &>(), py::arg("config"),
           "Create the loop; invalid parts of the configuration are replaced by the defaults "
           "(and logged).")
      .def("simulated", &ControlLoop::simulated,
           "Whether the plant is simulated (no measure / actuate callbacks).")
      .def("period", &ControlLoop::period, "The control period, s.")
      .def("input_signal", &ControlLoop::input_signal, "The plant input's name and unit.")
      .def("output_signal", &ControlLoop::output_signal, "The plant output's name and unit.")
      .def("set_signals", &ControlLoop::set_signals, py::arg("input"), py::arg("output"),
           "Rename the plant's signals.")
      .def("step", &ControlLoop::step,
           "Advance one period (a no-op while stopped); returns the loop's signals at the end "
           "of the step.")
      .def("last_sample", &ControlLoop::last_sample, "The sample the last step() returned.")
      .def("time", &ControlLoop::time, "Loop time since the last reset, s.")
      .def("set_controller", &ControlLoop::set_controller, py::arg("config"),
           "Change the controller; False (and no change) when the configuration is invalid.")
      .def("controller", &ControlLoop::controller, "The controller configuration.")
      .def("set_reference", &ControlLoop::set_reference, py::arg("reference"),
           "Change the reference (it starts now); False (and no change) when it is invalid.")
      .def("reference", &ControlLoop::reference, "The reference.")
      .def("set_plant", &ControlLoop::set_plant, py::arg("config"),
           "Replace the simulated plant (it starts at rest); False for real hardware or an "
           "invalid configuration.")
      .def("plant", &ControlLoop::plant,
           "The simulated plant's configuration (None for real hardware).")
      .def("set_disturbance", &ControlLoop::set_disturbance, py::arg("disturbance"),
           "Set the disturbance on the simulated plant's input; False for real hardware or a "
           "non-finite value.")
      .def("disturbance", &ControlLoop::disturbance, "The disturbance on the plant's input.")
      .def("set_running", &ControlLoop::set_running, py::arg("running"),
           "Run or stop the loop (stopping real hardware applies an output of 0 once).")
      .def("running", &ControlLoop::running, "Whether the loop is running.")
      .def("reset", &ControlLoop::reset,
           "Back to time 0: the controllers cleared, the simulated plant at rest and the "
           "reference restarted (the configurations are kept).");
}

void bind_differential_drive(py::module &m) {
  using espp::ControlLoop;
  using espp::DifferentialDrive;
  py::class_<DifferentialDrive, espp::BaseComponent> drive(
      m, "DifferentialDrive",
      "A differential-drive base: a joystick-style target through a TrajectoryPlanner, a speed "
      "loop per wheel (two ControlLoops, simulated or real), then the measured wheel speeds back "
      "to the chassis' velocity and pose. Call step() once per period; it has its own clock, so "
      "a simulated run is deterministic.");

  using Geometry = DifferentialDrive::Geometry;
  const Geometry dg{};
  py::class_<Geometry> geometry(drive, "Geometry", "The base's geometry.");
  geometry
      .def(py::init([](float wheel_radius, float track_width) {
             return Geometry{wheel_radius, track_width};
           }),
           py::kw_only(), py::arg("wheel_radius") = dg.wheel_radius,
           py::arg("track_width") = dg.track_width)
      .def_readwrite("wheel_radius", &Geometry::wheel_radius, "m (> 0)")
      .def_readwrite("track_width", &Geometry::track_width,
                     "distance between the wheels' contact points, m (> 0)")
      .def("is_valid", &Geometry::is_valid, "Both finite and > 0.")
      .def("kinematics", &Geometry::kinematics,
           "The DiffDriveKinematics.Config of a base with this geometry, at its wheels.")
      .def(py::self == py::self)
      .def(py::self != py::self)
      .def("__repr__", [](const Geometry &g) {
        return fmt::format("DifferentialDrive.Geometry(wheel_radius={}, track_width={})",
                           g.wheel_radius, g.track_width);
      });
  add_copy(geometry);

  using Sample = DifferentialDrive::Sample;
  py::class_<Sample> sample(drive, "Sample", "Every signal of the base at the end of one step.");
  sample.def(py::init<>())
      .def_readonly("time", &Sample::time, "s")
      .def_readonly("target_linear", &Sample::target_linear,
                    "the planner's target speed, m/s (the stick times the limit)")
      .def_readonly("target_angular", &Sample::target_angular,
                    "the planner's target turn rate, rad/s")
      .def_readonly("planned_linear", &Sample::planned_linear, "the planner's output, m/s")
      .def_readonly("planned_angular", &Sample::planned_angular, "the planner's output, rad/s")
      .def_readonly("linear", &Sample::linear, "from the measured wheel speeds, m/s")
      .def_readonly("angular", &Sample::angular, "from the measured wheel speeds, rad/s")
      .def_readonly("left", &Sample::left, "the left wheel loop (rad/s)")
      .def_readonly("right", &Sample::right, "the right wheel loop (rad/s)")
      .def_readonly("x", &Sample::x, "pose, m")
      .def_readonly("y", &Sample::y, "pose, m")
      .def_readonly("heading", &Sample::heading, "pose, rad, wrapped to [-pi, pi]")
      .def("__repr__", [](const Sample &s) {
        return fmt::format("DifferentialDrive.Sample(time={}, linear={}, angular={}, x={}, y={}, "
                           "heading={})",
                           s.time, s.linear, s.angular, s.x, s.y, s.heading);
      });
  add_copy(sample);

  using Config = DifferentialDrive::Config;
  const Config d{};
  py::class_<Config> config(drive, "Config", "Configuration of a DifferentialDrive.");
  config
      .def(py::init([](float period, const espp::TrajectoryPlanner::Config &planner,
                       const ControlLoop::Config &wheel, const Geometry &geometry,
                       ControlLoop::measure_fn left_measure, ControlLoop::actuate_fn left_actuate,
                       ControlLoop::measure_fn right_measure, ControlLoop::actuate_fn right_actuate,
                       Verbosity log_level) {
             return Config{period,
                           planner,
                           wheel,
                           geometry,
                           std::move(left_measure),
                           std::move(left_actuate),
                           std::move(right_measure),
                           std::move(right_actuate),
                           log_level};
           }),
           py::kw_only(), py::arg("period") = d.period, py::arg("planner") = d.planner,
           py::arg("wheel") = d.wheel, py::arg("geometry") = d.geometry,
           py::arg("left_measure") = py::none(), py::arg("left_actuate") = py::none(),
           py::arg("right_measure") = py::none(), py::arg("right_actuate") = py::none(),
           py::arg("log_level") = d.log_level)
      .def_readwrite("period", &Config::period, "wheel loop period, s (> 0)")
      .def_readwrite("planner", &Config::planner,
                     "the planner (limits, profiles, planning period); it always runs in manual "
                     "mode here (auto_start and output_callback are ignored)")
      .def_readwrite("wheel", &Config::wheel,
                     "each wheel's loop: controller and simulated motor (rad/s); its period, "
                     "reference and callbacks are set by the drive")
      .def_readwrite("geometry", &Config::geometry, "wheel radius and track width")
      .def_readwrite("left_measure", &Config::left_measure,
                     "real left wheel: () -> speed, rad/s (with left_actuate)")
      .def_readwrite("left_actuate", &Config::left_actuate,
                     "real left wheel: (output: float) -> None")
      .def_readwrite("right_measure", &Config::right_measure,
                     "real right wheel: () -> speed, rad/s (with right_actuate)")
      .def_readwrite("right_actuate", &Config::right_actuate,
                     "real right wheel: (output: float) -> None")
      .def_readwrite("log_level", &Config::log_level, "log verbosity");
  add_copy(config);

  drive
      .def(py::init<const Config &>(), py::arg("config"),
           "The base at rest at the origin, heading along +x.")
      .def("simulated", &DifferentialDrive::simulated, "Whether the wheels are simulated.")
      .def("period", &DifferentialDrive::period, "The wheel loop period, s.")
      .def("step", &DifferentialDrive::step,
           "Advance one period; returns every signal at the end of the step.")
      .def("last_sample", &DifferentialDrive::last_sample, "The sample the last step() returned.")
      .def("time", &DifferentialDrive::time, "Time since the last reset, s.")
      .def("set_target", &DifferentialDrive::set_target, py::arg("linear"), py::arg("angular"),
           "Set the target, linear and angular in [-1, 1] (a joystick; clamped); False for "
           "non-finite values.")
      .def("target", &DifferentialDrive::target, "The target, (linear, angular) in [-1, 1].")
      .def("set_planner", &DifferentialDrive::set_planner, py::arg("config"),
           "Change the planner's limits (the planning period must be at least one wheel "
           "period); False (and no change) when refused.")
      .def("planner", &DifferentialDrive::planner, "The planner's configuration.")
      .def("set_wheel_controller", &DifferentialDrive::set_wheel_controller, py::arg("config"),
           "Both wheels' controller; False (and no change) when invalid.")
      .def("wheel_controller", &DifferentialDrive::wheel_controller,
           "The wheels' controller configuration.")
      .def("set_wheel_plant", &DifferentialDrive::set_wheel_plant, py::arg("config"),
           "Both wheels' simulated motor (they restart at rest); False for real wheels or an "
           "invalid plant.")
      .def("wheel_plant", &DifferentialDrive::wheel_plant,
           "The wheels' simulated motor (None for real wheels).")
      .def("set_wheel_signals", &DifferentialDrive::set_wheel_signals, py::arg("input"),
           py::arg("output"), "Rename the wheel loops' signals.")
      .def("wheel_input_signal", &DifferentialDrive::wheel_input_signal,
           "The wheel motors' input (the controller output).")
      .def("wheel_output_signal", &DifferentialDrive::wheel_output_signal,
           "The wheel motors' output (the wheel speed).")
      .def("set_geometry", &DifferentialDrive::set_geometry, py::arg("geometry"),
           "Change the geometry; False (and no change) when invalid.")
      .def("geometry", &DifferentialDrive::geometry, "The geometry.")
      .def("kinematics", &DifferentialDrive::kinematics,
           "The DiffDriveKinematics the drive converts between the chassis and its wheels with.")
      .def("pose", &DifferentialDrive::pose,
           "The pose (odometry from the measured wheel speeds) since the last reset, as a "
           "Pose2d.")
      .def("set_disturbance", &DifferentialDrive::set_disturbance, py::arg("left"),
           py::arg("right"),
           "Disturbances on the simulated wheel motors' inputs; False for real wheels or "
           "non-finite values.")
      .def("disturbance", &DifferentialDrive::disturbance,
           "The disturbances on the (left, right) wheel motors.")
      .def("set_running", &DifferentialDrive::set_running, py::arg("running"),
           "Run or stop (stopping real wheels zeroes their outputs).")
      .def("running", &DifferentialDrive::running, "Whether the base is running.")
      .def("reset", &DifferentialDrive::reset,
           "Back to the origin at rest: time 0, the target and planner zeroed, the wheels at "
           "rest (the configurations are kept).");
}

} // namespace

void py_init_control(py::module &m) {
  bind_plant(m);
  bind_adrc(m);
  bind_control_loop(m);
  bind_differential_drive(m);
}
