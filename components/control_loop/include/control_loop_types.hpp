#pragma once

// Value types of espp::ControlLoop that its wire protocol
// (control_loop_protocol.hpp) also carries. Standard library only.

#include <cmath>
#include <cstdint>

namespace espp::control_loop {

/// The controller closing the loop.
enum class ControllerType : uint8_t {
  OpenLoop = 0,        ///< no feedback: the output is the reference (identify the plant)
  Pid = 1,             ///< espp::Pid
  AdrcFirstOrder = 2,  ///< espp::LinearAdrcFirstOrder
  AdrcSecondOrder = 3, ///< espp::LinearAdrcSecondOrder
};

/// The highest ControllerType value.
static constexpr uint8_t kMaxControllerType = 3;

/// PID gains and limits (espp::Pid::Config).
struct PidParams {
  float kp{1.0f};              ///< proportional gain
  float ki{0.0f};              ///< integral gain (per second)
  float kd{0.0f};              ///< derivative gain (seconds)
  float integrator_min{-1.0f}; ///< integrator lower bound (output units)
  float integrator_max{1.0f};  ///< integrator upper bound (output units)
  float output_min{-1.0f};     ///< output lower limit
  float output_max{1.0f};      ///< output upper limit

  /// All finite, integrator_min <= integrator_max and output_min < output_max.
  bool is_valid() const {
    return std::isfinite(kp) && std::isfinite(ki) && std::isfinite(kd) &&
           std::isfinite(integrator_min) && std::isfinite(integrator_max) &&
           std::isfinite(output_min) && std::isfinite(output_max) &&
           integrator_min <= integrator_max && output_min < output_max;
  }
  bool operator==(const PidParams &) const = default;
};

/// Linear ADRC parameters (espp::LinearAdrcFirstOrder / SecondOrder::Config).
struct AdrcParams {
  float b0{1.0f};                    ///< estimated plant input gain (not 0)
  float controller_bandwidth{10.0f}; ///< closed-loop bandwidth (rad/s, > 0)
  float observer_bandwidth{40.0f};   ///< extended state observer bandwidth (rad/s, > 0)
  float output_min{-1.0f};           ///< output lower limit
  float output_max{1.0f};            ///< output upper limit

  /// All finite, b0 != 0, both bandwidths > 0 and output_min < output_max.
  bool is_valid() const {
    return std::isfinite(b0) && b0 != 0.0f && std::isfinite(controller_bandwidth) &&
           controller_bandwidth > 0.0f && std::isfinite(observer_bandwidth) &&
           observer_bandwidth > 0.0f && std::isfinite(output_min) && std::isfinite(output_max) &&
           output_min < output_max;
  }
  bool operator==(const AdrcParams &) const = default;
};

/// The controller in use and the parameters of every controller type (so
/// switching between them keeps each one's tuning).
struct ControllerConfig {
  ControllerType type{ControllerType::Pid}; ///< the controller in use
  PidParams pid{};                          ///< used by ControllerType::Pid
  AdrcParams adrc_first_order{};            ///< used by ControllerType::AdrcFirstOrder
  AdrcParams adrc_second_order{};           ///< used by ControllerType::AdrcSecondOrder

  /// The type is known and the parameters of the type in use are valid.
  bool is_valid() const {
    switch (type) {
    case ControllerType::OpenLoop:
      return true;
    case ControllerType::Pid:
      return pid.is_valid();
    case ControllerType::AdrcFirstOrder:
      return adrc_first_order.is_valid();
    case ControllerType::AdrcSecondOrder:
      return adrc_second_order.is_valid();
    }
    return false;
  }
  bool operator==(const ControllerConfig &) const = default;
};

/// The reference (setpoint) waveform.
enum class Waveform : uint8_t {
  Constant = 0, ///< offset
  Step = 1,     ///< offset, then offset + amplitude from `delay` on
  Square = 2,   ///< from `delay` on: offset + amplitude for half a period, then offset
  Sine = 3,     ///< from `delay` on: offset + amplitude sin(2 pi t / period)
  Triangle = 4, ///< from `delay` on: offset up to offset + amplitude and back, each period
};

/// The highest Waveform value.
static constexpr uint8_t kMaxWaveform = 4;

/// The reference generator: a waveform in time since the reference was set
/// (ControlLoop::set_reference restarts it).
struct Reference {
  Waveform waveform{Waveform::Step}; ///< the shape
  float offset{0.0f};                ///< the value before `delay` (and the waveform's base)
  float amplitude{1.0f};             ///< the waveform's height
  float period{2.0f};                ///< seconds (Square, Sine, Triangle; > 0)
  float delay{0.1f};                 ///< seconds from being set to the waveform's start (>= 0)

  /// All finite, a known waveform, period > 0 and delay >= 0.
  bool is_valid() const {
    return static_cast<uint8_t>(waveform) <= kMaxWaveform && std::isfinite(offset) &&
           std::isfinite(amplitude) && std::isfinite(period) && period > 0.0f &&
           std::isfinite(delay) && delay >= 0.0f;
  }

  /// The reference t seconds after it was set. The phase is computed in double so
  /// that a periodic reference stays exact on long runs.
  float value_at(double t) const {
    if (waveform == Waveform::Constant || t < delay)
      return offset;
    const double tw = t - delay;
    const double cycles = tw / period;
    const auto phase = static_cast<float>(cycles - std::floor(cycles)); // [0, 1)
    switch (waveform) {
    case Waveform::Step:
      return offset + amplitude;
    case Waveform::Square:
      return phase < 0.5f ? offset + amplitude : offset;
    case Waveform::Sine:
      return offset + amplitude * std::sin(6.28318530718f * phase);
    case Waveform::Triangle:
      return offset + amplitude * (phase < 0.5f ? 2.0f * phase : 2.0f - 2.0f * phase);
    default:
      return offset;
    }
  }
  bool operator==(const Reference &) const = default;
};

} // namespace espp::control_loop
