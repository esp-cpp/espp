#pragma once

#include <algorithm>
#include <chrono>
#include <cmath>
#include <mutex>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "base_component.hpp"
#include "fast_math.hpp"

namespace espp {

/// @brief State of charge (SoC) of a rechargeable battery pack, estimated from
///        its voltage and, where the board measures it, its current.
///
/// @details A pack's voltage only tells its state of charge at rest. Charging
/// lifts it (the charge current through the pack's resistance, plus
/// polarization that takes minutes to relax), and a load pulls it down. A
/// charger in its constant-voltage stage holds it at the full voltage whatever
/// the charge. So a voltage-only estimate reads 95-100 % for a pack that is
/// much emptier as soon as it starts charging. This class instead combines:
///
/// - **The rest voltage.** The cell's rest (open-circuit) voltage curve at the
///   measured voltage, corrected by the current through the pack's resistance
///   (I x R). The resistance is learned from the voltage step of every
///   current step (a charger switching on or off). At rest (the charger off
///   and no current for Config::rest_time) the estimate is this value.
/// - **Counting.** While current flows, the charge in or out (current x time /
///   capacity) moves the estimate. Meanwhile it is pulled slowly
///   (Config::voltage_correction_time) toward the rest-voltage estimate, so a
///   poor starting point heals instead of persisting. The rest-voltage estimate
///   also bounds it: from above while charging (the voltage still reads high
///   by the polarization), from below while discharging.
/// - **The end of a charge.** 100 % once the charger reports it is done
///   (Reading::charge_complete), or once the current has tapered below
///   Config::full_current_ma at the full voltage. It holds 100 % until a rest
///   reading falls below Config::full_hold_percent, so a full pack does not drop
///   to its relaxed ~95 % the moment charging stops, or until the pack has
///   given up 1 % of its capacity: a device that runs on it never rests, so
///   counting takes over from there. Neither ends a charge while the pack
///   discharges.
/// - **Voltage only** (Reading::current_measured false): the rest curve, or
///   Config::charge_curve while the charger is on.
///
/// Call update() with each reading of the battery, every second or few. The
/// class holds no hardware. Each chemistry preset (BatteryLipo, BatteryLion)
/// supplies its cell curve, and any Config may be customized with other curves
/// (espp::piecewise_linear points: cell volts -> SoC in [0, 1]).
///
/// \section battery_ex1 Battery Example
/// \snippet battery_example.cpp battery example
class Battery : public BaseComponent {
public:
  /// (cell voltage in volts, state of charge in [0, 1]) points, sorted by
  /// voltage; interpolated with espp::piecewise_linear (clamped at the ends)
  using Curve = std::vector<std::pair<float, float>>;

  /// Configuration of the pack and of the estimate
  struct Config {
    std::string name{"Battery"};         ///< Name, for the logger's tag
    size_t num_cells{1};                 ///< Cells in series
    float capacity_mah{1000.0f};         ///< The pack's capacity
    espp::Battery::Curve rest_curve{};   ///< Per cell: rest (open-circuit) voltage -> SoC
    espp::Battery::Curve charge_curve{}; ///< Optional, per cell: voltage while charging -> SoC,
                                         ///< used only when the current is not measured
    float full_cell_voltage{4.2f};       ///< The charger's constant-voltage level, per cell
    float full_current_ma{0.0f};         ///< The charge is complete once the current tapers below
                                         ///< this at the full voltage (0: capacity / 20)
    float full_hold_percent{95.0f};      ///< After a completed charge, 100 % until a rest
                                         ///< reading falls below this (or the pack has
                                         ///< discharged 1 % of its capacity)
    float internal_resistance_ohm{0.1f}; ///< The pack's (cells, protection, wiring), for the
                                         ///< I x R correction, until a current step measures it
    float resistance_learn_rate{0.25f};  ///< How far each measured step moves the resistance
                                         ///< (0: keep internal_resistance_ohm)
    float charge_efficiency{0.99f};      ///< Fraction of the charge in that the pack keeps
    // (the durations are copy-initialized: the bindings generator, litgen /
    // srcML, misreads a brace initializer that holds a call as a function)
    std::chrono::milliseconds voltage_correction_time =
        std::chrono::minutes(10); ///< Time constant of the pull toward the rest-voltage
                                  ///< estimate while current flows (0: none)
    std::chrono::milliseconds rest_time = std::chrono::seconds(60); ///< Charger off and no
                                                                    ///< current this long: at rest
    float rest_current_ma{5.0f}; ///< Below this (either way) no current is flowing
    std::chrono::milliseconds max_count_gap = std::chrono::minutes(5); ///< Longer gaps between
                                                                       ///< readings count nothing
    espp::Logger::Verbosity log_level{espp::Logger::Verbosity::WARN};  ///< Log verbosity
  };

  /// One reading of the pack
  struct Reading {
    float voltage_v{0.0f};         ///< The pack's voltage
    float charge_current_ma{0.0f}; ///< Current into the pack: positive while charging,
                                   ///< negative while discharging (if the board sees it)
    bool charger_on{false};        ///< Whether the charger is charging (or may be: enabled,
                                   ///< not paused, and its status, if known, says charging)
    bool charge_complete{false};   ///< The charger reports the charge done (its status pin;
                                   ///< not while the pack discharges)
    bool current_measured{true};   ///< False: charge_current_ma is not known (voltage only)
  };

  /// The estimate after a reading
  struct State {
    float soc_percent{0.0f};         ///< The estimate, 0 - 100
    float voltage_soc_percent{0.0f}; ///< The rest curve alone at the I x R corrected voltage
    float resistance_ohm{0.0f};      ///< The pack's resistance in use (learned)
    float counted_mah{0.0f};         ///< Charge counted since the last rest reading (in: +)
    bool charging{false};            ///< Charge current is flowing (or, not measured, the charger
                                     ///< is on)
    bool full{false};                ///< A charge completed (and holds: full_hold_percent)
    bool at_rest{false};             ///< The last reading was a rest reading
  };

  /// @brief Construct the estimator
  /// @param config The pack and estimate configuration
  explicit Battery(const Config &config)
      : BaseComponent(config.name, config.log_level)
      , config_(sanitized(config))
      , resistance_ohm_(std::max(0.0f, config.internal_resistance_ohm)) {
    if (config_.rest_curve.empty()) {
      logger_.warn("no rest curve: the SoC will read 0 %");
    }
  }

  /// @brief Update the estimate with a reading taken now
  /// @param reading The pack's voltage, current and charger state
  /// @return The estimate
  State update(const Reading &reading) { return update(reading, std::chrono::steady_clock::now()); }

  /// @brief Update the estimate with a reading taken at a given time
  /// @param reading The pack's voltage, current and charger state
  /// @param now When the reading was taken (steady clock)
  /// @return The estimate
  State update(const Reading &reading, std::chrono::steady_clock::time_point now) {
    std::lock_guard<std::mutex> lock(mutex_);
    const float current = reading.current_measured ? reading.charge_current_ma : 0.0f;
    float dt_s = 0.0f;
    if (last_time_ && now > *last_time_ && now - *last_time_ <= config_.max_count_gap) {
      dt_s = std::chrono::duration<float>(now - *last_time_).count();
    }

    // the pack's resistance, from the voltage step of a current step between
    // two close readings (a charger switching on or off)
    if (reading.current_measured && dt_s > 0.0f && dt_s <= 5.0f &&
        config_.resistance_learn_rate > 0.0f) {
      const float step_a = (current - last_current_ma_) / 1000.0f;
      if (std::fabs(step_a) >= 0.1f) {
        const float step_ohm = (reading.voltage_v - last_voltage_v_) / step_a;
        if (step_ohm > 0.0f && step_ohm < 2.0f) {
          resistance_ohm_ += config_.resistance_learn_rate * (step_ohm - resistance_ohm_);
          logger_.debug("current step {:.0f} mA -> {:.0f} mV: {:.3f} ohm (now {:.3f} ohm)",
                        step_a * 1000.0f, (reading.voltage_v - last_voltage_v_) * 1000.0f, step_ohm,
                        resistance_ohm_);
        }
      }
    }

    // the charge since the last reading (trapezoid), charging at the pack's efficiency
    float counted_percent = 0.0f;
    float mah = 0.0f;
    if (dt_s > 0.0f) {
      const float mean_ma = 0.5f * (last_current_ma_ + current);
      mah = mean_ma * dt_s / 3600.0f * (mean_ma > 0.0f ? config_.charge_efficiency : 1.0f);
      counted_mah_ += mah;
      counted_percent = 100.0f * mah / config_.capacity_mah;
    }
    last_time_ = now;
    last_current_ma_ = current;
    last_voltage_v_ = reading.voltage_v;

    // the rest voltage the reading points to: I x R off while charging, on while discharging
    const float rest_v = reading.voltage_v - (current / 1000.0f) * resistance_ohm_;
    const float voltage_soc = soc_from_rest_voltage_locked(rest_v);

    const bool flowing = std::fabs(current) > config_.rest_current_ma;
    const bool idle = !reading.charger_on && !flowing;
    if (idle) {
      if (!rest_since_) {
        rest_since_ = now;
      }
    } else {
      rest_since_.reset();
    }
    const bool at_rest = idle && now - *rest_since_ >= config_.rest_time;

    // A full charge's hold ends once the pack has given up 1 % of its capacity:
    // a device running on it never rests, so counting takes over from there,
    // while a reading or two of a few mA (noise, the pack's own drain) does not
    // end it
    const bool discharging = current < -config_.rest_current_ma;
    if (full_ && discharging && mah < 0.0f) {
      held_discharge_mah_ -= mah;
      if (held_discharge_mah_ >= hold_discharge_fraction * config_.capacity_mah) {
        full_ = false;
        // from 100 % less what the hold hid (this reading's is counted below)
        soc_ = 100.0f - 100.0f * (held_discharge_mah_ + mah) / config_.capacity_mah;
      }
    }

    if (!have_soc_ || at_rest || !reading.current_measured) {
      // the first reading, a rest reading, or nothing to count: the voltage says
      soc_ =
          (!reading.current_measured && reading.charger_on && !config_.charge_curve.empty())
              ? 100.0f * piecewise_linear(config_.charge_curve,
                                          reading.voltage_v / static_cast<float>(config_.num_cells))
              : voltage_soc;
      have_soc_ = true;
      if (at_rest) {
        counted_mah_ = 0.0f;
        if (full_ && voltage_soc < config_.full_hold_percent) {
          full_ = false;
        }
      }
    } else {
      soc_ += counted_percent;
      // pulled toward the voltage's estimate, the less the higher the current
      // (its polarization, which the learned resistance misses, biases the
      // voltage): none from C/2 up, nearly full in a charger's tapering
      // constant-voltage stage
      const float tau_s = std::chrono::duration<float>(config_.voltage_correction_time).count();
      const float weight =
          std::clamp(1.0f - std::fabs(current) / (0.5f * config_.capacity_mah), 0.0f, 1.0f);
      if (tau_s > 0.0f && dt_s > 0.0f) {
        soc_ += (voltage_soc - soc_) * std::min(1.0f, dt_s / tau_s) * weight;
      }
      if (current > config_.rest_current_ma) {
        soc_ = std::min(soc_, voltage_soc); // charging: the voltage still reads high
      } else if (current < -config_.rest_current_ma) {
        soc_ = std::max(soc_, voltage_soc); // discharging: it reads low
      }
    }
    soc_ = std::clamp(soc_, 0.0f, 100.0f);

    // the end of a charge: the charger says so, or the current has tapered at the full voltage
    const float cell_v = reading.voltage_v / static_cast<float>(config_.num_cells);
    // (not while the pack discharges: a load above what the charger supplies,
    // or a report that outlasts the charge)
    const bool tapered = reading.charger_on && reading.current_measured && !discharging &&
                         cell_v >= config_.full_cell_voltage - 0.02f &&
                         current < config_.full_current_ma;
    if ((reading.charge_complete || tapered) && !discharging) {
      if (!full_) {
        logger_.info("charge complete ({:.2f} V, {:.0f} mA{})", reading.voltage_v, current,
                     reading.charge_complete ? ", the charger says" : "");
      }
      full_ = true;
      counted_mah_ = 0.0f;
      held_discharge_mah_ = 0.0f;
    }
    if (full_) {
      soc_ = 100.0f;
    }

    state_ = State{
        .soc_percent = soc_,
        .voltage_soc_percent = voltage_soc,
        .resistance_ohm = resistance_ohm_,
        .counted_mah = counted_mah_,
        .charging =
            reading.current_measured ? current > config_.rest_current_ma : reading.charger_on,
        .full = full_,
        .at_rest = at_rest,
    };
    logger_.debug("{:.3f} V {:.0f} mA charger {}{}: SoC {:.1f} % (voltage {:.1f} % at {:.3f} "
                  "ohm, {:.1f} mAh counted){}{}",
                  reading.voltage_v, current, reading.charger_on,
                  reading.charge_complete ? " (done)" : "", soc_, voltage_soc, resistance_ohm_,
                  counted_mah_, full_ ? ", full" : "", at_rest ? ", at rest" : "");
    return state_;
  }

  /// @brief The estimate after the last update()
  /// @return The estimate
  State state() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return state_;
  }

  /// @brief Forget the pack: the next reading starts a new estimate (call it
  ///        when the pack is removed or replaced). The learned resistance goes
  ///        back to Config::internal_resistance_ohm.
  void reset() {
    std::lock_guard<std::mutex> lock(mutex_);
    have_soc_ = false;
    full_ = false;
    held_discharge_mah_ = 0.0f;
    soc_ = 0.0f;
    counted_mah_ = 0.0f;
    resistance_ohm_ = std::max(0.0f, config_.internal_resistance_ohm);
    last_time_.reset();
    last_current_ma_ = 0.0f;
    last_voltage_v_ = 0.0f;
    rest_since_.reset();
    state_ = State{};
  }

  /// @brief The SoC the rest curve gives for a pack voltage
  /// @param pack_voltage_v The pack's rest (open-circuit) voltage
  /// @return SoC in percent, 0 - 100
  float soc_from_rest_voltage(float pack_voltage_v) const {
    std::lock_guard<std::mutex> lock(mutex_);
    return soc_from_rest_voltage_locked(pack_voltage_v);
  }

  /// @brief The configuration in use (full_current_ma filled in)
  /// @return The configuration
  const Config &config() const { return config_; }

protected:
  // the part of the capacity a full pack gives up before the hold ends
  static constexpr float hold_discharge_fraction = 0.01f;

  // the configuration with its limits applied: at least one cell and 1 mAh,
  // and the full current from the capacity when it is not given
  static Config sanitized(Config config) {
    config.num_cells = std::max<size_t>(1, config.num_cells);
    config.capacity_mah = std::max(1.0f, config.capacity_mah);
    if (config.full_current_ma <= 0.0f) {
      config.full_current_ma = config.capacity_mah / 20.0f;
    }
    return config;
  }

  float soc_from_rest_voltage_locked(float pack_voltage_v) const {
    const float cell_v = pack_voltage_v / static_cast<float>(config_.num_cells);
    return 100.0f * piecewise_linear(config_.rest_curve, cell_v);
  }

  Config config_;
  mutable std::mutex mutex_;
  State state_{};
  bool have_soc_{false};
  bool full_{false};
  float held_discharge_mah_{0.0f}; ///< discharged while full_ (ends the hold)
  float soc_{0.0f};
  float counted_mah_{0.0f};
  float resistance_ohm_{0.0f};
  std::optional<std::chrono::steady_clock::time_point> last_time_{};
  float last_current_ma_{0.0f};
  float last_voltage_v_{0.0f};
  std::optional<std::chrono::steady_clock::time_point> rest_since_{};
};

} // namespace espp
