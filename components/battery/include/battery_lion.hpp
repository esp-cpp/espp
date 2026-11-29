#pragma once

#include "battery.hpp"

namespace espp {

/// @brief A lithium-ion (Li-ion, cylindrical NMC cell: 18650, 21700, camera
///        packs such as the NP-F series) pack: 3.6-3.7 V nominal, 4.2 V full
///        per cell.
///
/// @details Battery with a typical NMC cell's rest-voltage curve. It sits lower
/// than a LiPo's through the middle of the charge (3.80 V is ~50 % here, ~40 %
/// on BatteryLipo's). Real cells differ, and so do the same cells with age and
/// temperature. For a better estimate, measure your cell's curve and construct
/// an espp::Battery with it, starting from BatteryLion::default_config().
///
/// \section battery_lion_ex1 Battery Example
/// \snippet battery_example.cpp battery example
class BatteryLion : public Battery {
public:
  /// A Li-ion (NMC) cell's typical rest (open-circuit) voltage -> SoC
  static inline const Curve rest_curve = {
      {3.00f, 0.00f}, {3.30f, 0.02f}, {3.45f, 0.05f}, {3.53f, 0.10f}, {3.62f, 0.20f},
      {3.68f, 0.30f}, {3.74f, 0.40f}, {3.80f, 0.50f}, {3.87f, 0.60f}, {3.94f, 0.70f},
      {4.02f, 0.80f}, {4.10f, 0.90f}, {4.19f, 1.00f},
  };

  /// The common settings of a Li-ion pack (the rest of Battery::Config keeps
  /// its defaults)
  struct Config {
    size_t num_cells{1};                 ///< Cells in series
    float capacity_mah{2000.0f};         ///< The pack's capacity
    float internal_resistance_ohm{0.1f}; ///< The pack's (cells, protection, wiring), until a
                                         ///< current step measures it
    espp::Logger::Verbosity log_level{espp::Logger::Verbosity::WARN}; ///< Log verbosity
  };

  /// @brief A Battery::Config for a Li-ion pack, to customize further
  /// @param config The common settings
  /// @return The full configuration, with the Li-ion curve and full voltage
  static Battery::Config default_config(const Config &config) {
    return Battery::Config{
        .name = "BatteryLion",
        .num_cells = config.num_cells,
        .capacity_mah = config.capacity_mah,
        .rest_curve = rest_curve,
        .full_cell_voltage = 4.2f,
        .internal_resistance_ohm = config.internal_resistance_ohm,
        .log_level = config.log_level,
    };
  }

  /// @brief Construct a Li-ion pack estimator
  /// @param config The common settings
  explicit BatteryLion(const Config &config)
      : Battery(default_config(config)) {}
};

} // namespace espp
