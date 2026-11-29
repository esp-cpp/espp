#pragma once

#include "battery.hpp"

namespace espp {

/// @brief A lithium polymer (LiPo, pouch cell) pack: 3.7 V nominal, 4.2 V full
///        per cell.
///
/// @details Battery with a LiPo cell's typical rest-voltage curve. Real cells
/// differ, and so do the same cells with age and temperature. For a better
/// estimate, measure your cell's curve and construct an espp::Battery with it,
/// starting from BatteryLipo::default_config().
///
/// \section battery_lipo_ex1 Battery Example
/// \snippet battery_example.cpp battery example
class BatteryLipo : public Battery {
public:
  /// A LiPo cell's typical rest (open-circuit) voltage -> SoC
  static inline const Curve rest_curve = {
      {3.27f, 0.00f}, {3.61f, 0.05f}, {3.69f, 0.10f}, {3.71f, 0.15f}, {3.73f, 0.20f},
      {3.75f, 0.25f}, {3.77f, 0.30f}, {3.79f, 0.35f}, {3.80f, 0.40f}, {3.82f, 0.45f},
      {3.84f, 0.50f}, {3.85f, 0.55f}, {3.87f, 0.60f}, {3.91f, 0.65f}, {3.95f, 0.70f},
      {3.98f, 0.75f}, {4.02f, 0.80f}, {4.08f, 0.85f}, {4.11f, 0.90f}, {4.15f, 0.95f},
      {4.20f, 1.00f},
  };

  /// The common settings of a LiPo pack (the rest of Battery::Config keeps its
  /// defaults)
  struct Config {
    size_t num_cells{1};                 ///< Cells in series
    float capacity_mah{1000.0f};         ///< The pack's capacity
    float internal_resistance_ohm{0.1f}; ///< The pack's (cells, protection, wiring), until a
                                         ///< current step measures it
    espp::Logger::Verbosity log_level{espp::Logger::Verbosity::WARN}; ///< Log verbosity
  };

  /// @brief A Battery::Config for a LiPo pack, to customize further
  /// @param config The common settings
  /// @return The full configuration, with the LiPo curve and full voltage
  static Battery::Config default_config(const Config &config) {
    return Battery::Config{
        .name = "BatteryLipo",
        .num_cells = config.num_cells,
        .capacity_mah = config.capacity_mah,
        .rest_curve = rest_curve,
        .full_cell_voltage = 4.2f,
        .internal_resistance_ohm = config.internal_resistance_ohm,
        .log_level = config.log_level,
    };
  }

  /// @brief Construct a LiPo pack estimator
  /// @param config The common settings
  explicit BatteryLipo(const Config &config)
      : Battery(default_config(config)) {}
};

} // namespace espp
