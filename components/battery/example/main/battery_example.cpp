#include <algorithm>
#include <chrono>
#include <vector>

#include "battery_lion.hpp"
#include "fast_math.hpp"
#include "logger.hpp"

using namespace std::chrono_literals;

// A simulated 2S Li-ion pack on a CC / CV charger, so the example runs on any
// chip: its rest voltage follows the cell curve, and under current it reads
// higher by I x R plus a polarization that relaxes over a minute.
namespace {
struct Pack {
  float soc{0.55f};                                   // the true state of charge, [0, 1]
  float capacity_mah{2000.0f};                        //
  float resistance_ohm{0.15f};                        // ohmic
  float polarization_ohm{0.10f};                      // polarization, settling with tau
  float tau_s{60.0f};                                 //
  float polarization_v{0.0f};                         //
  std::vector<std::pair<float, float>> soc_to_cell_v; // the rest curve, inverted

  Pack() {
    for (const auto &[v, s] : espp::BatteryLion::rest_curve) {
      soc_to_cell_v.emplace_back(s, v);
    }
  }
  float rest_voltage() const { return 2.0f * espp::piecewise_linear(soc_to_cell_v, soc); }
  float voltage(float current_ma) const {
    return rest_voltage() + current_ma / 1000.0f * resistance_ohm + polarization_v;
  }
  void step(float current_ma, float dt_s) {
    soc = std::clamp(soc + current_ma * dt_s / 3600.0f / capacity_mah, 0.0f, 1.0f);
    const float target = current_ma / 1000.0f * polarization_ohm;
    polarization_v += (target - polarization_v) * std::min(1.0f, dt_s / tau_s);
  }
};

// CC 1 A up to 8.4 V, then CV at 8.4 V until the current tapers below 100 mA
float charger_current_ma(const Pack &pack, bool &done) {
  if (done) {
    return 0.0f;
  }
  constexpr float cc_ma = 1000.0f, cv_v = 8.4f, end_ma = 100.0f;
  if (pack.voltage(cc_ma) < cv_v) {
    return cc_ma;
  }
  const float ma =
      1000.0f * (cv_v - pack.rest_voltage() - pack.polarization_v) / pack.resistance_ohm;
  if (ma < end_ma) {
    done = true;
    return 0.0f;
  }
  return std::min(ma, cc_ma);
}
} // namespace

extern "C" void app_main(void) {
  espp::Logger logger({.tag = "Battery example", .level = espp::Logger::Verbosity::INFO});

  //! [battery example]
  // a 2S Li-ion pack (e.g. a camera NP-F550), 2000 mAh
  espp::BatteryLion battery(
      {.num_cells = 2, .capacity_mah = 2000.0f, .internal_resistance_ohm = 0.15f});

  // Call update() with each reading: the pack voltage, the current into it
  // (positive while charging) and whether the charger is on. In a real
  // application these come from the board (e.g. an INA226) and update() takes
  // the reading's time itself; the simulation passes its own clock.
  Pack pack; // (the simulated pack, at 55 %)
  auto t = std::chrono::steady_clock::now();
  const float rest_v = pack.rest_voltage();
  auto state =
      battery.update({.voltage_v = rest_v, .charge_current_ma = 0.0f, .charger_on = false}, t);
  logger.info("at rest: {:.2f} V -> {:.1f} %", rest_v, state.soc_percent);
  //! [battery example]

  bool charged = false;
  constexpr float dt_s = 2.0f;
  logger.info("charging a pack at {:.0f} % (CC 1 A, CV 8.4 V), then resting:", pack.soc * 100.0f);
  logger.info(" min | true SoC | voltage | current | voltage only | estimate");
  for (int i = 0; i <= 3 * 3600 / static_cast<int>(dt_s); i++) {
    const bool charger_on = i * dt_s < 2 * 3600; // charge for 2 h, then rest
    const float ma = charger_on ? charger_current_ma(pack, charged) : 0.0f;
    const float v = pack.voltage(ma);
    t += std::chrono::milliseconds(static_cast<int>(dt_s * 1000));
    state = battery.update({.voltage_v = v, .charge_current_ma = ma, .charger_on = charger_on}, t);
    const int every_s = charger_on ? 600 : 1800; // 10 min while charging, 30 at rest
    if (i % static_cast<int>(every_s / dt_s) == 0) {
      logger.info("{:4.0f} | {:7.1f}% | {:5.2f} V | {:4.0f} mA | {:11.1f}% | {:7.1f}%{}",
                  i * dt_s / 60.0f, pack.soc * 100.0f, v, ma, battery.soc_from_rest_voltage(v),
                  state.soc_percent, state.full ? " (full)" : "");
    }
    pack.step(ma, dt_s);
  }
  logger.info("Battery example complete");
}
