// Host test for espp::Battery (and the BatteryLipo / BatteryLion presets),
// built against the installed espp library: the configuration's limits, the
// rest curves (espp::piecewise_linear from the math component), the I x R
// correction, rest detection, counting (with the charge efficiency), the pull
// toward and the bounds from the rest-voltage estimate, the end of a charge
// (the charger's report and the tapered current) and its hold, discharging
// after a full charge, learning the resistance, voltage-only readings, gaps,
// reset(), and a simulated CC / CV charge and discharge of a LiPo pack. Every
// reading carries its own (simulated) time, so the test is deterministic.
// Runs under ASan + UBSan (and TSan) in host_sanitizers.yml whenever the
// battery component or what it depends on (math, base_component, logger)
// changes, and in build_libraries.yml on Linux, macOS and Windows.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "battery.hpp"
#include "battery_lion.hpp"
#include "battery_lipo.hpp"
#include "fast_math.hpp"

using namespace std::chrono_literals;
using Battery = espp::Battery;
using Clock = std::chrono::steady_clock;

namespace {

int failures = 0;
int passes = 0;

void check(bool condition, std::string_view what) {
  if (condition) {
    ++passes;
  } else {
    ++failures;
    std::printf("  FAIL: %.*s\n", static_cast<int>(what.size()), what.data());
  }
}

void check_near(float value, float expected, float tolerance, std::string_view what) {
  const bool ok = std::fabs(value - expected) <= tolerance;
  if (ok) {
    ++passes;
  } else {
    ++failures;
    std::printf("  FAIL: %.*s: %.4f, expected %.4f +- %.4f\n", static_cast<int>(what.size()),
                what.data(), value, expected, tolerance);
  }
}

void section(const char *name) { std::printf("--- %s\n", name); }

// A straight rest curve, easy to compute by hand: 3.0 V empty, 4.2 V full, so
// SoC = (V - 3.0) / 1.2 per cell (3.6 V: 50 %, 3.9 V: 75 %, 3.3 V: 25 %).
const Battery::Curve linear_curve = {{3.0f, 0.0f}, {4.2f, 1.0f}};

// One cell, 2000 mAh (full current 100 mA, C/2 = 1000 mA), 0.1 ohm. Learning
// and the pull toward the voltage are off unless a case turns them on.
Battery::Config linear_config() {
  Battery::Config config;
  config.name = "BatteryTest";
  config.num_cells = 1;
  config.capacity_mah = 2000.0f;
  config.rest_curve = linear_curve;
  config.internal_resistance_ohm = 0.1f;
  config.resistance_learn_rate = 0.0f;
  config.voltage_correction_time = 0ms;
  config.log_level = espp::Logger::Verbosity::ERROR;
  return config;
}

Battery::Reading reading(float volts, float milliamps, bool charger_on = false) {
  return Battery::Reading{
      .voltage_v = volts, .charge_current_ma = milliamps, .charger_on = charger_on};
}

// A battery and its simulated clock: each step() advances the time, then reads.
struct Sim {
  explicit Sim(const Battery::Config &config)
      : battery(config) {}
  Battery::State step(const Battery::Reading &r, Clock::duration dt = 1s) {
    now += dt;
    return battery.update(r, now);
  }
  Battery::State repeat(const Battery::Reading &r, int count, Clock::duration dt = 1s) {
    Battery::State s{};
    for (int i = 0; i < count; i++) {
      s = step(r, dt);
    }
    return s;
  }
  Battery battery;
  Clock::time_point now{Clock::time_point{} + 1h};
};

void test_config() {
  section("configuration");
  {
    auto config = linear_config();
    config.num_cells = 0;
    config.capacity_mah = 0.0f;
    config.full_current_ma = 0.0f;
    Battery battery(config);
    check(battery.config().num_cells == 1, "0 cells is 1 cell");
    check_near(battery.config().capacity_mah, 1.0f, 0.0f, "a capacity under 1 mAh is 1 mAh");
    check_near(battery.config().full_current_ma, 0.05f, 1e-6f, "full current = capacity / 20");
  }
  {
    auto config = linear_config();
    Battery battery(config);
    check_near(battery.config().full_current_ma, 100.0f, 1e-4f,
               "full current from the capacity when not given (2000 mAh: 100 mA)");
    config.full_current_ma = 75.0f;
    Battery given(config);
    check_near(given.config().full_current_ma, 75.0f, 0.0f, "a given full current is kept");
  }
  {
    // the configuration owns its name: the caller's string may change or go
    std::string name = "pack under test";
    auto config = linear_config();
    config.name = name;
    Battery battery(config);
    name.assign(name.size(), 'x');
    check(battery.config().name == "pack under test", "config().name is the battery's own copy");
  }
  {
    auto config = linear_config();
    config.internal_resistance_ohm = -1.0f;
    Sim sim(config);
    check_near(sim.step(reading(3.6f, 0.0f)).resistance_ohm, 0.0f, 0.0f,
               "a negative resistance is 0 ohm");
  }
}

void test_rest_curve() {
  section("rest curve (espp::piecewise_linear)");
  Battery one(linear_config());
  check_near(one.soc_from_rest_voltage(3.6f), 50.0f, 1e-3f, "3.6 V: 50 %");
  check_near(one.soc_from_rest_voltage(3.9f), 75.0f, 1e-3f, "3.9 V: 75 %");
  check_near(one.soc_from_rest_voltage(3.0f), 0.0f, 1e-3f, "3.0 V: 0 %");
  check_near(one.soc_from_rest_voltage(2.5f), 0.0f, 0.0f, "below the curve: 0 %");
  check_near(one.soc_from_rest_voltage(4.2f), 100.0f, 1e-3f, "4.2 V: 100 %");
  check_near(one.soc_from_rest_voltage(4.5f), 100.0f, 0.0f, "above the curve: 100 %");

  auto config = linear_config();
  config.num_cells = 3;
  Battery three(config);
  check_near(three.soc_from_rest_voltage(10.8f), 50.0f, 1e-3f, "3 cells: 10.8 V is 3.6 V a cell");

  config = linear_config();
  config.rest_curve = {};
  Battery none(config);
  check_near(none.soc_from_rest_voltage(3.9f), 0.0f, 0.0f, "no rest curve: 0 %");
}

void test_first_reading() {
  section("first reading: the rest curve at the I x R corrected voltage");
  {
    Sim sim(linear_config());
    auto s = sim.step(reading(3.55f, -500.0f));
    check_near(s.soc_percent, 50.0f, 1e-3f, "discharging 500 mA at 3.55 V: rests at 3.60 V");
    check_near(s.voltage_soc_percent, 50.0f, 1e-3f, "voltage SoC is the corrected one");
    check(!s.charging && !s.full && !s.at_rest, "discharging: not charging, full or at rest");
    check_near(s.resistance_ohm, 0.1f, 1e-6f, "the configured resistance");
  }
  {
    Sim sim(linear_config());
    auto s = sim.step(reading(3.65f, 500.0f, true));
    check_near(s.soc_percent, 50.0f, 1e-3f, "charging 500 mA at 3.65 V: rests at 3.60 V");
    check(s.charging, "charging");
  }
}

void test_rest() {
  section("rest: the charger off and no current for rest_time");
  {
    Sim sim(linear_config());
    sim.step(reading(3.6f, 0.0f));
    auto s = sim.step(reading(3.6f, 0.0f), 59s);
    check(!s.at_rest, "59 s idle: not at rest yet");
    s = sim.step(reading(3.6f, 0.0f), 1s);
    check(s.at_rest, "60 s idle: at rest");
  }
  {
    Sim sim(linear_config());
    auto s = sim.repeat(reading(3.6f, 0.0f, true), 120);
    check(!s.at_rest, "the charger on (no current): never at rest");
  }
  {
    Sim sim(linear_config());
    auto s = sim.repeat(reading(3.6f, -6.0f), 120);
    check(!s.at_rest, "6 mA flowing: never at rest");
    s = sim.repeat(reading(3.6f, -4.0f), 61);
    check(s.at_rest, "below rest_current_ma (5 mA): at rest");
  }
  {
    // a rest reading sets the SoC to the rest voltage's and clears the count
    Sim sim(linear_config());
    sim.step(reading(3.7f, 1000.0f, true));
    auto s = sim.repeat(reading(4.0f, 1000.0f, true), 60);
    check(s.counted_mah > 0.0f, "charging counts");
    s = sim.repeat(reading(3.48f, 0.0f), 61);
    check(s.at_rest, "then at rest");
    check_near(s.soc_percent, 40.0f, 1e-3f, "at rest the SoC is the rest voltage's (3.48 V: 40 %)");
    check_near(s.counted_mah, 0.0f, 0.0f, "at rest the count restarts");
  }
}

void test_counting() {
  section("counting");
  {
    // 360 s at 1000 mA = 100 mAh, 99 mAh kept (charge_efficiency 0.99) = 4.95 % of 2000 mAh.
    // The voltage (3.9 V at rest: 75 %) stays above, so it bounds nothing.
    Sim sim(linear_config());
    auto s = sim.step(reading(3.7f, 1000.0f, true));
    check_near(s.soc_percent, 50.0f, 1e-3f, "charging starts at 50 %");
    s = sim.repeat(reading(4.0f, 1000.0f, true), 360);
    check_near(s.counted_mah, 99.0f, 0.01f, "charging 1000 mA for 360 s counts 99 mAh");
    check_near(s.soc_percent, 54.95f, 0.01f, "50 % + 4.95 %");
  }
  {
    // discharging keeps all of it: 360 s at -1000 mA = -100 mAh = -5 %
    Sim sim(linear_config());
    sim.step(reading(3.5f, -1000.0f));
    auto s = sim.repeat(reading(3.2f, -1000.0f), 360);
    check_near(s.counted_mah, -100.0f, 0.01f, "discharging 1000 mA for 360 s counts -100 mAh");
    check_near(s.soc_percent, 45.0f, 0.01f, "50 % - 5 %");
  }
  {
    // the trapezoid: 0 -> 1000 mA over 1 s is 500 mA for 1 s
    auto config = linear_config();
    config.charge_efficiency = 1.0f;
    Sim sim(config);
    sim.step(reading(3.6f, 0.0f));
    auto s = sim.step(reading(4.0f, 1000.0f, true));
    check_near(s.counted_mah, 500.0f / 3600.0f, 1e-5f, "a current step counts its mean");
  }
  {
    // a gap longer than max_count_gap (5 min) counts nothing
    Sim sim(linear_config());
    sim.step(reading(3.7f, 1000.0f, true));
    auto s = sim.step(reading(4.0f, 1000.0f, true), 6min);
    check_near(s.counted_mah, 0.0f, 0.0f, "a 6 min gap counts nothing");
    check_near(s.soc_percent, 50.0f, 1e-3f, "and keeps the SoC");
    s = sim.step(reading(4.0f, 1000.0f, true), -1s);
    check_near(s.counted_mah, 0.0f, 0.0f, "a reading back in time counts nothing");
  }
}

void test_voltage_bounds_and_pull() {
  section("the rest-voltage estimate: bounds and pull");
  {
    // charging: the voltage still reads high, so the estimate is never above it
    Sim sim(linear_config());
    sim.step(reading(3.84f, 0.0f)); // 70 %
    auto s = sim.step(reading(3.7f, 1000.0f, true));
    check_near(s.soc_percent, 50.0f, 1e-3f, "charging: at most the voltage's 50 %");
  }
  {
    // discharging: it reads low, so the estimate is never below it
    Sim sim(linear_config());
    sim.step(reading(3.36f, 0.0f)); // 30 %
    auto s = sim.step(reading(3.5f, -1000.0f));
    check_near(s.soc_percent, 50.0f, 1e-3f, "discharging: at least the voltage's 50 %");
  }
  {
    // a low current: pulled toward the voltage's estimate with time constant
    // voltage_correction_time (600 s), weighted by 1 - I / (C/2) = 0.99
    auto config = linear_config();
    config.voltage_correction_time = 10min;
    Sim sim(config);
    sim.step(reading(3.6f, 0.0f)); // 50 %
    float last = 50.0f;
    bool rising = true;
    Battery::State s{};
    for (int i = 0; i < 600; i++) {
      s = sim.step(reading(3.721f, 10.0f, true)); // rests at 3.720 V: 60 %
      rising = rising && s.soc_percent >= last;
      last = s.soc_percent;
    }
    check(rising, "the pull only rises toward the voltage's estimate");
    // 60 - 10 * (1 - 0.99 / 600)^600 + 0.08 counted = 56.4
    check_near(s.soc_percent, 56.4f, 0.3f, "after one time constant: 63 % of the way");
    check(s.soc_percent <= s.voltage_soc_percent, "never past it");
  }
  {
    // at C/2 and above, no pull at all (the counting case above also shows it)
    auto config = linear_config();
    config.voltage_correction_time = 10min;
    Sim sim(config);
    sim.step(reading(3.7f, 1000.0f, true));
    auto s = sim.repeat(reading(4.0f, 1000.0f, true), 360);
    check_near(s.soc_percent, 54.95f, 0.01f, "no pull at C/2");
  }
}

void test_end_of_charge() {
  section("the end of a charge");
  {
    Sim sim(linear_config());
    sim.step(reading(4.1f, 500.0f, true));
    auto r = reading(4.15f, 50.0f, true);
    r.charge_complete = true;
    auto s = sim.step(r);
    check(s.full, "the charger reports the charge complete: full");
    check_near(s.soc_percent, 100.0f, 0.0f, "full: 100 %");
    check_near(s.counted_mah, 0.0f, 0.0f, "full: the count restarts");
    // the charger stops and the pack relaxes to 4.12 V (93.3 %); the first
    // idle reading starts rest_time (60 s)
    s = sim.repeat(reading(4.12f, 0.0f), 60);
    check(s.full && s.soc_percent == 100.0f, "relaxing: holds 100 %");
    s = sim.step(reading(4.12f, 0.0f));
    check(s.at_rest && !s.full, "at rest below full_hold_percent (95 %): no longer full");
    check_near(s.soc_percent, 93.333f, 0.01f, "then the rest voltage's 93.3 %");
  }
  {
    Sim sim(linear_config());
    auto r = reading(4.18f, 0.0f, true);
    r.charge_complete = true;
    sim.step(r);
    auto s = sim.repeat(reading(4.16f, 0.0f), 120);
    check(s.at_rest && s.full && s.soc_percent == 100.0f,
          "at rest above full_hold_percent (4.16 V: 96.7 %): holds 100 %");
  }
  {
    // tapered: the charger on, the full voltage, the current below capacity / 20 (100 mA)
    Sim a(linear_config());
    check(a.step(reading(4.19f, 90.0f, true)).full, "4.19 V at 90 mA: tapered, full");
    Sim b(linear_config());
    check(!b.step(reading(4.19f, 150.0f, true)).full, "4.19 V at 150 mA: not yet");
    Sim c(linear_config());
    check(!c.step(reading(4.15f, 50.0f, true)).full, "4.15 V (below 4.2 V - 20 mV): not yet");
    Sim d(linear_config());
    check(!d.step(reading(4.19f, 0.0f, false)).full, "the charger off: not a taper");
    auto config = linear_config();
    config.num_cells = 2;
    Sim e(config);
    check(e.step(reading(8.38f, 90.0f, true)).full, "2 cells: the full voltage is per cell");
  }
}

void test_discharge_after_full() {
  section("discharging after a full charge");
  // Unplugged when full, a device that keeps running never rests (its current
  // flows), so the discharge itself must end the 100 % hold: once the pack has
  // given up 1 % of its capacity (20 mAh of 2000), not on a reading or two.
  // Under a 300 mA load the pack reads 3.95 V: it rests at 3.98 V (81.7 %),
  // below the count, so the voltage bounds nothing.
  {
    Sim sim(linear_config());
    auto s = sim.step(reading(4.19f, 90.0f, true));
    check(s.full, "full");
    s = sim.repeat(reading(4.19f, -6.0f), 3600);
    check(s.full && s.soc_percent == 100.0f,
          "an hour at 6 mA (noise, the pack's own drain: 6 mAh) keeps the hold");
    s = sim.repeat(reading(3.95f, -300.0f), 160);
    check(s.full && s.soc_percent == 100.0f, "6 + 13.3 mAh discharged: still held");
    s = sim.repeat(reading(3.95f, -300.0f), 10);
    check(!s.full, "20 mAh (1 %) discharged: no longer full");
    check_near(s.soc_percent, 100.0f - 100.0f * (-s.counted_mah) / 2000.0f, 0.01f,
               "and the estimate continues from what the hold hid");
    // the rest of an hour at 300 mA: 6 + 300 mAh = 15.3 % of 2000 mAh
    s = sim.repeat(reading(3.95f, -300.0f), 3600 - 170);
    check(!s.full && !s.at_rest, "an hour of discharging: not full, not at rest");
    check_near(s.counted_mah, -306.0f, 0.2f, "306 mAh counted");
    check_near(s.soc_percent, 84.7f, 0.1f, "100 % - 15.3 %");
  }
  {
    // a charger whose done report outlasts the charge (its status pin stays
    // up while the device runs on the pack) does not hold 100 % through it
    Sim sim(linear_config());
    auto r = reading(4.19f, 0.0f, true);
    r.charge_complete = true;
    check(sim.step(r).full, "the charger's report: full");
    r = reading(3.95f, -300.0f, true);
    r.charge_complete = true;
    auto s = sim.repeat(r, 3600);
    check(!s.full, "the report while the pack discharges: no longer full after 1 %");
    check_near(s.soc_percent, 85.0f, 0.1f, "and counted down: 100 % - 15 %");
  }
  {
    // the charger on at the full voltage, but the load takes more than it
    // supplies: a discharge, not a tapered charge
    Sim sim(linear_config());
    sim.step(reading(4.0f, -200.0f, true));
    auto s = sim.step(reading(4.19f, -200.0f, true));
    check(!s.full, "the full voltage with the pack discharging: not a taper");
  }
}

void test_resistance_learning() {
  section("learning the resistance");
  auto config = linear_config();
  config.resistance_learn_rate = 0.25f;
  Sim sim(config);
  sim.step(reading(3.70f, 0.0f));
  // a 1 A step lifts the voltage 150 mV: 0.15 ohm, a quarter of the way from 0.1
  auto s = sim.step(reading(3.85f, 1000.0f, true));
  check_near(s.resistance_ohm, 0.1125f, 1e-5f, "a current step moves the resistance");
  s = sim.step(reading(3.70f, 0.0f));
  check_near(s.resistance_ohm, 0.121875f, 1e-5f, "and so does the step back");
  for (int i = 0; i < 20; i++) {
    sim.step(reading(3.85f, 1000.0f, true));
    s = sim.step(reading(3.70f, 0.0f));
  }
  check_near(s.resistance_ohm, 0.15f, 0.001f, "repeated steps converge on the pack's 0.15 ohm");

  const float learned = s.resistance_ohm;
  s = sim.step(reading(3.85f, 1000.0f, true), 6s);
  check_near(s.resistance_ohm, learned, 1e-6f, "readings 6 s apart: not a step");
  s = sim.step(reading(3.86f, 1050.0f, true));
  check_near(s.resistance_ohm, learned, 1e-6f, "a 50 mA step: too small");
  s = sim.step(reading(3.70f, 2050.0f, true));
  check_near(s.resistance_ohm, learned, 1e-6f, "the voltage falling as the current rises: ignored");
  s = sim.step(reading(6.0f, 1050.0f, true));
  check_near(s.resistance_ohm, learned, 1e-6f, "over 2 ohm: ignored");

  sim.battery.reset();
  s = sim.step(reading(3.6f, 0.0f));
  check_near(s.resistance_ohm, 0.1f, 1e-6f, "reset(): back to internal_resistance_ohm");

  Sim off(linear_config()); // resistance_learn_rate 0
  off.step(reading(3.70f, 0.0f));
  check_near(off.step(reading(3.85f, 1000.0f, true)).resistance_ohm, 0.1f, 1e-6f,
             "learn rate 0: keeps the configured resistance");
}

void test_voltage_only() {
  section("voltage only (current not measured)");
  auto config = linear_config();
  config.charge_curve = {{3.4f, 0.0f}, {4.4f, 1.0f}};
  Sim sim(config);
  auto r = reading(3.9f, 1234.0f, true);
  r.current_measured = false;
  auto s = sim.step(r);
  check_near(s.soc_percent, 50.0f, 1e-3f, "the charger on: the charge curve (3.9 V: 50 %)");
  check(s.charging, "charging is the charger's state");
  s = sim.repeat(r, 60);
  check_near(s.counted_mah, 0.0f, 0.0f, "nothing counted: the current is not known");
  check(!s.full, "no taper without a current");
  r.charger_on = false;
  s = sim.step(r);
  check_near(s.soc_percent, 75.0f, 1e-3f, "the charger off: the rest curve (3.9 V: 75 %)");
  check(!s.charging, "not charging");

  Sim plain(linear_config()); // no charge curve
  r.charger_on = true;
  check_near(plain.step(r).soc_percent, 75.0f, 1e-3f, "no charge curve: the rest curve");
}

void test_reset() {
  section("reset()");
  Sim sim(linear_config());
  sim.step(reading(4.19f, 90.0f, true));
  auto s = sim.repeat(reading(4.0f, -300.0f), 60);
  check(s.counted_mah < 0.0f, "some state to forget");
  sim.battery.reset();
  s = sim.battery.state();
  check(s.soc_percent == 0.0f && s.counted_mah == 0.0f && !s.full && !s.at_rest,
        "state() after reset() is empty");
  s = sim.step(reading(3.84f, 0.0f));
  check_near(s.soc_percent, 70.0f, 1e-3f, "the next reading starts from its voltage");
  check(!s.full, "and is not full");
}

// a curve rises: voltages strictly, SoC from 0 to 1 and never down
bool well_formed(const Battery::Curve &curve) {
  if (curve.size() < 2 || curve.front().second != 0.0f || curve.back().second != 1.0f) {
    return false;
  }
  for (size_t i = 1; i < curve.size(); i++) {
    if (curve[i].first <= curve[i - 1].first || curve[i].second < curve[i - 1].second) {
      return false;
    }
  }
  return true;
}

void test_presets() {
  section("presets");
  {
    const auto config = espp::BatteryLipo::default_config(
        {.num_cells = 2, .capacity_mah = 1500.0f, .internal_resistance_ohm = 0.2f});
    check(config.name == "BatteryLipo", "LiPo: named");
    check(config.num_cells == 2 && config.capacity_mah == 1500.0f &&
              config.internal_resistance_ohm == 0.2f,
          "LiPo: the given settings");
    check(config.full_cell_voltage == 4.2f, "LiPo: 4.2 V full");
    check(config.rest_curve == espp::BatteryLipo::rest_curve, "LiPo: its rest curve");
    check(well_formed(espp::BatteryLipo::rest_curve), "LiPo: the curve rises from 0 to 1");
    espp::BatteryLipo lipo({.num_cells = 2, .log_level = espp::Logger::Verbosity::ERROR});
    check_near(lipo.soc_from_rest_voltage(7.68f), 50.0f, 0.01f, "LiPo 2S: 7.68 V is 50 %");
    check_near(lipo.soc_from_rest_voltage(8.40f), 100.0f, 0.01f, "LiPo 2S: 8.40 V is 100 %");
    check_near(lipo.soc_from_rest_voltage(6.54f), 0.0f, 0.01f, "LiPo 2S: 6.54 V is 0 %");
    check_near(lipo.config().full_current_ma, 50.0f, 1e-4f, "LiPo: 1000 mAh by default");
  }
  {
    const auto config = espp::BatteryLion::default_config({});
    check(config.name == "BatteryLion", "Li-ion: named");
    check(config.capacity_mah == 2000.0f, "Li-ion: 2000 mAh by default");
    check(config.full_cell_voltage == 4.2f, "Li-ion: 4.2 V full");
    check(config.rest_curve == espp::BatteryLion::rest_curve, "Li-ion: its rest curve");
    check(well_formed(espp::BatteryLion::rest_curve), "Li-ion: the curve rises from 0 to 1");
    espp::BatteryLion lion({.log_level = espp::Logger::Verbosity::ERROR});
    check_near(lion.soc_from_rest_voltage(3.80f), 50.0f, 0.01f, "Li-ion: 3.80 V is 50 %");
    check_near(lion.soc_from_rest_voltage(4.19f), 100.0f, 0.01f, "Li-ion: 4.19 V is 100 %");
    check_near(lion.soc_from_rest_voltage(3.00f), 0.0f, 0.01f, "Li-ion: 3.00 V is 0 %");
    espp::BatteryLipo lipo({.log_level = espp::Logger::Verbosity::ERROR});
    check(lion.soc_from_rest_voltage(3.80f) > lipo.soc_from_rest_voltage(3.80f) + 5.0f,
          "3.80 V: a Li-ion cell (its curve lower mid-charge) is fuller than a LiPo");
  }
}

// A 1S 1000 mAh LiPo with 0.15 ohm and a first-order polarization (50 mOhm,
// 60 s) charged at 500 mA to 4.2 V, held there until the current tapers below
// 50 mA, rested, then discharged at 300 mA. The estimate must follow the
// pack's true charge where a voltage-only reading cannot.
void test_simulated_cycle() {
  section("simulated CC / CV charge and discharge (LiPo)");
  const auto &curve = espp::BatteryLipo::rest_curve;
  Battery::Curve inverse;
  for (const auto &[volts, soc] : curve) {
    if (inverse.empty() || soc > inverse.back().first) {
      inverse.emplace_back(soc, volts);
    }
  }
  const auto ocv = [&](float soc) { return espp::piecewise_linear(inverse, soc); };
  constexpr float capacity_mah = 1000.0f, r_ohm = 0.15f, rp_ohm = 0.05f, tau_s = 60.0f;

  auto config = espp::BatteryLipo::default_config({.capacity_mah = capacity_mah});
  config.log_level = espp::Logger::Verbosity::ERROR;
  Sim sim(config);
  float soc = 0.2f;         // the pack's true charge
  float polarization = 0.f; // volts, across the RC
  // one second of the pack at ma (into it), read by the estimator; with how
  // far the estimate and the voltage alone are from the true charge
  struct Tick {
    Battery::State state{};
    float volts{0.0f};
    float error{0.0f};
    float voltage_only_error{0.0f};
  };
  const auto tick = [&](float ma, bool charger_on) {
    polarization += ((ma / 1000.0f) * rp_ohm - polarization) / tau_s;
    soc = std::clamp(soc + ma / 3600.0f / capacity_mah, 0.0f, 1.0f);
    const float volts = ocv(soc) + (ma / 1000.0f) * r_ohm + polarization;
    const auto state = sim.step(reading(volts, ma, charger_on));
    return Tick{
        .state = state,
        .volts = volts,
        .error = std::fabs(state.soc_percent - 100.0f * soc),
        .voltage_only_error = std::fabs(sim.battery.soc_from_rest_voltage(volts) - 100.0f * soc),
    };
  };

  auto t = tick(0.0f, false);
  auto s = t.state;
  float volts = t.volts;
  float worst_error = 0.0f, worst_voltage_only_error = 0.0f;
  check_near(s.soc_percent, 20.0f, 0.1f, "starts from the rest voltage (20 %)");
  // constant current to 4.2 V, then constant voltage until the taper
  int seconds = 0;
  bool constant_voltage = false;
  while (seconds < 4 * 3600) {
    float ma = 500.0f;
    constant_voltage = constant_voltage || volts >= 4.2f;
    if (constant_voltage) {
      // hold 4.2 V: the current that keeps it there
      ma = std::max(0.0f, (4.2f - ocv(soc) - polarization * (1.0f - 1.0f / tau_s)) /
                              (r_ohm + rp_ohm / tau_s) * 1000.0f);
      ma = std::min(ma, 500.0f);
    }
    t = tick(ma, true);
    s = t.state;
    volts = t.volts;
    worst_error = std::max(worst_error, t.error);
    worst_voltage_only_error = std::max(worst_voltage_only_error, t.voltage_only_error);
    seconds++;
    if (s.full) {
      break;
    }
  }
  check(s.full, "the taper ends the charge");
  check_near(s.soc_percent, 100.0f, 0.0f, "full: 100 %");
  check(soc > 0.97f, "and the pack really is (nearly) full");
  check(worst_error < 8.0f, "charging: the estimate stays within 8 % of the true charge");
  check(worst_voltage_only_error > 2.0f * worst_error,
        "where the voltage alone is off by more than twice that");
  std::printf("  (charge: %d s, worst error %.1f %%, voltage only %.1f %%)\n", seconds, worst_error,
              worst_voltage_only_error);

  // rest 10 min: still 100 % (the relaxed voltage reads high enough to hold)
  for (int i = 0; i < 600; i++) {
    s = tick(0.0f, false).state;
  }
  check(s.at_rest && s.full && s.soc_percent == 100.0f, "rested: holds 100 %");

  // discharge at 300 mA for 2 h: 60 % of the pack. The estimate runs a little
  // low: two current steps learn ~0.12 ohm of the pack's 0.15 (+ 0.05
  // polarization), and the pull follows the voltage that reads low
  float discharge_error = 0.0f, discharge_voltage_only_error = 0.0f;
  for (int i = 0; i < 2 * 3600; i++) {
    t = tick(-300.0f, false);
    s = t.state;
    discharge_error = std::max(discharge_error, t.error);
    discharge_voltage_only_error = std::max(discharge_voltage_only_error, t.voltage_only_error);
  }
  check(!s.full, "discharging: not full");
  check(discharge_error < 8.0f, "discharging: the estimate stays within 8 % of the true charge");
  check(discharge_voltage_only_error > 1.5f * discharge_error,
        "where the voltage alone is off by more than 1.5 times that");
  check_near(s.soc_percent, 100.0f * soc, 8.0f, "and ends near it");
  std::printf("  (discharge: worst error %.1f %%, voltage only %.1f %%, ends at %.1f %% for a true "
              "%.1f %%)\n",
              discharge_error, discharge_voltage_only_error, s.soc_percent, 100.0f * soc);
}

} // namespace

int main() {
  test_config();
  test_rest_curve();
  test_first_reading();
  test_rest();
  test_counting();
  test_voltage_bounds_and_pull();
  test_end_of_charge();
  test_discharge_after_full();
  test_resistance_learning();
  test_voltage_only();
  test_reset();
  test_presets();
  test_simulated_cycle();
  std::printf("battery: %d passed, %d failed\n", passes, failures);
  return failures == 0 ? 0 : 1;
}
