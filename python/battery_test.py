"""Battery test for the espp python bindings.

The binding surface of espp.Battery and its presets (espp.BatteryLipo,
espp.BatteryLion): the Config / Reading / State structs and their keyword
arguments (durations as datetime.timedelta, curves as lists of
(volts, SoC) tuples), both update() overloads (now, and at a given steady-clock
time, also a timedelta), the presets inheriting Battery's methods, and a short
charge - full - discharge run on a simulated clock. The estimator itself is
tested in C++ (pc/tests/battery.cpp); this checks that python reaches it.

Exit code 0 on full pass, 1 on any failure.
"""

import gc
import sys
from datetime import timedelta

import espp

failures = 0


def check(condition, what):
    global failures
    if condition:
        print(f"PASS {what}")
    else:
        failures += 1
        print(f"FAIL {what}")


def near(value, expected, tolerance=1e-3):
    return abs(value - expected) <= tolerance


def main() -> int:
    # Config: keyword arguments, defaults, curves and durations
    config = espp.Battery.Config(
        name="python pack",
        capacity_mah=2000.0,
        rest_curve=[(3.0, 0.0), (4.2, 1.0)],  # 3.6 V: 50 %
        resistance_learn_rate=0.0,
        voltage_correction_time=timedelta(0),
        rest_time=timedelta(seconds=30),
        log_level=espp.Logger.Verbosity.error,
    )
    check(config.num_cells == 1 and near(config.full_cell_voltage, 4.2), "Config defaults")
    check(config.rest_time == timedelta(seconds=30), "Config durations are timedeltas")
    check(len(config.rest_curve) == 2 and near(config.rest_curve[1][0], 4.2),
          "Config curves are (volts, SoC) lists")

    battery = espp.Battery(config)
    check(battery.config().name == "python pack", "config().name")
    # the name is the Config's own string, not a view of a python str that goes away
    named = espp.Battery.Config(log_level=espp.Logger.Verbosity.error)
    named.name = "".join(["pack", str(7)])  # a temporary str
    gc.collect()
    check(named.name == "pack7" and espp.Battery(named).config().name == "pack7",
          "Config.name outlives the str it was set from")
    check(near(battery.config().full_current_ma, 100.0), "config() fills in the full current")
    check(near(battery.soc_from_rest_voltage(3.6), 50.0), "soc_from_rest_voltage")

    # update(reading): now
    state = battery.update(espp.Battery.Reading(voltage_v=3.6, charge_current_ma=0.0))
    check(near(state.soc_percent, 50.0), "update(reading) at the steady clock's now")
    check(isinstance(state, espp.Battery.State), "update() returns a State")
    battery.reset()
    check(battery.state().soc_percent == 0.0, "reset() empties the state")

    # update(reading, now): a simulated clock (a timedelta from the clock's epoch)
    t = timedelta(hours=1)
    step = timedelta(seconds=1)

    def update(volts, milliamps, charger_on=False, complete=False):
        nonlocal t
        t += step
        return battery.update(
            espp.Battery.Reading(voltage_v=volts, charge_current_ma=milliamps,
                                 charger_on=charger_on, charge_complete=complete), t)

    state = update(3.7, 1000.0, charger_on=True)  # rests at 3.6 V: 50 %
    check(near(state.soc_percent, 50.0) and state.charging, "charging from 50 %")
    for _ in range(360):
        state = update(4.0, 1000.0, charger_on=True)
    check(near(state.counted_mah, 99.0, 0.01), "360 s at 1 A counts 99 mAh (99 % efficient)")
    check(near(state.soc_percent, 54.95, 0.01), "and moves the estimate 4.95 %")
    state = update(4.19, 50.0, charger_on=True, complete=True)
    check(state.full and state.soc_percent == 100.0, "the charger's report: full")
    state = update(3.95, -300.0)
    check(state.full, "a moment of discharge keeps the 100 % hold")
    for _ in range(600):
        state = update(3.95, -300.0)
    # 600 s at 300 mA = 50 mAh: past the 1 % (20 mAh) that ends the hold
    check(not state.full, "discharging 1 % of the capacity ends it")
    check(near(state.soc_percent, 100.0 - 2.5, 0.05), "and counts down from 100 %")

    # the presets: their own Config, Battery's methods
    lipo = espp.BatteryLipo(espp.BatteryLipo.Config(num_cells=2, capacity_mah=1500.0))
    check(isinstance(lipo, espp.Battery), "BatteryLipo is a Battery")
    check(near(lipo.soc_from_rest_voltage(7.68), 50.0, 0.01), "BatteryLipo 2S: 7.68 V is 50 %")
    check(lipo.config().name == "BatteryLipo" and near(lipo.config().capacity_mah, 1500.0),
          "BatteryLipo config()")
    check(near(lipo.update(espp.Battery.Reading(voltage_v=8.4)).soc_percent, 100.0, 0.01),
          "BatteryLipo update()")
    check(espp.BatteryLipo.rest_curve[0] == espp.BatteryLipo.default_config(
        espp.BatteryLipo.Config()).rest_curve[0], "BatteryLipo.rest_curve / default_config()")
    lion = espp.BatteryLion(espp.BatteryLion.Config())
    check(isinstance(lion, espp.Battery), "BatteryLion is a Battery")
    check(near(lion.soc_from_rest_voltage(3.80), 50.0, 0.01), "BatteryLion: 3.80 V is 50 %")
    check(near(lion.config().capacity_mah, 2000.0), "BatteryLion: 2000 mAh by default")

    print(f"battery: {'all passed' if failures == 0 else f'{failures} failed'}")
    return 0 if failures == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
