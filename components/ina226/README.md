# INA226 I2C Current/Power Monitor

[![Badge](https://components.espressif.com/components/espp/ina226/badge.svg)](https://components.espressif.com/components/espp/ina226)

The TI INA226 is a current and power monitor: it measures the voltage across a
shunt resistor and the voltage of the bus, and calculates the current and the
power. The `Ina226` component provides simple APIs to configure the chip and to
read these values over I2C. It derives from `espp::BasePeripheral` and uses
8-bit register addressing. The bus functions are in its `Config`, so it is not
tied to one I2C driver.

## Features

* Values in volts, amps and watts: `bus_voltage_volts()`,
  `shunt_voltage_volts()`, `current_amps()`, `power_watts()`
* Averaging of 1 to 1024 samples, conversion times from 140 µs to 8.244 ms, and
  operating mode (continuous, triggered or off), in the `Config` or with
  `configure()`
* `calibrate()` for the shunt resistor and the resolution of the current
* `conversion_ready()` says whether there is a new value, and
  `conversion_time_us()` how long one takes
* Initialization checks the manufacturer and die IDs, which `manufacturer_id()`
  and `die_id()` return

## Usage

```cpp
#include "i2c.hpp"
#include "ina226.hpp"

// make the I2C bus that the chip is on
espp::I2c i2c({.port = I2C_NUM_0,
               .sda_io_num = GPIO_NUM_8,
               .scl_io_num = GPIO_NUM_9});
std::error_code ec;
auto device = i2c.add_device<uint8_t>({.device_address = espp::Ina226::DEFAULT_ADDRESS}, ec);
if (!device) {
  fmt::print("Could not add the I2C device: {}\n", ec.message());
  return;
}

espp::Ina226 ina({.current_lsb = 0.001f,         // 1 mA per bit
                  .shunt_resistance_ohms = 0.1f, // the resistor on the board
                  .write = espp::make_i2c_addressed_write(device),
                  .write_then_read = espp::make_i2c_addressed_write_then_read(device)});

// the values are 0 until the first conversion is complete
while (!ina.conversion_ready(ec) && !ec) {
  std::this_thread::sleep_for(std::chrono::milliseconds(5));
}
if (ec) {
  fmt::print("Could not read the INA226: {}\n", ec.message());
  return;
}

float volts = ina.bus_voltage_volts(ec);
if (!ec) {
  fmt::print("bus voltage: {:.3f} V\n", volts);
}
float amps = ina.current_amps(ec);
if (!ec) {
  fmt::print("current: {:.3f} A\n", amps);
}
```

`shunt_resistance_ohms` has to be that of your board, or the current and the
power are wrong. A smaller `current_lsb` gives a finer resolution, but a smaller
maximum current. Each function sets or clears the error code, so check it after
each call.

## Example

The [example](./example) shows how to use the `Ina226` component to read bus
voltage, current, and power via I2C.

## Host tests

`test/ina226_host_test.cpp` runs the driver against a fake I2C bus
(`test/include/fake_i2c_bus.hpp`): the start-up sequence (both ID checks, reset,
configuration, calibration), the CONFIG field layout and the scaling of every
reading per the datasheet, the conversion-ready flag, and error handling. From
the repository root: `./run_host_tests.sh ina226`.
