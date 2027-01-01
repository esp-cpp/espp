# BQ27220 I2C Battery Fuel Gauge Component

[![Badge](https://components.espressif.com/components/espp/bq27220/badge.svg)](https://components.espressif.com/components/espp/bq27220)

The Texas Instruments BQ27220 is a single-cell Li-Ion battery fuel gauge (gas
gauge) that uses the compensated end-of-discharge voltage (CEDV) algorithm to
provide accurate state-of-charge and remaining-capacity information without
requiring the host to maintain a battery-learn cycle.

The `Bq27220` component reads the values that the chip reports over I2C. It uses
the `write` and `read` functions in its `Config`, so it is not tied to one I2C
driver.

## Features

* Battery voltage and temperature: `get_voltage_mv()`,
  `get_temperature_celsius()`
* Instantaneous and average current, and average power:
  `get_current_ma()`, `get_average_current_ma()`, `get_average_power_mw()`.
  They are positive while the battery charges, and negative while it discharges
* State of charge and state of health, in percent: `get_state_of_charge()`,
  `get_state_of_health()`
* Remaining, full-charge and design capacity: `get_remaining_capacity_mah()`,
  `get_full_charge_capacity_mah()`, `get_design_capacity_mah()`
* Estimated times: `get_time_to_empty_minutes()`, `get_time_to_full_minutes()`
* Cycle count and status flags: `get_cycle_count()`, `get_battery_status()`

## Usage

```cpp
#include "bq27220.hpp"
#include "i2c.hpp"

// make the I2C bus that the chip is on
espp::I2c i2c({.port = I2C_NUM_0,
               .sda_io_num = GPIO_NUM_8,
               .scl_io_num = GPIO_NUM_9});
std::error_code ec;
auto device = i2c.add_device<uint8_t>({.device_address = espp::Bq27220::DEFAULT_ADDRESS}, ec);
if (!device) {
  fmt::print("Could not add the I2C device: {}\n", ec.message());
  return;
}

espp::Bq27220 gauge({.write = espp::make_i2c_addressed_write(device),
                     .read = espp::make_i2c_addressed_read(device)});

while (true) {
  auto voltage = gauge.get_voltage_mv(ec);
  if (!ec) {
    fmt::print("voltage: {} mV\n", voltage);
  }
  auto charge = gauge.get_state_of_charge(ec);
  if (!ec) {
    fmt::print("state of charge: {} %\n", charge);
  }
  std::this_thread::sleep_for(std::chrono::seconds(1));
}
```

Each function sets or clears the error code, so check it after each call. The
component only reads from the chip. It does not configure it, so it has no
function to set the design capacity.

## Example

The [example](./example) shows how to use the BQ27220 driver to talk to the
BQ27220 and retrieve the current battery:
* Voltage (mV)
* Current (mA)
* State of Charge (%)
* Temperature (°C)
