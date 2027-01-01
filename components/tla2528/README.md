# Tla2528 ADC Expander Peripheral Component

[![Badge](https://components.espressif.com/components/espp/tla2528/badge.svg)](https://components.espressif.com/components/espp/tla2528)

The Texas Instruments TLA2528 is a 12-bit, 8-channel, low-power, successive
approximation register (SAR) analog-to-digital converter (ADC). Each of its 8
channels can be a single-ended analog input, a digital input, or a digital
output. The chip can convert a single channel, or a sequence of them. The
`Tla2528` component talks to it over I2C, through the `write` and `read`
functions in its `Config`, so it is not tied to one I2C driver.

## Features

* Manual mode (the default): `get_mv()` converts one channel, and returns its
  voltage in mV
* Auto sequence mode: `get_all_mv()` and `get_all_mv_map()` convert all the
  analog inputs in one go
* Averages of 2 to 128 samples in the chip: `Config::oversampling_ratio`
* Digital inputs and outputs: `get_digital_input_value()`,
  `get_digital_input_values()`, `set_digital_output_value()`,
  `set_digital_output_mode()` (open-drain or push-pull)
* `calibrate()` to increase the accuracy, and `reset()`

## Usage

```cpp
#include "i2c.hpp"
#include "tla2528.hpp"

// make the I2C bus that the chip is on
espp::I2c i2c({.port = I2C_NUM_0,
               .sda_io_num = GPIO_NUM_8,
               .scl_io_num = GPIO_NUM_9,
               .sda_pullup_en = GPIO_PULLUP_ENABLE,
               .scl_pullup_en = GPIO_PULLUP_ENABLE});
std::error_code ec;
auto device = i2c.add_device<uint8_t>({.device_address = espp::Tla2528::DEFAULT_ADDRESS}, ec);
if (!device) {
  fmt::print("Could not add the I2C device: {}\n", ec.message());
  return;
}

using Channel = espp::Tla2528::Channel;
espp::Tla2528 tla(espp::Tla2528::Config{
    .avdd_volts = 3.3f, // the voltages are calculated from this
    .mode = espp::Tla2528::Mode::AUTO_SEQ,
    .analog_inputs = {Channel::CH0, Channel::CH1, Channel::CH2},
    .write = espp::make_i2c_addressed_write(device),
    .read = espp::make_i2c_addressed_read(device),
});
tla.calibrate(ec);

while (true) {
  auto voltages = tla.get_all_mv(ec);
  if (!ec) {
    fmt::print("CH0: {:.1f} mV, CH1: {:.1f} mV, CH2: {:.1f} mV\n", voltages[0], voltages[1],
               voltages[2]);
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(10));
}
```

`get_mv()` works only in the manual mode, and `get_all_mv()` and
`get_all_mv_map()` only in the auto sequence mode; otherwise they set the error
code. List the `analog_inputs` in ascending order, as the chip converts them in
that order.

## Example

The [example](./example) shows the use of the `Tla2528` component to communicate
with a TLA2528 I2C analog to digital converter using the I2C peripheral of the
ESP32.
