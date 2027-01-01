# Ads7138 I2C ADC Expander

[![Badge](https://components.espressif.com/components/espp/ads7138/badge.svg)](https://components.espressif.com/components/espp/ads7138)

The Texas Instruments ADS7138 is a 12-bit, 8-channel, low-power, successive
approximation register (SAR) analog-to-digital converter (ADC). Each of its 8
channels can be a single-ended analog input, a digital input, or a digital
output. The chip can do a single conversion, or convert continuously on its own.
The `Ads7138` component talks to it over I2C, through the `write` and `read`
functions in its `Config`, so it is not tied to one I2C driver.

## Features

* Voltage of one channel or of all the analog inputs, in mV: `get_mv()`,
  `get_all_mv()`, `get_all_mv_map()`
* Autonomous mode (the default), in which these functions read the most recent
  values, and manual mode, in which `get_mv()` starts a conversion and waits for
  it
* Averages of 2 to 128 samples in the chip: `Config::oversampling_ratio`
* Digital inputs and outputs: `get_digital_input_value()`,
  `get_digital_input_values()`, `set_digital_output_value()`,
  `set_digital_output_mode()` (open-drain or push-pull)
* Events at the chip's ALERT pin, such as a digital input that goes low:
  `configure_alert()`, `set_digital_alert()`, `get_event_data()`
* `calibrate()` to increase the accuracy, and `reset()`

## Usage

```cpp
#include "ads7138.hpp"
#include "i2c.hpp"

// make the I2C bus that the chip is on
espp::I2c i2c({.port = I2C_NUM_0,
               .sda_io_num = GPIO_NUM_8,
               .scl_io_num = GPIO_NUM_9});
std::error_code ec;
auto device = i2c.add_device<uint8_t>({.device_address = espp::Ads7138::DEFAULT_ADDRESS}, ec);
if (!device) {
  fmt::print("Could not add the I2C device: {}\n", ec.message());
  return;
}

using Channel = espp::Ads7138::Channel;
espp::Ads7138 ads(espp::Ads7138::Config{
    .avdd_volts = 3.3f, // the voltages are calculated from this
    .mode = espp::Ads7138::Mode::AUTONOMOUS,
    .analog_inputs = {Channel::CH1, Channel::CH3},
    .digital_inputs = {Channel::CH5},
    .digital_outputs = {Channel::CH7},
    .oversampling_ratio = espp::Ads7138::OversamplingRatio::OSR_32,
    .write = espp::make_i2c_addressed_write(device),
    .read = espp::make_i2c_addressed_read(device),
});
ads.calibrate(ec);

auto voltages = ads.get_all_mv_map(ec);
if (!ec) {
  fmt::print("CH1: {:.1f} mV, CH3: {:.1f} mV\n", voltages[Channel::CH1],
             voltages[Channel::CH3]);
}

// show the state of the digital input on the digital output
bool is_high = ads.get_digital_input_value(Channel::CH5, ec);
if (!ec) {
  ads.set_digital_output_value(Channel::CH7, is_high, ec);
}
```

`get_all_mv()` returns the voltages in the order of the channel numbers. It and
`get_all_mv_map()` are for the autonomous mode. Manual mode needs an
`oversampling_ratio` other than `NONE`. The analog values need
`Config::statistics_enabled`, which is on by default.

## Example

The [example](./example) shows the use of the `Ads7138` component to communicate
with an ADS7138 I2C analog to digital converter using the I2C peripheral of the
ESP32.
