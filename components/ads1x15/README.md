# Ads1x15 I2C ADC Expander

[![Badge](https://components.espressif.com/components/espp/ads1x15/badge.svg)](https://components.espressif.com/components/espp/ads1x15)

The ADS1015 and ADS1115 are I2C analog to digital converters (ADCs) with a
configurable gain and sampling rate. The `Ads1x15` component samples the
channels of either of them, and returns the voltage. It talks to the chip
through the `write` and `read` functions in its configuration, so it is not tied
to one I2C driver.

## Features

* `sample_mv()` samples one channel, 0 to 3, and returns its voltage in mV
* Both chips with the same class: construct it with an `Ads1015Config` or an
  `Ads1115Config`
* `Gain` for input ranges from ±0.256 V to ±6.144 V (the default)
* Sampling rates from 128 to 3300 samples per second for the ADS1015
  (`Ads1015Rate`), and from 8 to 860 for the ADS1115 (`Ads1115Rate`)

## Usage

```cpp
#include "ads1x15.hpp"
#include "i2c.hpp"

// make the I2C bus that the chip is on
espp::I2c i2c({.port = I2C_NUM_0,
               .sda_io_num = GPIO_NUM_8,
               .scl_io_num = GPIO_NUM_9});
std::error_code ec;
auto device = i2c.add_device<uint8_t>({.device_address = espp::Ads1x15::DEFAULT_ADDRESS}, ec);
if (!device) {
  fmt::print("Could not add the I2C device: {}\n", ec.message());
  return;
}

espp::Ads1x15 ads(espp::Ads1x15::Ads1015Config{
    .write = espp::make_i2c_addressed_write(device),
    .read = espp::make_i2c_addressed_read(device),
    .gain = espp::Ads1x15::Gain::ONE, // +/- 4.096 V
    .sample_rate = espp::Ads1x15::Ads1015Rate::SPS1600,
});

while (true) {
  float x_mv = ads.sample_mv(1, ec); // channel 1
  if (ec) {
    fmt::print("Could not read channel 1: {}\n", ec.message());
  } else {
    fmt::print("channel 1: {:.1f} mV\n", x_mv);
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(200));
}
```

`sample_mv()` starts one conversion and blocks until it is done. It does not
check the channel number. The channels are single-ended; there is no function
for a differential measurement between two of them.

## Example

The [example](./example) shows the use of the `Ads1x15` component to communicate
with an ADS1015 I2C analog to digital converter using the I2C peripheral of the
ESP32.

It uses the `task` component to periodically read two channels of analog data
from the ADS1015 and print them in CSV format.
