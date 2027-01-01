# ADXL345 I2C 3-Axis Accelerometer

[![Badge](https://components.espressif.com/components/espp/adxl345/badge.svg)](https://components.espressif.com/components/espp/adxl345)

The ADXL345 is a 3-axis accelerometer. The `Adxl345` component communicates with
it over I2C: it reads the acceleration along the X, Y, and Z axes, and
configures the range, data rate, FIFO (the chip's sample buffer), interrupts,
and power modes. It uses the `write` and `read` functions in its `Config`, so it
is not tied to one I2C driver.

## Features

* `read()` returns the acceleration along the three axes, in g
* Ranges from ±2 g to ±16 g and data rates from 0.10 Hz to 3200 Hz, in the
  `Config` or with `set_range()` and `set_data_rate()`
* FIFO of up to 32 samples: `set_fifo_mode()` and `set_fifo_num_samples()` set
  it up, and `read_all()` returns all the samples in it
* Interrupts for new data, the FIFO, taps, activity, inactivity and free fall,
  each on the INT1 or the INT2 pin: `configure_interrupt()`,
  `set_interrupt_mapping()`, `set_interrupt_polarity()`,
  `get_interrupt_source()`
* Power modes: `set_low_power()`, `set_sleep_mode()`, `set_auto_sleep()`,
  `set_measurement_mode()`

There are no functions yet for the thresholds and times of the tap, activity,
inactivity and free fall detection.

## Usage

```cpp
#include "adxl345.hpp"
#include "i2c.hpp"

// make the I2C bus that the chip is on
espp::I2c i2c({.port = I2C_NUM_0,
               .sda_io_num = GPIO_NUM_8,
               .scl_io_num = GPIO_NUM_9});
std::error_code ec;
auto device = i2c.add_device<uint8_t>({.device_address = espp::Adxl345::DEFAULT_ADDRESS}, ec);
if (!device) {
  fmt::print("Could not add the I2C device: {}\n", ec.message());
  return;
}

// this also initializes the chip, and starts the measurement
espp::Adxl345 accel(espp::Adxl345::Config{
    .range = espp::Adxl345::RANGE_2G,
    .data_rate = espp::Adxl345::RATE_100_HZ,
    .write = espp::make_i2c_addressed_write(device),
    .read = espp::make_i2c_addressed_read(device),
});

while (true) {
  auto data = accel.read(ec);
  if (!ec) {
    fmt::print("x: {:.3f} g, y: {:.3f} g, z: {:.3f} g\n", data.x, data.y, data.z);
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
}
```

## Example

The [example](./example) shows the use of the `Adxl345` component to communicate
with an ADXL345 I2C 3-Axis accelerometer using the I2C peripheral of the ESP32.
It reads the samples from the FIFO in the handler of the chip's watermark
interrupt.
