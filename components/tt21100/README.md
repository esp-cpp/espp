# TT21100 I2C Touch Controller Peripheral Component

[![Badge](https://components.espressif.com/components/espp/tt21100/badge.svg)](https://components.espressif.com/components/espp/tt21100)

The TT21100 is a touch controller that supports up to 10 touch points, with both
mutual and self capacitance sensing. It can be found in the ESP32-S3-BOX. The
`Tt21100` class reads its touch and button reports over I2C. It implements
`ITouchDevice` from the `touch` component, the interface which the touch drivers
of espp share. It only reads from the chip, through the `read` function in its
`Config`, so it is not tied to one I2C driver.

## Features

- `update()` reads the next report and returns true if it was a touch or a
  button report.
- Touch reports with up to two touch points are used. The driver ignores longer
  ones.
- `touch_state()` returns all touch points of the last touch report.
- `get_num_touch_points()` and `get_touch_point()` return their number and the
  first of them.
- `get_home_button_state()` returns whether the home button is pressed.
- The touch state is protected by a mutex, so one task can call `update()` while
  another one reads the state.

## Usage

With the `i2c` component for the bus:

```cpp
#include <chrono>
#include <thread>

#include "i2c.hpp"
#include "tt21100.hpp"

using namespace std::chrono_literals;
espp::I2c i2c({
    .port = I2C_NUM_0,
    .sda_io_num = GPIO_NUM_8,
    .scl_io_num = GPIO_NUM_18,
    .sda_pullup_en = GPIO_PULLUP_ENABLE,
    .scl_pullup_en = GPIO_PULLUP_ENABLE,
});
std::error_code ec;
auto device = i2c.add_device<uint8_t>(
    {.device_address = espp::Tt21100::DEFAULT_ADDRESS}, ec);
if (!device) {
  fmt::print("Could not add the I2C device: {}\n", ec.message());
  return;
}
espp::Tt21100 tt21100({.read = espp::make_i2c_addressed_read(device)});
while (true) {
  if (tt21100.update(ec)) {
    uint8_t num_touch_points = 0;
    uint16_t x = 0, y = 0;
    tt21100.get_touch_point(&num_touch_points, &x, &y);
    bool home_pressed = tt21100.get_home_button_state();
    fmt::print("num_touch_points: {}, x: {}, y: {}, home button: {}\n",
               num_touch_points, x, y, home_pressed);
  }
  std::this_thread::sleep_for(50ms);
}
```

The constructor waits for the chip to be ready and blocks while it does so: it
reads from the chip up to 10 times, 20 ms apart. After that, call `update()`
regularly: the other functions only return what it has read.

## Example

The [example](./example) demonstrates how to use the TT21100 driver. It is
designed to work with the ESP32-S3-BOX dev board, but can be adapted to work
with other boards which have a TT21100 chip.
