# FT5x06 I2C Touch Controller Component

[![Badge](https://components.espressif.com/components/espp/ft5x06/badge.svg)](https://components.espressif.com/components/espp/ft5x06)

The FT5x06 is a capacitive touch controller that supports up to 5 touch points.
The `Ft5x06` class reads it over I2C and keeps the last touch state. It
implements `ITouchDevice` from the `touch` component, the interface which the
touch drivers of espp share, so it can be used interchangeably with the others.
It talks to the chip through the `write` and `read_register` functions in its
`Config`, so it is not tied to one I2C driver.

## Features

- `update()` reads the number of touch points and the coordinates of each of
  them.
- `touch_state()` returns all touch points of the last `update()`.
- `get_num_touch_points()` and `get_touch_point()` return their number and the
  first of them.
- `read_gesture()` reads the gesture which the chip has detected: move up, down,
  left or right, zoom in or zoom out.
- The constructor writes the touch thresholds and the timing of the active and
  monitor modes to the chip.
- The touch state is protected by a mutex, so one task can call `update()` while
  another one reads the state.

## Usage

With the `i2c` component for the bus:

```cpp
#include <chrono>
#include <thread>

#include "ft5x06.hpp"
#include "i2c.hpp"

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
    {.device_address = espp::Ft5x06::DEFAULT_ADDRESS}, ec);
if (!device) {
  fmt::print("Could not add the I2C device: {}\n", ec.message());
  return;
}
espp::Ft5x06 ft5x06({.write = espp::make_i2c_addressed_write(device),
                     .read_register = espp::make_i2c_addressed_read_register(device)});
while (true) {
  if (ft5x06.update(ec)) {
    auto state = ft5x06.touch_state();
    for (size_t i = 0; i < state.num_touch_points; i++) {
      fmt::print("touch {}: ({}, {})\n", i, state.points[i].x, state.points[i].y);
    }
  }
  std::this_thread::sleep_for(50ms);
}
```

Call `update()` regularly: the touch state changes only then. It returns true
after every successful read, also if nothing touches the panel. Then the number
of touch points is 0. `read_gesture()` reads from the chip at each call.

## Example

This [example](./example) demonstrates how to use the FT5x06 touch controller
driver.
