# CHSC6X I2C Touch Controller Component

[![Badge](https://components.espressif.com/components/espp/chsc6x/badge.svg)](https://components.espressif.com/components/espp/chsc6x)

The CHSC6X is a touch controller for touchscreens. The `Chsc6x` class reads it
over I2C and keeps the last touch state, to see where the user is touching. It
implements `ITouchDevice` from the `touch` component, the interface which the
touch drivers of espp share. It talks to the chip through the `write` and `read`
functions in its `Config`, so it is not tied to one I2C driver.

## Features

- `update()` reads the touch data from the chip: one touch point, with one byte
  for each coordinate.
- `get_touch_point()` and `get_num_touch_points()` return the coordinates and
  the number of touches (0 or 1) of the last `update()`.
- `touch_state()` returns the same data as a `TouchState`, the type which all
  touch drivers of espp use.
- The touch state is protected by a mutex, so one task can call `update()` while
  another one reads the state.
- The I2C address can be set in `Config`. It is `DEFAULT_ADDRESS` if it is left
  out.

## Usage

With the `i2c` component for the bus:

```cpp
#include <chrono>
#include <thread>

#include "chsc6x.hpp"
#include "i2c.hpp"

using namespace std::chrono_literals;
espp::I2c i2c({
    .port = I2C_NUM_0,
    .sda_io_num = GPIO_NUM_5,
    .scl_io_num = GPIO_NUM_6,
    .sda_pullup_en = GPIO_PULLUP_ENABLE,
    .scl_pullup_en = GPIO_PULLUP_ENABLE,
});
std::error_code ec;
auto device = i2c.add_device<uint8_t>(
    {.device_address = espp::Chsc6x::DEFAULT_ADDRESS, .timeout_ms = 100}, ec);
if (!device) {
  fmt::print("Could not add the I2C device: {}\n", ec.message());
  return;
}
espp::Chsc6x chsc6x({.write = espp::make_i2c_addressed_write(device),
                     .read = espp::make_i2c_addressed_read(device)});
while (true) {
  if (chsc6x.update(ec)) {
    uint8_t num_touch_points = 0;
    uint16_t x = 0, y = 0;
    chsc6x.get_touch_point(&num_touch_points, &x, &y);
    fmt::print("num_touch_points: {}, x: {}, y: {}\n", num_touch_points, x, y);
  }
  std::this_thread::sleep_for(50ms);
}
```

Call `update()` regularly: the other functions only return what it has read. It
returns true after every successful read, also if nothing touches the panel.

## Example

The [example](./example) shows how to use the CHSC6X touch controller with
ESP32. It is designed to run on a Seeed Studio Round Display.
