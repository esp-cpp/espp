# CST816 I2C Touch Controller Component

[![Badge](https://components.espressif.com/components/espp/cst816/badge.svg)](https://components.espressif.com/components/espp/cst816)

The CST816 is a touch controller for touchscreens. The `Cst816` class reads it
over I2C and keeps the last touch state. It implements `ITouchDevice` from the
`touch` component, the interface which the touch drivers of espp share. It talks
to the chip through the `write` and `read` functions in its `Config`, so it is
not tied to one I2C driver.

## Features

- `update()` reads the touch data from the chip. The driver reads one touch
  point.
- `get_touch_point()` and `get_num_touch_points()` return the coordinates and
  the number of touches of the last `update()`.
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

#include "cst816.hpp"
#include "i2c.hpp"

using namespace std::chrono_literals;
espp::I2c i2c({
    .port = I2C_NUM_0,
    .sda_io_num = GPIO_NUM_38,
    .scl_io_num = GPIO_NUM_39,
    .sda_pullup_en = GPIO_PULLUP_ENABLE,
    .scl_pullup_en = GPIO_PULLUP_ENABLE,
});
std::error_code ec;
auto device = i2c.add_device<uint8_t>(
    {.device_address = espp::Cst816::DEFAULT_ADDRESS, .timeout_ms = 100}, ec);
if (!device) {
  fmt::print("Could not add the I2C device: {}\n", ec.message());
  return;
}
espp::Cst816 cst816({.write = espp::make_i2c_addressed_write(device),
                     .read = espp::make_i2c_addressed_read(device)});
while (true) {
  if (cst816.update(ec)) {
    uint8_t num_touch_points = 0;
    uint16_t x = 0, y = 0;
    cst816.get_touch_point(&num_touch_points, &x, &y);
    fmt::print("num_touch_points: {}, x: {}, y: {}\n", num_touch_points, x, y);
  }
  std::this_thread::sleep_for(50ms);
}
```

The chip does not always answer on I2C, only for a short time after an event. In
between `update()` returns false and sets the error code. It is better to
connect the interrupt (IRQ) line of the chip to a GPIO, for example with the
`interrupt` component, and to call `update()` when the line is asserted.

## Example

The [example](./example) shows how to use the CST816 touch controller with
ESP32. It is designed to run on a [Matouch Rotary
Display](https://wiki.makerfabs.com/MaTouch_ESP32_S3_Rotary_IPS_Display_1.28_GC9A01.html).
