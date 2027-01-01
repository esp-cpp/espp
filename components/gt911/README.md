# GT911 I2C Touch Controller Component

[![Badge](https://components.espressif.com/components/espp/gt911/badge.svg)](https://components.espressif.com/components/espp/gt911)

The GT911 is a touch controller for touchscreens. The `Gt911` class reads its
touch points over I2C, and also whether the home button (if the panel has one)
is pressed. It implements `ITouchDevice` from the `touch` component, the
interface which the touch drivers of espp share. It talks to the chip through
the `write` and `read` functions in its `Config`, so it is not tied to one I2C
driver.

## Features

- `update()` asks the chip for new data and reads up to 5 touch points or the
  state of the home button.
- `touch_state()` returns all touch points of the last `update()`.
- `get_num_touch_points()` and `get_touch_point()` return their number and the
  first of them.
- `get_home_button_state()` returns whether the home button is pressed.
- The touch state is protected by a mutex, so one task can call `update()` while
  another one reads the state.
- Both I2C addresses of the chip can be used: `DEFAULT_ADDRESS_1` if its
  interrupt pin is low at power-on, `DEFAULT_ADDRESS_2` if the pin is high.

## Usage

With the `i2c` component for the bus:

```cpp
#include <chrono>
#include <thread>

#include "gt911.hpp"
#include "i2c.hpp"

using namespace std::chrono_literals;
using Gt911 = espp::Gt911;
espp::I2c i2c({
    .port = I2C_NUM_0,
    .sda_io_num = GPIO_NUM_18,
    .scl_io_num = GPIO_NUM_8,
    .sda_pullup_en = GPIO_PULLUP_ENABLE,
    .scl_pullup_en = GPIO_PULLUP_ENABLE,
});
bool is_address_1 = i2c.probe_device(Gt911::DEFAULT_ADDRESS_1);
uint8_t address = is_address_1 ? Gt911::DEFAULT_ADDRESS_1 : Gt911::DEFAULT_ADDRESS_2;
std::error_code ec;
auto device = i2c.add_device<uint8_t>({.device_address = address, .timeout_ms = 100}, ec);
if (!device) {
  fmt::print("Could not add the I2C device: {}\n", ec.message());
  return;
}
Gt911 gt911({.write = espp::make_i2c_addressed_write(device),
             .read = espp::make_i2c_addressed_read(device),
             .address = address});
while (true) {
  if (gt911.update(ec)) {
    auto state = gt911.touch_state();
    for (size_t i = 0; i < state.num_touch_points; i++) {
      fmt::print("touch {}: ({}, {})\n", i, state.points[i].x, state.points[i].y);
    }
  }
  std::this_thread::sleep_for(50ms);
}
```

Call `update()` regularly: the other functions only return what it has read. It
returns true only if the chip had new data. If it returns false, the state is
still the one from before.

## Example

The [example](./example) shows how to use the GT911 touch controller with ESP32.
It is designed to run on a LilyGo T-Deck (no home button) or the ESP32-S3-BOX-3
(with home button).
