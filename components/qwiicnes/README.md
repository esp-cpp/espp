# QwiicNES Peripheral Component

[![Badge](https://components.espressif.com/components/espp/qwiicnes/badge.svg)](https://components.espressif.com/components/espp/qwiicnes)

The `QwiicNes` class is a driver for the [SparkFun Qwiic NES
Controller](https://www.sparkfun.com/products/retired/18038), a board which
reads the buttons of an NES controller and reports them over I2C. The driver
talks to the board through the `write` and `read_register` functions in its
`Config`, so it is not tied to one I2C driver.

## Features

- Reads all eight buttons: A, B, select, start, up, down, left and right.
- `update()` reads the accumulator of the board. It has every button which was
  pressed since the last read, so a short press between two calls is not lost.
- `get_button_state()` returns the result of the last `update()` as a
  `ButtonState`, which can be compared and can be printed with `fmt`.
- `is_pressed()` checks one button, either in the result of the last `update()`
  or in a byte from `read_current_state()`.
- `read_current_state()` reads the buttons which are pressed at this moment. It
  does not change the state from `update()`.
- `read_address()` and `update_address()` read and change the I2C address of the
  board.

## Usage

With the `i2c` component for the bus:

```cpp
#include <chrono>
#include <thread>

#include "i2c.hpp"
#include "qwiicnes.hpp"

using namespace std::chrono_literals;
espp::I2c i2c({
    .port = I2C_NUM_0,
    .sda_io_num = GPIO_NUM_8,
    .scl_io_num = GPIO_NUM_9,
});
std::error_code ec;
auto device = i2c.add_device<uint8_t>(
    {.device_address = espp::QwiicNes::DEFAULT_ADDRESS}, ec);
if (!device) {
  fmt::print("Could not add the I2C device: {}\n", ec.message());
  return;
}
espp::QwiicNes qwiicnes(
    {.write = espp::make_i2c_addressed_write(device),
     .read_register = espp::make_i2c_addressed_read_register(device)});
while (true) {
  qwiicnes.update(ec);
  if (!ec && qwiicnes.is_pressed(espp::QwiicNes::Button::START)) {
    fmt::print("start is pressed, all buttons: {}\n", qwiicnes.get_button_state());
  }
  std::this_thread::sleep_for(50ms);
}
```

Call `update()` regularly: `get_button_state()` and `is_pressed(button)` only
return what the last call has read. The functions from
`make_i2c_addressed_write()` and `make_i2c_addressed_read_register()` belong to
one device on the bus, so after `update_address()` they still use the old
address: add a device with the new address to the bus, and make a new `QwiicNes`
with the functions of that one.

## Example

The [example](./example) demonstrates the use of the QwiicNES component to read
the state of a NES controller and print it to the serial console.
