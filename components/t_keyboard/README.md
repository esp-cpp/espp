# LilyGo T-Keyboard Component

[![Badge](https://components.espressif.com/components/espp/t_keyboard/badge.svg)](https://components.espressif.com/components/espp/t_keyboard)

The T-Keyboard is the keypad of the LilyGo T-Deck. It is connected over I2C. The
`TKeyboard` class reads which key is currently pressed, and can call a function
for it. It talks to the keyboard through the `write` and `read` functions in its
`Config`, so it is not tied to one I2C driver.

Note: the t-keyboard (default firmware) doesn't use the interrupt output to
indicate when a new key is pressed. The driver polls it instead.

## Features

- Has its own task, which reads the keyboard at the `polling_interval` from
  `Config` (10 ms by default).
- Calls `key_cb` from that task each time it reads a key.
- `get_key()` returns the key of the last poll, or 0 if there was none.
- `start()` and `stop()` start and stop the task. With `auto_start` (the
  default) the constructor starts it.
- `read_key()` reads a key directly. It can be used only while the task does not
  run; otherwise it returns 0 and sets the error code.
- Alt+B on the keyboard toggles its backlight.

## Usage

With the `i2c` component for the bus:

```cpp
#include <chrono>
#include <thread>

#include <driver/gpio.h>

#include "i2c.hpp"
#include "t_keyboard.hpp"

using namespace std::chrono_literals;
// on the LilyGo T-Deck this pin must be high to power the peripherals
gpio_set_direction(GPIO_NUM_10, GPIO_MODE_OUTPUT);
gpio_set_level(GPIO_NUM_10, 1);
espp::I2c i2c({
    .port = I2C_NUM_0,
    .sda_io_num = GPIO_NUM_18,
    .scl_io_num = GPIO_NUM_8,
});
// wait until the keyboard has booted
while (!i2c.probe_device(espp::TKeyboard::DEFAULT_ADDRESS)) {
  std::this_thread::sleep_for(250ms);
}
std::error_code ec;
auto device = i2c.add_device<uint8_t>(
    {.device_address = espp::TKeyboard::DEFAULT_ADDRESS}, ec);
if (!device) {
  fmt::print("Could not add the I2C device: {}\n", ec.message());
  return;
}
espp::TKeyboard keyboard(
    {.write = espp::make_i2c_addressed_write(device),
     .read = espp::make_i2c_addressed_read(device),
     .key_cb = [](uint8_t key) { fmt::print("'{}' pressed\n", (char)key); }});
while (true) {
  std::this_thread::sleep_for(1s);
}
```

The callback runs in the task of the keyboard, so the next poll waits until it
returns. Keep the `TKeyboard` object alive for as long as keys are needed: its
task ends with it.

## Example

This [example](./example) shows how to get the user input (key presses) from the
LilyGo T-Keyboard. It is designed to run on a LilyGo T-Deck.
