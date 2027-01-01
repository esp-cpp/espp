# LP5817 - RGB LED Driver (I2C)

[![Badge](https://components.espressif.com/components/espp/lp5817/badge.svg)](https://components.espressif.com/components/espp/lp5817)

This component provides a C++ driver for the TI LP5817 RGB LED driver over I2C,
implemented using `espp::BasePeripheral`. The chip has three outputs, for
example for the red, green and blue part of an RGB LED. The driver talks to it
through the `write` and `write_then_read` functions in its `Config`, so it is
not tied to one I2C driver.

## Features

- 3 LED channels (R, G, B), each with an 8-bit current (`set_dot_current()`,
  also named `set_brightness()`) and an 8-bit PWM value (`set_manual_pwm()`).
  `set_rgb()` and `set_rgb_pwm()` set all three at once. Values are 0 to 255, or
  0 to 1 as `float`.
- `set_max_current()` selects the maximum current of all channels, 25.5 mA or
  51 mA.
- Programmable fade (ramp) times from 50 ms to 8 s with `set_fade_time()`,
  switched on per channel with `set_fade_enable()`.
- Linear or exponential dimming per channel
  (`set_exponential_dimming_enable()`), for channels with fading switched on.
- `enable()` and `shutdown()` for the whole chip, `set_output_enable()` for one
  channel.
- `is_por_flag_set()` and `is_tsd_flag_set()` report a power-on reset and a
  thermal shutdown, `clear_flags()` clears both.

## Usage

```cpp
#include "i2c.hpp"
#include "lp5817.hpp"

espp::I2c i2c({
    .sda_io_num = GPIO_NUM_8,
    .scl_io_num = GPIO_NUM_9,
    .sda_pullup_en = GPIO_PULLUP_ENABLE,
    .scl_pullup_en = GPIO_PULLUP_ENABLE,
});
std::error_code ec;
auto device = i2c.add_device<uint8_t>({.device_address = espp::Lp5817::DEFAULT_ADDRESS}, ec);
if (!device) {
  fmt::print("Failed to add the I2C device: {}\n", ec.message());
  return;
}
espp::Lp5817 lp({.device_address = espp::Lp5817::DEFAULT_ADDRESS,
                 .write = espp::make_i2c_addressed_write(device),
                 .write_then_read = espp::make_i2c_addressed_write_then_read(device)});

lp.set_max_current(espp::Lp5817::GlobalMaxCurrent::MA_25_5, ec);
lp.set_fade_time(espp::Lp5817::FadeTime::TIME_300MS, ec);
using Channel = espp::Lp5817::Channel;
for (auto channel : {Channel::OUT0, Channel::OUT1, Channel::OUT2}) {
  lp.set_output_enable(channel, true, ec);
  lp.set_fade_enable(channel, true, ec);
}
// the settings above take effect with update()
lp.update(ec);

// about a third of the maximum current, then fade to orange within 300 ms
lp.set_rgb(0.3f, 0.3f, 0.3f, ec);
lp.set_rgb_pwm(1.0f, 0.5f, 0.0f, ec);
if (ec) {
  fmt::print("Failed to set the color: {}\n", ec.message());
}
```

The constructor enables the chip and resets it to its defaults, unless
`auto_init` is false. Each call sets or clears `ec`, and the functions which set
something also return false when they fail: check each call that matters to you.

## Example

The [example](./example) shows how to initialize the chip, set the current and
the fade time, and fade an RGB LED in and out in a task.
