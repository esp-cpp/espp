# AW9523 I2C I/O Expander and LED Driver

[![Badge](https://components.espressif.com/components/espp/aw9523/badge.svg)](https://components.espressif.com/components/espp/aw9523)

The AW9523 is an I/O expander and LED driver with two ports of 8 pins each. The
`Aw9523` class configures its inputs, outputs, interrupts, etc. via a serial
interface such as I2C. It also supports dimming control for LEDs attached to the
expander's port pins, when those pins are configured into a special LED mode. It
talks to the chip through the `write` and `write_then_read` functions in its
`Config`, so it is not tied to one I2C driver.

## Features

- `set_direction()` sets the direction of the pins (1 = input).
- `get_pins()` reads one port, or both as a 16-bit value.
- `output()` writes all output pins of a port. `set_pins()` and `clear_pins()`
  change only the pins in the mask. `get_output()` reads back the outputs.
- `configure_led()` selects the pins in LED mode (0 = LED, 1 = GPIO), and
  `led()` sets the brightness of one of them, from 0 to 255.
- `configure_global_control()` sets the maximum LED current (full, 75%, 50% or
  25%) and makes the outputs of port 0 open-drain or push-pull.
- `set_interrupt()` selects the pins which interrupt on change (0 = interrupt).
  It is enabled for all pins unless the masks in `Config` say otherwise.

## Usage

With the `i2c` component for the bus:

```cpp
#include "aw9523.hpp"
#include "i2c.hpp"

espp::I2c i2c({
    .port = I2C_NUM_0,
    .sda_io_num = GPIO_NUM_8,
    .scl_io_num = GPIO_NUM_9,
    .sda_pullup_en = GPIO_PULLUP_ENABLE,
    .scl_pullup_en = GPIO_PULLUP_ENABLE,
});
std::error_code ec;
// the lower 2 bits are the address pins AD1 and AD0, here both are high
static constexpr uint8_t address = espp::Aw9523::DEFAULT_ADDRESS | 0b11;
auto device = i2c.add_device<uint8_t>({.device_address = address}, ec);
if (!device) {
  fmt::print("Could not add the I2C device: {}\n", ec.message());
  return;
}
espp::Aw9523 aw9523({
    .device_address = address,
    .port_0_direction_mask = 0b00111111, // P0_0 - P0_5 are inputs
    .port_1_direction_mask = 0b00000011, // P1_0 and P1_1 are inputs
    .write = espp::make_i2c_addressed_write(device),
    .write_then_read = espp::make_i2c_addressed_write_then_read(device),
    .auto_init = false,
});
aw9523.initialize(ec);
if (ec) {
  return;
}
static constexpr uint16_t led_pin = (1 << 13); // P1_5
aw9523.configure_led(static_cast<uint16_t>(~led_pin), ec);
aw9523.led(led_pin, 128, ec);
uint16_t pins = aw9523.get_pins(ec); // P0_0 is bit 0, P1_7 is bit 15
fmt::print("pins: {:#06x}\n", pins);
```

The class does not poll the chip: each call of `get_pins()` reads it. If
`auto_init` is left at true, the constructor calls `initialize()` and logs an
error if it fails.

## Example

The [example](./example) shows how to use the `Aw9523` component to communicate
(via I2C) with an AW9523 I2C digital IO expander and LED driver.
