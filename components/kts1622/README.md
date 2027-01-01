# KTS1622 I2C I/O Expander

[![Badge](https://components.espressif.com/components/espp/kts1622/badge.svg)](https://components.espressif.com/components/espp/kts1622)

The KTS1622 is an I/O expander with two ports of 8 pins each. The `Kts1622`
class configures its inputs, outputs, interrupts, etc. via a serial interface
such as I2C. It talks to the chip through the `write` and `write_then_read`
functions in its `Config`, so it is not tied to one I2C driver.

## Features

- `set_direction()` sets the direction of the pins (1 = input), and
  `set_polarity_inversion()` inverts inputs.
- `get_pins()` reads one port, or both as a 16-bit value.
- `output()` writes all output pins of a port. `set_pins()` and `clear_pins()`
  change only the pins in the mask. `get_output()` reads back the outputs.
- `set_pull_resistor_for_pin()` selects a pull-up, a pull-down or no resistor.
- `set_port_output_drive_mode()` makes the outputs of a port push-pull or
  open-drain.
- `enable_interrupt()`, `configure_interrupt()` and `clear_interrupt()` select
  the pins with an interrupt, its type (level, rising, falling or any edge), and
  clear it.
- `set_input_latch()` selects the inputs whose interrupt stays active until it
  is read, also if the pin returns to its original state before.
- Initial output values in `Config` are written before the direction is set, so
  that there are no glitches on the output pins.

## Usage

With the `i2c` component for the bus:

```cpp
#include "i2c.hpp"
#include "kts1622.hpp"

espp::I2c i2c({
    .port = I2C_NUM_0,
    .sda_io_num = GPIO_NUM_8,
    .scl_io_num = GPIO_NUM_9,
    .sda_pullup_en = GPIO_PULLUP_ENABLE,
    .scl_pullup_en = GPIO_PULLUP_ENABLE,
});
std::error_code ec;
auto device = i2c.add_device<uint8_t>(
    {.device_address = espp::Kts1622::DEFAULT_ADDRESS}, ec);
if (!device) {
  fmt::print("Could not add the I2C device: {}\n", ec.message());
  return;
}
using Kts1622 = espp::Kts1622;
Kts1622 kts1622({
    .port_0_direction_mask = 0xFF, // P0_0 - P0_7 are inputs
    .port_1_direction_mask = 0x00, // P1_0 - P1_7 are outputs
    .port_1_initial_output = 0x00,
    .write = espp::make_i2c_addressed_write(device),
    .write_then_read = espp::make_i2c_addressed_write_then_read(device),
    .auto_init = false,
});
if (!kts1622.initialize(ec)) {
  return;
}
kts1622.set_pull_resistor_for_pin(Kts1622::Port::PORT0, 0xFF,
                                  Kts1622::PullResistor::PULL_UP, ec);
kts1622.set_pins(Kts1622::Port::PORT1, (1 << 3), ec); // P1_3 high
uint16_t pins = kts1622.get_pins(ec); // P0_0 is bit 0, P1_7 is bit 15
fmt::print("pins: {:#06x}\n", pins);
```

The class does not poll the chip: each call of `get_pins()` reads it. If
`auto_init` is left at true, the constructor calls `initialize()` and logs an
error if it fails. The input debounce and the output drive strength of the chip
cannot be configured with this class yet.

## Example

This [example](./example) shows how to use the `Kts1622` component to
communicate (via I2C) with a KTS1622 I2C digital IO expander.
