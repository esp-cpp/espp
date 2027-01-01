# PI4IOE5V I2C GPIO Expander

[![Badge](https://components.espressif.com/components/espp/pi4ioe5v/badge.svg)](https://components.espressif.com/components/espp/pi4ioe5v)

The PI4IOE5V is an I2C GPIO expander with 8 pins, interrupts, and configurable
pull-up and pull-down resistors. The `Pi4ioe5v` class configures, reads and
writes the pins. Its register layout is the one of the PI4IOE5V6408. It talks to
the chip through the `write` and `write_then_read` functions in its `Config`, so
it is not tied to one I2C driver.

## Features

- `set_direction()` and `get_direction()` set and read the direction of the pins
  (1 = output, 0 = input).
- `output()` writes all output pins at once. `set_pins()` and `clear_pins()`
  change only the pins in the mask.
- `get_pins()` reads the pins, `get_output()` reads back the output register.
- `set_pull_resistor_for_pin()` selects a pull-up, a pull-down or no resistor.
- `set_output_high_impedance()` selects the outputs which are not driven
  (high impedance, high-Z).
- `set_interrupt_mask()`, `set_input_default()` and `get_interrupt_status()`
  select the pins with an interrupt, the level from which a change triggers it,
  and read which pins have triggered.
- `reset()`, `get_chip_id()`, `get_manufacturer_id()` and
  `get_firmware_revision()` reset and identify the chip.
- `ADDRESS_LOW` and `ADDRESS_HIGH` are the I2C addresses for the two levels of
  the address pin.

## Usage

With the `i2c` component for the bus:

```cpp
#include "i2c.hpp"
#include "pi4ioe5v.hpp"

espp::I2c i2c({
    .port = I2C_NUM_0,
    .sda_io_num = GPIO_NUM_8,
    .scl_io_num = GPIO_NUM_9,
    .sda_pullup_en = GPIO_PULLUP_ENABLE,
    .scl_pullup_en = GPIO_PULLUP_ENABLE,
});
std::error_code ec;
auto device = i2c.add_device<uint8_t>(
    {.device_address = espp::Pi4ioe5v::DEFAULT_ADDRESS}, ec);
if (!device) {
  fmt::print("Could not add the I2C device: {}\n", ec.message());
  return;
}
espp::Pi4ioe5v expander({
    .direction_mask = 0xF0, // upper 4 pins are outputs, lower 4 are inputs
    .interrupt_mask = 0xFF, // no interrupts
    .initial_output = 0xA0,
    .high_z_mask = 0x00,  // drive all outputs
    .pull_up_mask = 0x0F, // pull-ups on the inputs
    .write = espp::make_i2c_addressed_write(device),
    .write_then_read = espp::make_i2c_addressed_write_then_read(device),
    .auto_init = false,
});
if (!expander.initialize(ec)) {
  fmt::print("Could not initialize the expander: {}\n", ec.message());
  return;
}
expander.set_pins(0x10, ec); // pin 4 high, the others stay as they are
uint8_t pins = expander.get_pins(ec);
fmt::print("pins: {:#04x}\n", pins);
```

`initialize()` resets the chip first. After a reset all pins are high-Z, so set
`high_z_mask` in `Config` (or call `set_output_high_impedance()`) to drive the
outputs. If `auto_init` is left at true, the constructor calls `initialize()`
and logs an error if it fails.

## Example

The [example](./example) shows how to use the `Pi4ioe5v` component to
communicate (via I2C) with a PI4IOE5V I2C GPIO expander. It toggles the outputs
and prints the inputs.
