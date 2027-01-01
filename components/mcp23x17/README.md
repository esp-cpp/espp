# MCP23x17 I/O Expander

[![Badge](https://components.espressif.com/components/espp/mcp23x17/badge.svg)](https://components.espressif.com/components/espp/mcp23x17)

The MCP23x17 (MCP23017, MCP23S17) is an I/O expander with two ports of 8 pins
each. The `Mcp23x17` class configures its inputs, outputs, interrupts, etc. via
a serial interface such as SPI or I2C. It talks to the chip through the `write`
and `read_register` functions in its `Config`, so it is not tied to one bus
driver.

## Features

- `set_direction()` sets the direction of the pins of a port (1 = input).
- `get_pins()` reads one port, or both as a 16-bit value. `set_pins()` writes
  all output pins of a port.
- `set_pull_up()` enables the internal pull-up resistors (100 kOhm), and
  `set_input_polarity()` inverts inputs.
- `set_interrupt_on_change()` and `set_interrupt_on_value()` select the pins
  which trigger an interrupt, on any change or if they differ from a given
  value.
- `get_interrupt_capture()` returns the pins as they were at the time of the
  interrupt.
- `set_interrupt_mirror()` connects the two interrupt pins internally, and
  `set_interrupt_polarity()` makes them active-high or active-low.

## Usage

With the `i2c` component for the bus:

```cpp
#include "i2c.hpp"
#include "mcp23x17.hpp"

espp::I2c i2c({
    .port = I2C_NUM_0,
    .sda_io_num = GPIO_NUM_8,
    .scl_io_num = GPIO_NUM_9,
    .sda_pullup_en = GPIO_PULLUP_ENABLE,
    .scl_pullup_en = GPIO_PULLUP_ENABLE,
});
std::error_code ec;
auto device = i2c.add_device<uint8_t>(
    {.device_address = espp::Mcp23x17::DEFAULT_ADDRESS}, ec);
if (!device) {
  fmt::print("Could not add the I2C device: {}\n", ec.message());
  return;
}
using Port = espp::Mcp23x17::Port;
espp::Mcp23x17 mcp23x17({
    .port_0_direction_mask = (1 << 0), // A0 is an input, A1 - A7 are outputs
    .port_1_direction_mask = (1 << 7), // B7 is an input, B0 - B6 are outputs
    .write = espp::make_i2c_addressed_write(device),
    .read_register = espp::make_i2c_addressed_read_register(device),
    .auto_init = false,
});
mcp23x17.initialize(ec);
if (ec) {
  return;
}
// a button connects A0 to ground: set B3 while it is pressed
mcp23x17.set_pull_up(Port::PORT0, (1 << 0), ec);
uint8_t a_pins = mcp23x17.get_pins(Port::PORT0, ec);
bool pressed = !(a_pins & (1 << 0));
mcp23x17.set_pins(Port::PORT1, pressed ? (1 << 3) : 0, ec);
```

The class does not poll the chip: each call of `get_pins()` reads it. If
`auto_init` is left at true, the constructor initializes the chip, but does not
report an error.

## Example

The [example](./example) shows how to communicate with an MCP23017 I2C digital
I/O expander using the `espp::Mcp23x17` component.
