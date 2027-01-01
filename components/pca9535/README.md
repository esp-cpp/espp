# PCA9535 / PCA9555 I/O Expander

[![Badge](https://components.espressif.com/components/espp/pca9535/badge.svg)](https://components.espressif.com/components/espp/pca9535)

The PCA9535 and the PCA9555 are 16-bit GPIO expanders with two ports of 8 pins
each. They share an identical register map, so a single `espp::Pca9535` driver
covers both parts. It configures inputs, outputs, input polarity inversion, etc.
via the I2C interface. It talks to the chip through the `write` and
`read_register` functions in its `Config`, so it is not tied to one I2C driver.

## Features

- `set_direction()` sets the direction of the pins of a port (1 = input, 0 =
  output), `get_direction()` reads it back.
- `get_pins()` reads one port, or both as a 16-bit value.
- `set_pins()` writes all output pins of a port, `get_output()` reads the
  outputs back.
- `set_polarity_inversion()` inverts the value of inputs.
- The direction and the polarity of both ports can be set in `Config`. All pins
  are inputs by default.

## Usage

With the `i2c` component for the bus:

```cpp
#include "i2c.hpp"
#include "pca9535.hpp"

espp::I2c i2c({
    .port = I2C_NUM_0,
    .sda_io_num = GPIO_NUM_8,
    .scl_io_num = GPIO_NUM_9,
    .sda_pullup_en = GPIO_PULLUP_ENABLE,
    .scl_pullup_en = GPIO_PULLUP_ENABLE,
});
std::error_code ec;
auto device = i2c.add_device<uint8_t>(
    {.device_address = espp::Pca9535::DEFAULT_ADDRESS}, ec);
if (!device) {
  fmt::print("Could not add the I2C device: {}\n", ec.message());
  return;
}
espp::Pca9535 pca9535({
    .port_0_direction_mask = 0xFF, // all inputs on port 0
    .port_1_direction_mask = 0x00, // all outputs on port 1
    .write = espp::make_i2c_addressed_write(device),
    .read_register = espp::make_i2c_addressed_read_register(device),
    .auto_init = false,
});
pca9535.initialize(ec);
if (ec) {
  return;
}
pca9535.set_pins(espp::Pca9535::Port::PORT1, 0x0F, ec);
uint8_t pins = pca9535.get_pins(espp::Pca9535::Port::PORT0, ec);
if (!ec) {
  fmt::print("port 0: {:#04x}\n", pins);
}
```

The class does not poll the chip: each call of `get_pins()` reads it. It has no
functions for the interrupt output of the chip. If `auto_init` is left at true,
the constructor initializes the chip, but does not report an error.

## Example

The [example](./example) shows how to communicate with a PCA9535 / PCA9555 I2C
digital I/O expander using the `espp::Pca9535` component.
