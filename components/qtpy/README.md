# QtPy Board Support Package (BSP) Component 

[![Badge](https://components.espressif.com/components/espp/qtpy/badge.svg)](https://components.espressif.com/components/espp/qtpy)

The QtPy ESP32 Pico and QtPy ESP32-S3 are development boards for the ESP32 Pico
and ESP32-S3, respectively. They feature a USB-C connector, a QWIIC I2C
connector, 0.1" headers, an RGB LED, and a button.

The `espp::QtPy` component is a board support package (BSP) for both: a
singleton, accessed with `espp::QtPy::get()`, which initializes the button, the
I2C bus of the QWIIC connector and the LED. It picks the pins by the chip you
build for (`esp32` or `esp32s3`).

## Features

- Button (the boot button): `initialize_button()` takes a callback for press and
  release, `button_state()` reads the button.
- RGB LED: `initialize_led()`, then `led()` with an `espp::Rgb` or `espp::Hsv`
  color. Without an argument it returns the `espp::Neopixel` object.
- QWIIC connector: `initialize_qwiic_i2c()` creates the I2C bus, `qwiic_i2c()`
  returns it. It takes an `espp::I2c::Config`, in which it replaces the SDA and
  SCL pins with those of the board.
- `interrupts()` is the `espp::Interrupt` object which handles the button.

## Usage

```cpp
#include "qtpy.hpp"

auto &qtpy = espp::QtPy::get();

// the callback is called on press and on release
qtpy.initialize_button([](const auto &event) {
  fmt::print("Button {}\n", event.active ? "pressed" : "released");
});

// initialize the LED, and set it to green
qtpy.initialize_led();
qtpy.led(espp::Rgb(0.0f, 1.0f, 0.0f));

// initialize the QWIIC I2C bus with the default configuration (400 kHz)
if (!qtpy.initialize_qwiic_i2c()) {
  fmt::print("Failed to initialize the QWIIC I2C bus!\n");
  return;
}
// look for devices on it
auto i2c = qtpy.qwiic_i2c();
for (uint8_t address = 0; address < 128; address++) {
  if (i2c->probe_device(address)) {
    fmt::print("Found a device at address {:#04x}\n", address);
  }
}
```

The button callback runs in the task of the interrupts, so it should be short.
The default I2C configuration does not turn on the pull-ups of the chip: set
`sda_pullup_en` and `scl_pullup_en` in the config if what you connect has none.

## Example

The [example](./example) shows the use of the `QtPy` class to perform hardware
initialization for the QtPy ESP32 Pico and the QtPy ESP32-S3.
