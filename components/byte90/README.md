# ALXV Labs Byte90 Board Support Package (BSP) Component 

[![Badge](https://components.espressif.com/components/espp/byte90/badge.svg)](https://components.espressif.com/components/espp/byte90)

The ALXV Labs Byte90 is a small ESP32-S3 system styled like a retro computer. It
features a USB-C connector, a 128x128 color OLED display, an integrated battery
with charging circuit, an ADXL345 3-axis I2C accelerometer, and a button.

The `espp::Byte90` component is a board support package (BSP) for it: a
singleton, accessed with `espp::Byte90::get()`, which knows the pins of the
board and initializes the display, the accelerometer and the button.

## Features

- Display: `initialize_lcd()` sets up the SPI bus and the SSD1351 display
  driver, `initialize_display()` sets up LVGL with two drawing buffers of the
  size you give it (in pixels).
- `brightness()` sets and reads the brightness of the OLED, in percent. Call it
  only after `initialize_display()`.
- `rotated_display_width()` and `rotated_display_height()` are the size of the
  display in its current rotation.
- `write_lcd_frame()` and `write_lcd_lines()` draw without LVGL. The first swaps
  the bytes of your RGB565 pixels in place for the panel, the second sends them
  as they are, to the panel's own coordinates (no offset is added). Both may
  return before the transfer is done.
- `frame_buffer0()` and `frame_buffer1()` are two full-frame buffers in external
  RAM for the application's own use.
- Accelerometer: `initialize_accelerometer()` sets it up for a range of 2 g and
  100 samples per second. Its interrupt reads the samples collected so far and
  passes them to your callback; `accelerometer_data()` returns the latest ones.
- Button: `initialize_button()` takes a callback for a press, `button_state()`
  reads the button.
- `internal_i2c()` is the I2C bus of the accelerometer, `interrupts()` the
  `espp::Interrupt` object of button and accelerometer.

## Usage

```cpp
#include "byte90.hpp"

auto &byte90 = espp::Byte90::get();

// initialize the LCD, then LVGL with drawing buffers which are 50 lines high
constexpr size_t pixel_buffer_size = espp::Byte90::lcd_width() * 50;
if (!byte90.initialize_lcd() || !byte90.initialize_display(pixel_buffer_size)) {
  fmt::print("Failed to initialize the display!\n");
  return;
}
// set the display brightness to be 75%
byte90.brightness(75.0f);

// initialize the accelerometer: the callback gets a time and the new samples
auto on_samples = [](const auto &, const auto &samples) {
  if (!samples.empty()) {
    const auto &accel = samples.back(); // in g
    fmt::print("x={:.2f} y={:.2f} z={:.2f}\n", accel.x, accel.y, accel.z);
  }
};
if (!byte90.initialize_accelerometer(on_samples)) {
  fmt::print("Failed to initialize the accelerometer!\n");
}

// initialize the button
byte90.initialize_button([](const auto &event) {
  if (event.active) {
    fmt::print("Button pressed!\n");
  }
});
```

`initialize_display()` sets up LVGL but does not run it: the application has to
call `lv_task_handler()` regularly, or nothing is drawn. The example does this
in a task. It also guards LVGL with a mutex, because the callbacks run in
another task, that of the interrupts.

## Example

The [example](./example) shows how to use the `espp::Byte90` hardware
abstraction component to initialize the components on the ALXV Labs Byte90.
