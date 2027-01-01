# Seeed Studio Round Display Board Support Package (BSP) Component

[![Badge](https://components.espressif.com/components/espp/seeed-studio-round-display/badge.svg)](https://components.espressif.com/components/espp/seeed-studio-round-display)

The Seeed Studio Round Display is a development board containing a 240x240 round
display with touchscreen, RTC, battery charger, and uSD card slot. It supports
connection to a QtPy or a XIAO module.

The `espp::SsRoundDisplay` component is a board support package (BSP) for it: a
singleton which initializes the display and the touchscreen. It has to know
which controller board is plugged in: call
`espp::SsRoundDisplay::set_pin_config()` before the first
`espp::SsRoundDisplay::get()`. It has no functions for the RTC and the uSD card.

## Features

- Pins for two controller boards: `XiaoS3Config` (XIAO ESP32-S3) and
  `QtpyS3Config` (QtPy ESP32-S3). For another one fill in a `PinConfig`.
- Display: `initialize_lcd()` sets up the SPI bus, the GC9A01 display driver and
  the backlight, `initialize_display()` sets up LVGL with two drawing buffers of
  the size you give it (in pixels).
- `brightness()` sets and reads the brightness of the backlight, in percent;
  `rotated_display_width()` and `rotated_display_height()` are the size of the
  display in its current rotation.
- `write_lcd_frame()` and `write_lcd_lines()` draw without LVGL. The first swaps
  the bytes of your RGB565 pixels in place for the panel, the second sends them
  as they are, to the panel's own coordinates (no offset is added). Both may
  return before the transfer is done.
- `frame_buffer0()` and `frame_buffer1()` are two full-frame buffers in external
  RAM for the application's own use.
- Touch (CHSC6X): `initialize_touch()` takes a callback for new touch data,
  `touchpad_data()` returns the latest, and `touchpad_convert()` converts it to
  the coordinates of the rotated display. `initialize_display()` also registers
  the touchpad with LVGL as an input device.
- `internal_i2c()` is the I2C bus of the touchscreen, `interrupts()` the
  `espp::Interrupt` object which handles the touch.

## Usage

```cpp
#include "seeed-studio-round-display.hpp"

using Board = espp::SsRoundDisplay;

// the display is connected to a XIAO ESP32-S3
Board::set_pin_config(Board::XiaoS3Config);
auto &round_display = Board::get();

// initialize the LCD, then LVGL with drawing buffers which are 50 lines high
constexpr size_t pixel_buffer_size = Board::lcd_width() * 50;
if (!round_display.initialize_lcd() ||
    !round_display.initialize_display(pixel_buffer_size)) {
  fmt::print("Failed to initialize the display!\n");
  return;
}
// set the display brightness to be 75%
round_display.brightness(75.0f);

// initialize the touchpad
auto on_touch = [](const auto &data) {
  auto touch = Board::get().touchpad_convert(data);
  if (touch.num_touch_points > 0) {
    fmt::print("Touched at {}, {}\n", touch.x, touch.y);
  }
};
if (!round_display.initialize_touch(on_touch)) {
  fmt::print("Failed to initialize the touchpad!\n");
}
```

`initialize_display()` sets up LVGL but does not run it: the application has to
call `lv_task_handler()` regularly, or nothing is drawn. The example does this
in a task. It also guards LVGL with a mutex, because the touch callback runs in
another task, that of the interrupts.

## Example

The [example](./example) shows how to use the `espp::SsRoundDisplay` hardware
abstraction component to initialize the hardware components on the [Seeed Studio
Round Display](https://wiki.seeedstudio.com/get_start_round_display/) when used
with either the XIAO S3 or the QtPy ESP32S3.
