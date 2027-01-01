# Wrover-Kit Board Support Package (BSP) Component

[![Badge](https://components.espressif.com/components/espp/wrover-kit/badge.svg)](https://components.espressif.com/components/espp/wrover-kit)

The ESP32-WROVER-KIT is a development board for the ESP32-WROVER module. It
features a 320x240 color display and a lot of expansion headers.

The `espp::WroverKit` component is a board support package (BSP) for it: a
singleton, accessed with `espp::WroverKit::get()`, which knows the pins of the
board and initializes its display. It covers the display only, not the other
parts of the board.

## Features

- `initialize_lcd()` sets up the SPI bus, the ILI9341 display driver and the
  backlight.
- `initialize_display()` sets up LVGL for the display, with two drawing buffers
  of the size you give it (in pixels).
- `brightness()` sets and reads the brightness of the backlight, in percent.
- `lcd_width()` and `lcd_height()` are the size of the display;
  `rotated_display_width()` and `rotated_display_height()` follow its current
  rotation.
- `write_lcd_frame()` and `write_lcd_lines()` draw without LVGL. The first swaps
  the bytes of your RGB565 pixels in place for the panel, the second sends them
  as they are, to the panel's own coordinates (no offset is added). Both may
  return before the transfer is done.
- `frame_buffer0()` and `frame_buffer1()` are two full-frame buffers in external
  RAM for the application's own use.
- `display()` and `display_driver()` give access to the `espp::Display` and
  `espp::Ili9341` objects.

## Usage

```cpp
#include <chrono>
#include <thread>

#include "wrover-kit.hpp"

auto &wrover = espp::WroverKit::get();

// the low level display driver, and the backlight
if (!wrover.initialize_lcd()) {
  fmt::print("Failed to initialize the LCD!\n");
  return;
}
// LVGL, with drawing buffers which are 50 lines high
constexpr size_t pixel_buffer_size = espp::WroverKit::lcd_width() * 50;
if (!wrover.initialize_display(pixel_buffer_size)) {
  fmt::print("Failed to initialize the display!\n");
  return;
}
// set the display brightness to be 75%
wrover.brightness(75.0f);

// draw with LVGL
lv_obj_t *label = lv_label_create(lv_screen_active());
lv_label_set_text(label, "Hello from the WROVER-KIT");
lv_obj_align(label, LV_ALIGN_CENTER, 0, 0);
while (true) {
  lv_task_handler();
  std::this_thread::sleep_for(std::chrono::milliseconds(16));
}
```

`initialize_display()` sets up LVGL but does not run it: the application has to
call `lv_task_handler()` regularly, or nothing is drawn. The example does this
in a task, and guards LVGL with a mutex so that other tasks can use it too.

## Example

The [example](./example) shows how to use the `espp::WroverKit` hardware
abstraction component to initialize the ESP32-WROVER-KIT.
