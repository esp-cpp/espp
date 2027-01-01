# Waveshare ESP32-S3-GEEK Board Support Package (BSP) Component

[![Badge](https://components.espressif.com/components/espp/ws-s3-geek/badge.svg)](https://components.espressif.com/components/espp/ws-s3-geek)

The Waveshare ESP32-S3-GEEK is a development board for the ESP32-S3 module. It
features a USB-A plug, a micro-SD card reader, a 240x135 color LCD, a button,
and several expansion plugs.

The `espp::WsS3Geek` component is a board support package (BSP) for it: a
singleton, accessed with `espp::WsS3Geek::get()`, which knows the pins of the
board and initializes the display, the button and the micro-SD card.

## Features

- Display: `initialize_lcd()` sets up the SPI bus, the ST7789 display driver and
  the backlight, `initialize_display()` sets up LVGL with two drawing buffers of
  the size you give it (in pixels).
- `brightness()` sets and reads the brightness of the backlight, in percent.
- `rotated_display_width()` and `rotated_display_height()` are the size of the
  display in its current rotation.
- `write_lcd_frame()` and `write_lcd_lines()` draw without LVGL. The first swaps
  the bytes of your RGB565 pixels in place for the panel, the second sends them
  as they are, to the panel's own coordinates (no offset is added). Both may
  return before the transfer is done.
- Button (the boot button): `initialize_button()` takes a callback for press and
  release, `button_state()` reads the button.
- micro-SD card: `initialize_sdcard()` mounts its FAT file system at `/sdcard`
  (`mount_point`). `sdcard_component()` is the `espp::SdCard` behind it, to
  unmount, format or query the card.
- `interrupts()` is the `espp::Interrupt` object which handles the button.

## Usage

```cpp
#include "ws-s3-geek.hpp"

auto &board = espp::WsS3Geek::get();

// initialize the LCD, then LVGL with drawing buffers which are 50 lines high
constexpr size_t pixel_buffer_size = espp::WsS3Geek::lcd_width() * 50;
if (!board.initialize_lcd() || !board.initialize_display(pixel_buffer_size)) {
  fmt::print("Failed to initialize the display!\n");
  return;
}
// set the display brightness to be 75%
board.brightness(75.0f);

// initialize the uSD card; its files are then below "/sdcard"
espp::WsS3Geek::SdCardConfig sdcard_config{};
if (!board.initialize_sdcard(sdcard_config)) {
  fmt::print("Failed to initialize the SD card, continuing without it.\n");
}

// initialize the button: the callback is called on press and on release
board.initialize_button([](const auto &event) {
  fmt::print("Button {}\n", event.active ? "pressed" : "released");
});
```

`initialize_display()` sets up LVGL but does not run it: the application has to
call `lv_task_handler()` regularly, or nothing is drawn. The example does this
in a task. It also guards LVGL with a mutex, because the callbacks run in
another task, that of the interrupts.

## Example

The [example](./example) shows how to use the `espp::WsS3Geek` hardware
abstraction component to initialize the components on the Waveshare
ESP32-S3-GEEK.
