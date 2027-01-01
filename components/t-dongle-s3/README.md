# LilyGo T-Dongle-S3 Board Support Package (BSP) Component

[![Badge](https://components.espressif.com/components/espp/t-dongle-s3/badge.svg)](https://components.espressif.com/components/espp/t-dongle-s3)

The LilyGo T-Dongle S3 is a development board for the ESP32-S3 module. It
features a USB-A connector which doubles as a micro-SD card reader, a 160x80
color LCD, an RGB LED, and a button.

The `espp::TDongleS3` component is a board support package (BSP) for it: a
singleton, accessed with `espp::TDongleS3::get()`, which knows the pins of the
board and initializes the display, the LED, the button and the micro-SD card.

## Features

- Display: `initialize_lcd()` sets up the SPI bus, the display driver
  (`espp::St7789`) and the backlight, `initialize_display()` sets up LVGL with
  two drawing buffers of the size you give it (in pixels).
- `brightness()` sets and reads the brightness of the backlight, in percent.
- `write_lcd_frame()` and `write_lcd_lines()` draw without LVGL. The first swaps
  the bytes of your RGB565 pixels in place for the panel, the second sends them
  as they are, to the panel's own coordinates (no offset is added). Both may
  return before the transfer is done.
- `frame_buffer0()` and `frame_buffer1()` are two full-frame buffers in external
  RAM for the application's own use.
- RGB LED: `initialize_led()`, then `led()` with an `espp::Rgb` or `espp::Hsv`
  color and a brightness in percent. Without arguments it returns the
  `espp::LedStrip` object.
- Button (the boot button): `initialize_button()` takes a callback for press and
  release, `button_state()` reads the button.
- micro-SD card: `initialize_sdcard()` mounts its FAT file system at `/sdcard`
  (`mount_point`). `sdcard_component()` is the `espp::SdCard` behind it, to
  unmount, format or query the card.
- `interrupts()` is the `espp::Interrupt` object which handles the button.

## Usage

```cpp
#include "t-dongle-s3.hpp"

auto &tdongle = espp::TDongleS3::get();

// initialize the LCD, then LVGL with drawing buffers for the full screen
constexpr size_t pixel_buffer_size =
    espp::TDongleS3::lcd_width() * espp::TDongleS3::lcd_height();
if (!tdongle.initialize_lcd() ||
    !tdongle.initialize_display(pixel_buffer_size)) {
  fmt::print("Failed to initialize the display!\n");
  return;
}
// set the display brightness to be 75%
tdongle.brightness(75.0f);

// initialize the uSD card; its files are then below "/sdcard"
espp::TDongleS3::SdCardConfig sdcard_config{};
if (!tdongle.initialize_sdcard(sdcard_config)) {
  fmt::print("Failed to initialize the SD card, continuing without it.\n");
}

// initialize the LED, and make it green with a brightness of 5%
tdongle.initialize_led();
tdongle.led(espp::Hsv(120.0f, 1.0f, 1.0f), 5.0f);

// initialize the button: make the LED red while it is pressed
tdongle.initialize_button([](const auto &event) {
  float hue = event.active ? 0.0f : 120.0f;
  espp::TDongleS3::get().led(espp::Hsv(hue, 1.0f, 1.0f), 5.0f);
});
```

`initialize_display()` sets up LVGL but does not run it: the application has to
call `lv_task_handler()` regularly, or nothing is drawn. The example does this
in a task. It also guards LVGL with a mutex, because the button callback runs in
another task, that of the interrupts.

## Example

The [example](./example) shows how to use the `espp::TDongleS3` hardware
abstraction component to initialize the components on the LilyGo T-Dongle-S3.
