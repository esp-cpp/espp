LilyGo T-Dongle S3
******************

T-Dongle S3
-----------

The LilyGo T-Dongle S3 is a development board for the ESP32-S3 module. It
features a USB-A connector which doubles as a micro-SD card reader, a 160x80
color LCD, an RGB LED, and a button.

The `espp::TDongleS3` component is a board support package (BSP) for it: a
singleton, accessed with `espp::TDongleS3::get()`, which knows the pins of the
board and initializes the display, the LED, the button and the micro-SD card.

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

.. ------------------------------ Example  -------------------------------------

.. toctree::

   t_dongle_s3_example.md

.. ---------------------------- API Reference ----------------------------------

API Reference
-------------

.. include-build-file:: inc/t-dongle-s3.inc
