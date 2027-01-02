Waveshare ESP32-S3 GEEK
***********************

WS-S3-Geek
----------

The Waveshare ESP32-S3-GEEK is a development board for the ESP32-S3 module. It
features a USB-A plug, a micro-SD card reader, a 240x135 color LCD, a button,
and several expansion plugs.

The `espp::WsS3Geek` component is a board support package (BSP) for it: a
singleton, accessed with `espp::WsS3Geek::get()`, which knows the pins of the
board and initializes the display, the button and the micro-SD card.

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

.. ------------------------------- Example -------------------------------------

.. toctree::

   ws_s3_geek_example

.. ---------------------------- API Reference ----------------------------------

API Reference
-------------

.. include-build-file:: inc/ws-s3-geek.inc
