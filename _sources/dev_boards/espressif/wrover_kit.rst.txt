ESP32-WROVER-KIT
****************

Wrover-Kit
----------

The ESP32-WROVER-KIT is a development board for the ESP32-WROVER module. It
features a 320x240 color display and a lot of expansion headers.

The `espp::WroverKit` component is a board support package (BSP) for it: a
singleton, accessed with `espp::WroverKit::get()`, which knows the pins of the
board and initializes its display. It covers the display only, not the other
parts of the board.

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

.. ------------------------------- Example -------------------------------------

.. toctree::

   wrover_kit_example

.. ---------------------------- API Reference ----------------------------------

API Reference
-------------

.. include-build-file:: inc/wrover-kit.inc
