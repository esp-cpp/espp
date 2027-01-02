Seeed Studio Round Display
**************************

SsRoundDisplay
--------------

The Seeed Studio Round Display is a development board containing a 240x240 round
display with touchscreen, RTC, battery charger, and uSD card slot. It supports
connection to a QtPy or a XIAO module.

The `espp::SsRoundDisplay` component is a board support package (BSP) for it: a
singleton which initializes the display and the touchscreen. It has to know
which controller board is plugged in: call
`espp::SsRoundDisplay::set_pin_config()` before the first
`espp::SsRoundDisplay::get()`. It has no functions for the RTC and the uSD card.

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

.. ------------------------------ Example  -------------------------------------

.. toctree::

   seeed_studio_round_display_example.md

.. ---------------------------- API Reference ----------------------------------

API Reference
-------------

.. include-build-file:: inc/seeed-studio-round-display.inc
