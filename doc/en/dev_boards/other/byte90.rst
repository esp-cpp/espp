ALXV Labs Byte90
****************

Byte90
------

The ALXV Labs Byte90 is a small ESP32-S3 system styled like a retro computer. It
features a USB-C connector, a 128x128 color OLED display, an integrated battery
with charging circuit, an ADXL345 3-axis I2C accelerometer, and a button.

See the `Byte90 product page <https://labs.alxvtoronto.com/products/byte-90>`_
for more information.

The `espp::Byte90` component is a board support package (BSP) for it: a
singleton, accessed with `espp::Byte90::get()`, which knows the pins of the
board and initializes the display, the accelerometer and the button.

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

.. ------------------------------ Example  -------------------------------------

.. toctree::

   byte90_example.md

.. ---------------------------- API Reference ----------------------------------

API Reference
-------------

.. include-build-file:: inc/byte90.inc
