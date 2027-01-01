MaTouch Rotary Display
**********************

Matouch-Rotary-Display
----------------------

The MaTouch Rotary Display is a development board for the ESP32-S3 module. It
features a 240x240 touchscreen display, a rotary encoder, a push button behind
the screen, and some expansion headers along with other peripherals like a
micro-SD card.

The `espp::MatouchRotaryDisplay` component is a board support package (BSP) for
it: a singleton, accessed with `espp::MatouchRotaryDisplay::get()`, which knows
the pins of the board and initializes the display, the touchpad, the encoder and
the button. It has no functions for the micro-SD card.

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
- Touch (CST816): `initialize_touch()` takes a callback for new touch data,
  `touchpad_data()` returns the latest, and `touchpad_convert()` converts it to
  the coordinates of the rotated display. `initialize_display()` also registers
  the touchpad with LVGL as an input device.
- Encoder: `initialize_encoder()` starts counting, `encoder_value()` returns the
  count, and `encoder()` the `espp::AbiEncoder` object.
- Button (press the screen in): `initialize_button()` takes a callback for press
  and release, `button_state()` reads the button.
- `internal_i2c()` is the I2C bus of the touchscreen, `interrupts()` the
  `espp::Interrupt` object of button and touch.

.. ------------------------------- Example -------------------------------------

.. toctree::

   matouch_rotary_display_example

.. ---------------------------- API Reference ----------------------------------

API Reference
-------------

.. include-build-file:: inc/matouch-rotary-display.inc
