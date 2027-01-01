QtPy ESP32 Pico and QtPy ESP32-S3
*********************************

QtPy
----

The QtPy ESP32 Pico and QtPy ESP32-S3 are development boards for the ESP32 Pico
and ESP32-S3, respectively. They feature a USB-C connector, a QWIIC I2C
connector, 0.1" headers, an RGB LED, and a button.

The `espp::QtPy` component is a board support package (BSP) for both: a
singleton, accessed with `espp::QtPy::get()`, which initializes the button, the
I2C bus of the QWIIC connector and the LED. It picks the pins by the chip you
build for (`esp32` or `esp32s3`).

- Button (the boot button): `initialize_button()` takes a callback for press and
  release, `button_state()` reads the button.
- RGB LED: `initialize_led()`, then `led()` with an `espp::Rgb` or `espp::Hsv`
  color. Without an argument it returns the `espp::Neopixel` object.
- QWIIC connector: `initialize_qwiic_i2c()` creates the I2C bus, `qwiic_i2c()`
  returns it. It takes an `espp::I2c::Config`, in which it replaces the SDA and
  SCL pins with those of the board.
- `interrupts()` is the `espp::Interrupt` object which handles the button.

.. ------------------------------ Example  -------------------------------------

.. toctree::

   qtpy_example.md

.. ---------------------------- API Reference ----------------------------------

API Reference
-------------

.. include-build-file:: inc/qtpy.inc
