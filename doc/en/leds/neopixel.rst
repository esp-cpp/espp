Neopixel APIs
**************

The `Neopixel` component provides APIs to control Neopixels: RGB LEDs which are
connected in a row to a single data pin. It uses an RMT driver (via the `Rmt`
component) to talk to WS2812, WS2811, WS2813, SK6812, etc. LED strips.

- `set_color()` sets the color of one LED, `set_all()` the color of all of them,
  each with an `Rgb` or an `Hsv` color.
- `show()` sends the colors to the LEDs, and blocks until this is done.
- `set_power()` switches the power pin of the LEDs, if the board has one.

.. ------------------------------- Example -------------------------------------

.. toctree::

   neopixel_example

.. ---------------------------- API Reference ----------------------------------

API Reference
-------------

.. include-build-file:: inc/neopixel.inc
