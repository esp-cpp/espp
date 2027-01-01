QwiicNES
********

The `QwiicNes` class is a driver for the `SparkFun Qwiic NES Controller <https://www.sparkfun.com/products/retired/18038>`_,
a board which reads the buttons of an NES controller and reports them over I2C.
The driver talks to the board through the `write` and `read_register` functions
in its `Config`, so it is not tied to one I2C driver.

Features:

* Reads all eight buttons: A, B, select, start, up, down, left and right.
* `update()` reads the accumulator of the board. It has every button which was
  pressed since the last read, so a short press between two calls is not lost.
* `get_button_state()` returns the result of the last `update()` as a
  `ButtonState`, which can be compared and can be printed with `fmt`.
* `is_pressed()` checks one button, either in the result of the last `update()`
  or in a byte from `read_current_state()`.
* `read_current_state()` reads the buttons which are pressed at this moment. It
  does not change the state from `update()`.
* `read_address()` and `update_address()` read and change the I2C address of the
  board.

.. ------------------------------- Example -------------------------------------

.. toctree::

   qwiicnes_example

.. ---------------------------- API Reference ----------------------------------

API Reference
-------------

.. include-build-file:: inc/qwiicnes.inc
