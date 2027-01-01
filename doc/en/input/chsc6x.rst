CHSC6X Touch Controller
***********************

The CHSC6X is a touch controller for touchscreens. The `Chsc6x` class reads it
over I2C and keeps the last touch state, to see where the user is touching. It
implements `ITouchDevice` from the `touch` component, the interface which the
touch drivers of espp share. It talks to the chip through the `write` and `read`
functions in its `Config`, so it is not tied to one I2C driver.

Features:

* `update()` reads the touch data from the chip: one touch point, with one byte
  for each coordinate.
* `get_touch_point()` and `get_num_touch_points()` return the coordinates and
  the number of touches (0 or 1) of the last `update()`.
* `touch_state()` returns the same data as a `TouchState`, the type which all
  touch drivers of espp use.
* The touch state is protected by a mutex, so one task can call `update()` while
  another one reads the state.
* The I2C address can be set in `Config`. It is `DEFAULT_ADDRESS` if it is left
  out.

.. ------------------------------- Example -------------------------------------

.. toctree::

   chsc6x_example

.. ---------------------------- API Reference ----------------------------------

API Reference
-------------

.. include-build-file:: inc/chsc6x.inc
