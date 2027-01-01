Joystick APIs
*************

Joystick
--------

The `Joystick` class provides a wrapper around a 2-axis analog joystick, with an
associated reader function for grabbing the raw values. When the joystick
`update()` is called, the raw values are mapped into the range `[-1,1]` for each
axis according to the configuration provided. The reader function can use any
source, for example an analog-to-digital converter (ADC).

Features:

* Each axis has its own calibration (`x_calibration` and `y_calibration`):
  center, minimum, maximum and deadbands of the raw values, and whether the
  output is inverted.
* `Type::RECTANGULAR` maps each axis on its own. `Type::CIRCULAR` applies the
  deadzones to the distance from the center and keeps the output within the unit
  circle.
* `update()` gets the raw values from the `get_values` function in `Config`.
  `update(raw_x, raw_y)` takes them as arguments instead.
* `x()`, `y()` and `position()` return the mapped values. `raw()` returns the
  raw ones, for example for a calibration routine.
* `set_calibration()`, `set_type()`, `set_center_deadzone_radius()` and
  `set_range_deadzone()` change the mapping at run time.
* A `Joystick` can be printed with `fmt`: the mapped position with `{}`, the raw
  values with `{:r}`, both with `{:b}`.

.. ------------------------------- Example -------------------------------------

.. toctree::

   joystick_example

.. ---------------------------- API Reference ----------------------------------

API Reference
-------------

.. include-build-file:: inc/joystick.inc
