Touchpad Input
**************

Touchpad input provides a light and configurable wrapper around the LVGL input
device driver - specifically designed for touch panels, with an optional home
button (part of the touch panel). The `TouchpadInput` class gets the touch data
from a function which you provide, so it works with any touch driver. Create it
after the LVGL display, since it reads the resolution of the display.

Features:

* The `touchpad_read` function in `Config` supplies the number of touches, the
  position of one touch point, and the state of the home button.
* `swap_xy`, `invert_x` and `invert_y` in `Config` adapt the position to the
  orientation of the display. The axes are swapped first, then inverted.
* There are two LVGL input devices: `get_touchpad_input_device()` returns the
  one for the touch panel, `get_home_button_input_device()` the one for the home
  button.
* The destructor removes both input devices from LVGL.

.. ---------------------------- API Reference ----------------------------------

API Reference
-------------

.. include-build-file:: inc/touchpad_input.inc
