Pointer Input
*************

Pointer input provides a light and configurable wrapper around the LVGL input
device driver - specifically designed for mice, with configurable cursor icons.
The `PointerInput` class gets the state of the pointer from a function which you
provide. Create it after the LVGL display, since it puts the cursor on the
active screen.

Features:

* The `read` function in `Config` supplies the position and the state of the
  left and the right button. The left button is the press which LVGL sees; the
  right button is not passed on.
* The cursor is a circle at first. `cursor_radius` in `Config` sets its size.
* `set_cursor()` replaces it with an LVGL image or with any other LVGL object.
* The position is limited to the screen, for each rotation of the display.
* `get_pointer_input_device()` and `get_cursor_object()` return the LVGL input
  device and the cursor.
* The destructor removes both from LVGL.

.. ---------------------------- API Reference ----------------------------------

API Reference
-------------

.. include-build-file:: inc/pointer_input.inc
