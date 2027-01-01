Encoder Input
*************

Encoder input provides a light and configurable wrapper around the LVGL input
device driver - specifically designed for encoders, which have a single
incremental input and a single button. The `EncoderInput` class gets the state
of the encoder from a function which you provide.

Features:

* The `read` function in `Config` supplies how far the encoder has moved and
  whether its button is pressed.
* With an LVGL group the encoder moves the focus between the objects in it, and
  its button clicks the one that has the focus.
* There are two LVGL input devices: `get_encoder_input_device()` returns the one
  for the encoder, `get_button_input_device()` the one for the button.
* The destructor removes both input devices from LVGL.

.. ---------------------------- API Reference ----------------------------------

API Reference
-------------

.. include-build-file:: inc/encoder_input.inc
