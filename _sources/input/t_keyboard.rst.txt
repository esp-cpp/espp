LilyGo T-Keyboard
*****************

The T-Keyboard is the keypad of the LilyGo T-Deck. It is connected over I2C. The
`TKeyboard` class reads which key is currently pressed, and can call a function
for it. It talks to the keyboard through the `write` and `read` functions in its
`Config`, so it is not tied to one I2C driver.

Note: the t-keyboard (default firmware) doesn't use the interrupt output to
indicate when a new key is pressed. The driver polls it instead.

Features:

* Has its own task, which reads the keyboard at the `polling_interval` from
  `Config` (10 ms by default).
* Calls `key_cb` from that task each time it reads a key.
* `get_key()` returns the key of the last poll, or 0 if there was none.
* `start()` and `stop()` start and stop the task. With `auto_start` (the
  default) the constructor starts it.
* `read_key()` reads a key directly. It can be used only while the task does not
  run; otherwise it returns 0 and sets the error code.
* Alt+B on the keyboard toggles its backlight.

.. ------------------------------- Example -------------------------------------

.. toctree::

   t_keyboard_example

.. ---------------------------- API Reference ----------------------------------

API Reference
-------------

.. include-build-file:: inc/t_keyboard.inc
