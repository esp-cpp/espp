LED APIs
********

LED
---

The LED provides a convenient and thread-safe wrapper around the `ESP-IDF LEDC
peripheral
<https://docs.espressif.com/projects/esp-idf/en/latest/esp32/api-reference/peripherals/ledc.html#led-control-ledc>`_.

It allows for both instant and hardware-based timed changing (fading) of duty
cycle (in floating point percent [0,100]).

- `set_duty()` sets the duty cycle of a channel, `set_fade_with_time()` starts a
  fade which the hardware does on its own.
- `can_change()` tells if the last fade is done. The functions which change a
  channel block until then.
- `get_duty()` returns the duty cycle, during a fade the one reached so far.
- `set_frequency()` and `set_pwm()` change the PWM frequency.
- One `Led` object can have several channels, each with its own pin, which can
  be inverted.
- The destructor switches the LEDs off and releases their pins.

.. ------------------------------- Example -------------------------------------

.. toctree::

   led_example

.. ---------------------------- API Reference ----------------------------------

API Reference
-------------

.. include-build-file:: inc/led.inc
