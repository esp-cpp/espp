BDC Driver
**********

The `BdcDriver` component wraps the `ESP MCPWM Peripheral
<https://docs.espressif.com/projects/esp-idf/en/latest/esp32/api-reference/peripherals/mcpwm.html>`_
to provide dual-PWM control for brushed DC motors and H-bridge style drivers.

- `set_duty()` is direct duty-cycle control of the two motor outputs.
- `set_speed()` is a signed speed helper that maps positive commands to output A
  and negative commands to output B, and switches both off at zero.
- `enable()` and `disable()` start and stop the PWM and switch the enable pin,
  if there is one.
- `duty_cycle()`, `raw_duty()` and `max_raw_duty()` read back the last commands.
- The PWM frequency, the timer resolution and the MCPWM group are configurable,
  and each output can be inverted.

.. ------------------------------- Example -------------------------------------

.. toctree::

   bdc_driver_example.md

.. ---------------------------- API Reference ----------------------------------

API Reference
-------------

.. include-build-file:: inc/bdc_driver.inc
