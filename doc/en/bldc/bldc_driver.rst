BLDC Driver
***********

The `BldcDriver` component wraps around the `ESP MCPWM Peripheral
<https://docs.espressif.com/projects/esp-idf/en/latest/esp32/api-reference/peripherals/mcpwm.html>`_
to provide full 6 PWM control over a 3 phase brushless dc motor. It is designed
to be used by the `BldcMotor` class, whose example shows it in use.

- Six complementary PWM outputs at 20 kHz, with a configurable dead zone between
  high side and low side.
- `set_voltage()` sets the voltages of the three phases and clamps them to the
  voltage limit; `set_pwm()` sets the duty cycles directly.
- `enable()` and `disable()` start and stop the PWM and switch the enable pin,
  if there is one. While it is disabled all six outputs are low, so that the
  motor coasts.
- An optional fault pin makes the peripheral set the outputs low; `is_faulted()`
  reads it.
- `register_pwm_sample_callback()` calls a function once per PWM period, at the
  moment to measure the currents of the low side shunts.
- It fulfills `DriverConcept` of the `bldc_types` component.

.. ---------------------------- API Reference ----------------------------------

API Reference
-------------

.. include-build-file:: inc/bldc_driver.inc
