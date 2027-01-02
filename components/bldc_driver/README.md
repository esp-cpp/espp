# BLDC (Brushless DC) Motor Driver Component

[![Badge](https://components.espressif.com/components/espp/bldc_driver/badge.svg)](https://components.espressif.com/components/espp/bldc_driver)

The `BldcDriver` component wraps around the [ESP MCPWM (motor control PWM)
peripheral](https://docs.espressif.com/projects/esp-idf/en/latest/esp32/api-reference/peripherals/mcpwm.html)
to provide full 6 PWM control over a 3 phase brushless dc motor. It drives the
high side and the low side of each phase, so it needs a power stage with six
inputs between the chip and the motor. An enable pin and a fault pin are
optional.

It is designed to be used by the `espp::BldcMotor` class. Code examples for the
`espp::BldcDriver` can be found in the `bldc_motor` component example.

## Features

- Six complementary PWM outputs at 20 kHz, with a dead zone between high side
  and low side (`dead_zone_ns`, 100 ns by default).
- `set_voltage()` sets the voltages of the three phases, in volts, and clamps
  them to the voltage limit of the motor.
- `set_pwm()` sets the duty cycles directly, from 0 to 1. The voltage limit does
  not apply to it.
- `configure_power()`, `set_voltage_limit()` and `set_power_supply_voltage()`
  change the limit and the supply voltage later.
- `enable()` and `disable()` start and stop the PWM and switch the enable pin,
  if there is one. While it is disabled all six outputs are low, so that the
  motor coasts.
- With a fault pin, a high level on it makes the peripheral set the outputs low.
  `is_faulted()` reads the pin.
- `register_pwm_sample_callback()` calls a function once per PWM period, at the
  moment to measure the currents of the low side shunts.
- It fulfills `DriverConcept` of the `bldc_types` component.

## Usage

```cpp
#include "bldc_driver.hpp"

// the pins of a board with an ESP32-S3: use those of your board
espp::BldcDriver driver({
    .gpio_a_h = 1,
    .gpio_a_l = 2,
    .gpio_b_h = 3,
    .gpio_b_l = 4,
    .gpio_c_h = 5,
    .gpio_c_l = 21,
    .gpio_enable = 34, // -1 (the default) if there is none
    .gpio_fault = 36,  // -1 (the default) if there is none
    .power_supply_voltage = 5.0f,
    .limit_voltage = 3.0f,
});

// the driver is enabled when it is constructed: set the voltage of each phase
driver.set_voltage(1.5f, 1.5f, 1.5f);

if (driver.is_faulted()) {
  fmt::print("The driver reports a fault!\n");
}
fmt::print("The limit is {:.1f} V\n", driver.get_voltage_limit());

driver.disable();
```

Each `BldcDriver` takes an MCPWM group of its own. The callback of
`register_pwm_sample_callback()` runs in an interrupt and must not block;
register it before the motor turns, because this briefly stops the PWM.
