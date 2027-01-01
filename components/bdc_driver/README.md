# BDC (Brushed DC) Motor Driver Component

[![Badge](https://components.espressif.com/components/espp/bdc_driver/badge.svg)](https://components.espressif.com/components/espp/bdc_driver)

The `BdcDriver` component wraps the [ESP MCPWM (motor control PWM)
peripheral](https://docs.espressif.com/projects/esp-idf/en/latest/esp32/api-reference/peripherals/mcpwm.html)
to drive a brushed DC motor through a dual-PWM H-bridge style interface. The
motor driver between the chip and the motor has two PWM inputs: one turns the
motor forward (output A), the other one backward (output B).

## Features

- two MCPWM outputs per motor channel, each of which can be inverted
  (`invert_output_a`, `invert_output_b`)
- direct duty-cycle control for each output with `set_duty()`, from 0 to 1
- a signed speed helper, `set_speed()`, where positive commands drive output A,
  negative commands drive output B, and zero disables both outputs, as `stop()`
  does
- optional driver-enable GPIO handling: `enable()` sets the pin high and starts
  the PWM, `disable()` sets it low and stops the PWM
- readback of the last commanded normalized and raw duty values for logging and
  debugging, with `duty_cycle()`, `raw_duty()` and `max_raw_duty()`
- configurable PWM frequency (`pwm_frequency_hz`, 20 kHz by default), timer
  resolution and MCPWM group

## Usage

```cpp
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include "bdc_driver.hpp"

espp::BdcDriver driver({
    .gpio_a = GPIO_NUM_16,
    .gpio_b = GPIO_NUM_17,
    .group_id = 0,
});

if (!driver.initialized()) {
  fmt::print("Failed to initialize the BDC driver\n");
  return;
}

// 80% forward, then 50% backward, then stop
for (float speed : {0.8f, -0.5f, 0.0f}) {
  driver.set_speed(speed);
  auto duty = driver.duty_cycle();
  auto raw = driver.raw_duty();
  fmt::print("A: {:.1f}% ({}/{}), B: {:.1f}% ({}/{})\n", duty[0] * 100.0f, raw[0],
             driver.max_raw_duty(), duty[1] * 100.0f, raw[1], driver.max_raw_duty());
  vTaskDelay(pdMS_TO_TICKS(500));
}

driver.disable();
```

The driver is enabled when it is constructed, with both outputs low. While it is
disabled, `set_duty()` and `set_speed()` fail, except for a speed of 0.

## Example

The [example](./example) shows a simple sinusoidal speed sweep using two GPIOs.
Update the GPIO assignments in the example to match your hardware before
running it on a real motor driver.
