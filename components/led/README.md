# LED Component

[![Badge](https://components.espressif.com/components/espp/led/badge.svg)](https://components.espressif.com/components/espp/led)

The LED provides a convenient and thread-safe wrapper around the [ESP-IDF LEDC
peripheral](https://docs.espressif.com/projects/esp-idf/en/latest/esp32/api-reference/peripherals/ledc.html#led-control-ledc),
which makes PWM signals on one or more pins. Each pin is a channel, and one
`Led` object can have several of them.

It allows for both instant and hardware-based timed changing (fading) of duty
cycle (in floating point `percent [0,100]`).

## Features

- `set_duty()` sets the duty cycle of a channel at once.
- `set_fade_with_time()` starts a fade to a new duty cycle, which the hardware
  does on its own, and returns without waiting for its end.
- `can_change()` tells if a channel is idle, that is if its last fade is done.
- `get_duty()` returns the duty cycle, during a fade the one reached so far.
- `set_frequency()` and `get_frequency()` are for the PWM frequency, `set_pwm()`
  sets frequency and duty cycle together.
- A channel can be inverted (`output_invert`), for an LED which is on when the
  pin is low.
- The destructor waits for a running fade, switches the LEDs off and releases
  their pins.

## Usage

```cpp
#include <chrono>
#include <thread>
#include <vector>

#include "led.hpp"

using namespace std::chrono_literals;

std::vector<espp::Led::ChannelConfig> led_channels{{
    .gpio = 2,
    .channel = LEDC_CHANNEL_5,
    .timer = LEDC_TIMER_2,
}};
espp::Led led(espp::Led::Config{
    .timer = LEDC_TIMER_2,
    .frequency_hz = 5000,
    .channels = led_channels,
    .duty_resolution = LEDC_TIMER_10_BIT,
});
if (!led.is_valid()) {
  fmt::print("Failed to configure the LED timer\n");
  return;
}

auto channel = led_channels[0].channel;
for (float duty : {100.0f, 0.0f}) {
  // fade to the new duty cycle within one second
  led.set_fade_with_time(channel, duty, 1000);
  // wait until the fade is done
  while (!led.can_change(channel)) {
    std::this_thread::sleep_for(100ms);
  }
}
led.set_duty(channel, 25.0f);
```

The functions which change a channel block while it is fading, until the fade is
done. All channels on one timer have the same frequency. On chips whose timers
share one clock source (such as the ESP32-C6, H2 and P4), give every `Led` the
same explicit `clock_config`.

## Example

The [example](./example) shows how to use the `espp::Led` class to control the
LED using the ESP32 hardware.
