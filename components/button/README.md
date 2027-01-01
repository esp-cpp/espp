# Button Component

[![Badge](https://components.espressif.com/components/espp/button/badge.svg)](https://components.espressif.com/components/espp/button)

The `Button` class provides a simple way to read the state of a button which is
connected to a GPIO. There are two ways to configure the functionality of the
button.

The first uses `Button::Config` to configure the button to call a function when
the button is pressed or released and uses the `Interrupt` class' task and ISR
(interrupt service routine) for signaling. At any time, a user may also call the
`is_pressed` method to read the current state of the button's input pin.

The second uses `Button::SimpleConfig` to only configure the button as an
input with configurable pull-up or pull-down resistors and a configurable active
state (high or low). In this configuration, the input is read manually any time
the user calls the `is_pressed` method.

## Features

- `is_pressed()` reads the pin and compares it with the active level, with both
  configurations.
- With `Button::Config`, a callback gets an `Event` with the GPIO number and
  whether the button is active (pressed).
- `interrupt_type` selects when the callback is called: on any edge, on the
  rising or falling edge, or on a level.
- `filter_type` enables a glitch filter for the pin, on the chips which have
  one.
- `task_config` sets the name, stack size, priority and core of the task which
  calls the callback.
- `Button::SimpleConfig` needs no task, no interrupt and no callback.

## Usage

One button with an interrupt and one without:

```cpp
#include <chrono>
#include <thread>

#include "button.hpp"

using namespace std::chrono_literals;
// calls a function when the button is pressed or released
espp::Button button({
    .name = "Button 12",
    .interrupt_config =
        {
            .gpio_num = GPIO_NUM_12,
            .callback =
                [](const espp::Button::Event &event) {
                  fmt::print("GPIO {} {}\n", event.gpio_num,
                             event.active ? "pressed" : "released");
                },
            .active_level = espp::Button::ActiveLevel::LOW,
            .interrupt_type = espp::Button::InterruptType::ANY_EDGE,
            .pullup_enabled = true,
        },
    .task_config = {.name = "Button 12 task", .stack_size_bytes = 8192, .priority = 5},
});
// is only read, without an interrupt
espp::Button simple_button({
    .name = "Button 0",
    .gpio_num = GPIO_NUM_0,
    .active_level = espp::Button::ActiveLevel::LOW,
    .pullup_enabled = true,
});
while (true) {
  fmt::print("Button 0 is pressed: {}\n", simple_button.is_pressed());
  std::this_thread::sleep_for(1s);
}
```

The callback runs in the task of the button, not in the ISR. The class does not
debounce the button, so a contact which bounces can lead to more than one call.

## Example

The [example](./example) shows how to use the `espp::Button` class to handle
input events from a physical button connected to an ESP32 GPIO pin.
