# Interrupt Component

[![Badge](https://components.espressif.com/components/espp/interrupt/badge.svg)](https://components.espressif.com/components/espp/interrupt)

The `Interrupt` class provides APIs to register interrupt handlers for GPIO and
configure the interrupts. Interrupts can be configured to trigger on rising
edge, falling edge, high level, low level, or any change in the input signal. A
single interrupt object can manage multiple GPIO pins with separate callbacks
for each GPIO, or separate `Interrupt` objects can be created (though that uses
more memory and CPU, as each `Interrupt` has its own queue and task).

The interrupt service routine (ISR) only puts the number of the pin into the
queue. The task takes it out and calls the callback of that pin.

Finally, the `Interrupt` class is also designed to be subclassed if desired to
provide additional functionality, or it can of course be included as a member
within another class. The Button class provides a very simple implementation of
a subclass of `Interrupt`.

## Features

- A `PinConfig` for each pin, with its callback, `Type` (`RISING_EDGE`,
  `FALLING_EDGE`, `ANY_EDGE`, `LOW_LEVEL`, `HIGH_LEVEL`), active level, pull-up
  and pull-down.
- The callback gets an `Event` with the GPIO number and whether the pin is
  active.
- `add_interrupt()` and `remove_interrupt()` change the pins at run time,
  `disable_interrupt()` and `enable_interrupt()` turn one off and on again.
- `is_active()` and `get_active_states()` read the level of the pins.
- `filter_type` of a `PinConfig` turns on a glitch filter, on chips which have
  one.
- A level-triggered pin is turned off in the ISR, and on again after its
  callback, so that the callback can clear the cause first. With `auto_reenable
  = false` it stays off until `enable_interrupt()` is called.
- `set_task_priority()` and `set_task_core_id()` change the task.
- `get_min_queue_size()` returns the smallest number of free places the queue
  has had, to see whether it is large enough.

## Usage

```cpp
#include <chrono>
#include <thread>

#include "interrupt.hpp"
#include "logger.hpp"

using namespace std::chrono_literals;

espp::Logger logger({.tag = "Interrupt", .level = espp::Logger::Verbosity::INFO});

espp::Interrupt::PinConfig button = {
    .gpio_num = GPIO_NUM_0,
    .callback =
        [&logger](const espp::Interrupt::Event &event) {
          logger.info("pin {} is active: {}", event.gpio_num, event.active);
        },
    .active_level = espp::Interrupt::ActiveLevel::LOW,
    .interrupt_type = espp::Interrupt::Type::ANY_EDGE,
    .pullup_enabled = true,
};

espp::Interrupt interrupt({
    .interrupts = {button},
    .task_config = {.name = "Interrupt task", .stack_size_bytes = 6192, .priority = 5},
});

logger.info("pressed now: {}", interrupt.is_active(button));
std::this_thread::sleep_for(5s);
```

The callbacks run in the task of the `Interrupt`, not in the ISR. All pins of
one object share that task, so a callback should be short, or the other pins
have to wait. If the queue is full, events are lost; `event_queue_size` makes it
larger. The interrupts are removed when the object is destroyed.

## Example

The [example](./example) shows how to use the `espp::Interrupt` class to
configure interrupts for one or more GPIO pins.
