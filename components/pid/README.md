# PID (Proportional-Integral-Derivative) Feedback Control Component

[![Badge](https://components.espressif.com/components/espp/pid/badge.svg)](https://components.espressif.com/components/espp/pid)

The `PID` component provides a simple class representing a PID controller. You
give it the error, which is the difference between the value you want and the
one you measure, and it returns the output for your actuator. It measures the
time between the calls of its `update()` method, so the gains do not depend on
how often it is called, and the gains can be changed from another task while it
runs.

## Features

- `update(error)` calculates the output and measures the time since its previous
  call itself. Calling the object, `pid(error)`, does the same.
- `update(error, dt)` uses the time you give it, in seconds, for loops with a
  fixed rate, simulations and tests.
- The output is clamped to `output_min` and `output_max`, the integrator to
  `integrator_min` and `integrator_max`.
- While the output is at a limit, the integrator does not grow any further (this
  prevents windup).
- `change_gains()` (or `set_config()`) changes gains and limits, and keeps or
  clears the state.
- `clear()` resets the error and the integrator; `get_error()` and
  `get_integrator()` read them.
- The controller and its `Config` can be printed with `fmt`.

## Usage

```cpp
#include <chrono>
#include <thread>

#include "pid.hpp"

using namespace std::chrono_literals;

espp::Pid::Config config{
    .kp = 1.0f,
    .ki = 0.1f,
    .kd = 0.0f,
    .integrator_min = -1000.0f,
    .integrator_max = 1000.0f,
    .output_min = -100.0f,
    .output_max = 100.0f,
};
espp::Pid pid(config);

for (int i = 0; i < 5; i++) {
  // in your application: the setpoint minus the measured value
  float error = 5.0f / (float)(i + 1);
  float output = pid.update(error);
  fmt::print("error and integrator: ({}), output: {:0.3f}\n", pid, output);
  std::this_thread::sleep_for(100ms);
}

// change a gain, but keep the error and the integrator
config.kp = 2.0f;
pid.change_gains(config, false);
```

The first call of `update(error)` has no earlier one to measure from, so its
output has no integral and no derivative part. Do not mix `update(error)` and
`update(error, dt)` on one controller, and call `update(error)` from one task
only: the time of the previous call is not protected. Gains and state can be
changed and read from other tasks.

## Example

The [example](./example) shows how to use the `espp::Pid` class to perform closed-loop
feedback control using proportional-integral-derivative (PID) control.
