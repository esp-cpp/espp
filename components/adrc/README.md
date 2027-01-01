# ADRC (Active Disturbance Rejection Control) Component

[![Badge](https://components.espressif.com/components/espp/adrc/badge.svg)](https://components.espressif.com/components/espp/adrc)

The `adrc` component provides reusable active disturbance rejection control
implementations for ESPP applications. An ADRC controller has an observer, which
estimates everything that disturbs the plant (friction, load, errors of the
model) as one value, and subtracts it from its output. So it needs only an
approximate gain of the plant, `b0`, in place of an accurate model.

## Features

- `LinearAdrcFirstOrder`: linear first-order ADRC, for example for the speed of
  a motor
- `LinearAdrcSecondOrder`: linear second-order ADRC, for example for a position.
  It takes the rate of the reference too, if you have it.
- `HanAdrcFirstOrder`: Han-style nonlinear first-order ADRC
- `HanAdrcSecondOrder`: Han-style nonlinear second-order ADRC
- `HanTrackingDifferentiator`: Han tracking differentiator utility for smoothing
  references and estimating reference rate. The two Han controllers have one
  built in, which can be switched off.
- Each controller clamps its output to `output_min` and `output_max`.
- `get_state()` returns the estimates of the observer, `set_config()` changes
  the tuning while it runs, `clear()` starts again from a measurement.
- Thread-safe configuration and state updates

## Usage

```cpp
#include "adrc.hpp"

espp::LinearAdrcFirstOrder controller({
    .b0 = 1.0f,
    .controller_bandwidth = 8.0f,
    .observer_bandwidth = 24.0f, // several times the one of the controller
    .output_min = -4.0f,
    .output_max = 4.0f,
});

constexpr float dt = 0.001f; // seconds
float y = 0.0f;              // the measured output of the (simulated) plant
for (int i = 0; i < 5000; i++) {
  // control the plant to 1.0
  float control = controller.update(1.0f, y, dt);
  // after 2.5 seconds, a disturbance acts on the plant
  float disturbance = i >= 2500 ? -0.8f : 0.0f;
  y += dt * (-1.2f * y + control + disturbance);
  if (i % 500 == 0) {
    auto state = controller.get_state();
    fmt::print("y={:0.3f} u={:0.3f} z2={:0.3f}\n", y, state.output, state.z2);
  }
}
```

Call `update()` regularly: `dt` is the time since the previous call, and should
be about the same each time. The sign of `b0` has to be right; its size only has
to be roughly right.

## Example

The [example](./example) shows how to use the ADRC classes against simulated
first-order and second-order plants with injected disturbances.
