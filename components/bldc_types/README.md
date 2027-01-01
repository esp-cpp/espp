# BLDC (Brushless DC) Motor Types and Concepts Component

[![Badge](https://components.espressif.com/components/espp/bldc_types/badge.svg)](https://components.espressif.com/components/espp/bldc_types)

The `bldc_types` component holds the types which the components for brushless DC
(BLDC) motors share: `bldc_motor`, `bldc_haptics` and `bldc_current_sense`. It
has the value types and math helpers for field oriented control (FOC), the
enumerations which select how a motor is controlled, and C++ concepts which say
what a motor driver, a position sensor, a current sensor and a motor have to
offer.

It is headers only and needs nothing but the `format` component. A component can
thus implement an interface, such as `CurrentSensorConcept`, without depending
on `bldc_motor`.

## Features

- `bldc_concepts.hpp`: the concepts `DriverConcept`, `SensorConcept`,
  `CurrentSensorConcept` and `MotorConcept`. Check your own class against them
  with a `static_assert`.
- `DummyCurrentSense` is the current sensor for hardware without one: it
  fulfills `CurrentSensorConcept` and always reads 0.
- `bldc_types.hpp`: `detail::MotionControlType` (torque, velocity or angle;
  velocity and angle also without feedback), `detail::TorqueControlType`
  (voltage, DC current or FOC current) and `detail::FocType` (sine, space vector
  or trapezoidal modulation).
- `sensor_direction.hpp`: `detail::SensorDirection`, how the sensor is mounted.
- `foc_utils.hpp`: `DqCurrent`, `DqVoltage` and `PhaseCurrent`,
  `normalize_angle()`, `calc_electrical_angle()`, and constants such as
  `RPM_TO_RADS`.
- The enumerations can be printed with `fmt`.

## Usage

```cpp
#include "bldc_concepts.hpp"

// a motor driver of your own, which only prints what it is told to do
struct PrintDriver {
  void enable() { fmt::print("enabled\n"); }
  void disable() { fmt::print("disabled\n"); }
  void set_voltage(float ua, float ub, float uc) {
    fmt::print("voltages: {:.2f}, {:.2f}, {:.2f}\n", ua, ub, uc);
  }
  void set_phase_state(int a, int b, int c) {}
  float get_voltage_limit() const { return 5.0f; }
};
// the compiler checks that it has all that a motor needs
static_assert(espp::DriverConcept<PrintDriver>);
static_assert(espp::CurrentSensorConcept<espp::DummyCurrentSense>);

PrintDriver driver;
driver.enable();
driver.set_voltage(1.0f, 0.5f, 0.0f);

// the electrical angle of a motor with 7 pole pairs, from its shaft angle
float electrical_angle = espp::normalize_angle(espp::calc_electrical_angle(1.5f, 7));
fmt::print("{}: {:.3f} rad\n", espp::detail::MotionControlType::ANGLE, electrical_angle);
```

Of the torque control types, only `VOLTAGE` works without a current sensor. The
other two, `DC_CURRENT` and `FOC_CURRENT`, are experimental: they have to be
validated on the hardware before use.
