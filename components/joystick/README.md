# Joystick Component

[![Badge](https://components.espressif.com/components/espp/joystick/badge.svg)](https://components.espressif.com/components/espp/joystick)

The `Joystick` class provides a wrapper around a 2-axis analog joystick, with an
associated reader function for grabbing the raw values. When the joystick
`update()` is called, the raw values are mapped into the range `[-1,1]` for each
axis according to the configuration provided. The reader function can use any
source, for example an analog-to-digital converter (ADC).

## Features

- Each axis has its own calibration (`x_calibration` and `y_calibration`):
  center, minimum, maximum and deadbands of the raw values, and whether the
  output is inverted.
- `Type::RECTANGULAR` maps each axis on its own. `Type::CIRCULAR` applies the
  deadzones to the distance from the center and keeps the output within the unit
  circle.
- `update()` gets the raw values from the `get_values` function in `Config`.
  `update(raw_x, raw_y)` takes them as arguments instead.
- `x()`, `y()` and `position()` return the mapped values. `raw()` returns the
  raw ones, for example for a calibration routine.
- `set_calibration()`, `set_type()`, `set_center_deadzone_radius()` and
  `set_range_deadzone()` change the mapping at run time.
- A `Joystick` can be printed with `fmt`: the mapped position with `{}`, the raw
  values with `{:r}`, both with `{:b}`.

## Usage

With the `adc` component for the raw values:

```cpp
#include <chrono>
#include <thread>
#include <vector>

#include "joystick.hpp"
#include "oneshot_adc.hpp"

using namespace std::chrono_literals;
std::vector<espp::AdcConfig> channels{
    {.unit = ADC_UNIT_2, .channel = ADC_CHANNEL_9, .attenuation = ADC_ATTEN_DB_12},
    {.unit = ADC_UNIT_2, .channel = ADC_CHANNEL_8, .attenuation = ADC_ATTEN_DB_12}};
espp::OneshotAdc adc({.unit = ADC_UNIT_2, .channels = channels});
// gets the raw values, here in mV
auto read_joystick = [&adc, &channels](float *x, float *y) -> bool {
  auto x_mv = adc.read_mv(channels[0]);
  auto y_mv = adc.read_mv(channels[1]);
  if (!x_mv.has_value() || !y_mv.has_value()) {
    return false;
  }
  *x = static_cast<float>(x_mv.value());
  *y = static_cast<float>(y_mv.value());
  return true;
};
espp::Joystick joystick({
    .x_calibration = {.center = 1700.0f, .minimum = 0.0f, .maximum = 3300.0f},
    .y_calibration = {.center = 1700.0f, .minimum = 0.0f, .maximum = 3300.0f},
    .type = espp::Joystick::Type::CIRCULAR,
    .center_deadzone_radius = 0.1f,
    .get_values = read_joystick,
});
while (true) {
  joystick.update();
  fmt::print("{}\n", joystick);
  std::this_thread::sleep_for(500ms);
}
```

The class has no task of its own: the position changes only when `update()` is
called. With `Type::CIRCULAR`, leave the deadbands of the two axes at 0 and use
`center_deadzone_radius` and `range_deadzone`.

## Example

The [example](./example) shows the use of the `Joystick` class to manage the
input from and perform mapping / calibration of joystick data from an analog
joystick.
