# Touch Interface Component

[![Badge](https://components.espressif.com/components/espp/touch/badge.svg)](https://components.espressif.com/components/espp/touch)

The `touch` component defines shared touch data types and the runtime interface
used by ESPP touch controller drivers. It standardizes cached touch state,
single-point compatibility helpers, and runtime-polymorphic access for BSPs
(board support packages) that need to select between multiple touch controllers.
It has no driver for a chip itself: those, such as `Gt911` or `Cst816`, are
components of their own.

In addition to the `ITouchDevice` interface, the component provides the
type-erasure helpers `TouchDriverConcept`, `ITouchDriver`, `TouchDriverAdapter`,
and the `make_touch_driver()` factory. These let a BSP wrap any concrete driver
(e.g. `Gt911` or `St7123Touch`) in a single `std::shared_ptr<ITouchDriver>`
regardless of which controller is present at runtime.

## Features

- `TouchState` holds up to five touch points and the state of an optional
  button; `primary_point()` returns the first point.
- `TouchpadData` is the view with one point, for code which needs a single
  pointer. `TouchState::touchpad_data()` converts to it.
- `ITouchDevice` is the base class for a driver, which implements `update()` and
  `touch_state()`. It gets `get_touch_point()`, `get_home_button_state()` and
  `touchpad_data()` from the base class.
- `TouchDriverConcept` is the C++ concept for a driver: a class with `update()`,
  `get_touch_point()` and `get_home_button_state()`. It does not have to derive
  from `ITouchDevice`.
- `make_touch_driver()` wraps a shared pointer to such a driver as a
  `std::shared_ptr<ITouchDriver>`. `ITouchDriver::touch_state()` returns all the
  points if the driver has them, and the primary one otherwise.

## Usage

```cpp
#include <cstdio>
#include <memory>
#include <system_error>

#include "touch.hpp"

// a driver: a real one reads the state from its chip in update()
class FakeTouchDevice : public espp::ITouchDevice {
public:
  bool update(std::error_code &ec) override {
    ec.clear();
    state_.num_touch_points = 1;
    state_.points[0] = {.x = 120, .y = 64};
    return true; // there is new data
  }
  espp::TouchState touch_state() const override { return state_; }

protected:
  espp::TouchState state_;
};

// from here on the code does not depend on which driver it is
std::shared_ptr<espp::ITouchDriver> touch =
    espp::make_touch_driver(std::make_shared<FakeTouchDevice>());

std::error_code ec;
if (touch->update(ec)) {
  auto state = touch->touch_state();
  for (int i = 0; i < state.num_touch_points; i++) {
    printf("Point %d: %d, %d\n", i, state.points[i].x, state.points[i].y);
  }
}
```

The state is cached: only `update()` reads the hardware, so call it regularly,
or when the touch controller signals an interrupt.

## Example

The [example](./example) shows how to implement and consume the shared
`ITouchDevice` interface.
