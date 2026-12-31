# Instruments Component

[![Badge](https://components.espressif.com/components/espp/instruments/badge.svg)](https://components.espressif.com/components/espp/instruments)

C++20 drawing helpers for [widgets](../widgets) and [render2d](../render2d).
They have no device, timing or input dependencies. Use them on a whole canvas or on
each visible strip. Pass colors in the target's representation.

![Radar, signal trace, spectrum and depth grid](./example/dashboard.gif)

<!-- markdown-toc start - Don't edit this section. Run M-x markdown-toc-refresh-toc -->
**Table of Contents**

- [Instruments Component](#instruments-component)
  - [Use it](#use-it)
  - [Example](#example)

<!-- markdown-toc end -->

## Use it

```cpp
#include "instruments.hpp"

void draw_radar(const auto &canvas, float seconds) {
  using namespace espp;
  constexpr widgets::Theme colors{0x2129, 0x52d2, 0x5e59, 0x97ff};
  constexpr render2d::PixelPoint contacts[] = {{54, 56}, {80, 62}};
  instruments::Radar{64, 64, 58, 4}.draw(canvas, seconds * 2.4f, colors, contacts);
  instruments::target(canvas, 54, 56, 13, colors.highlight);
}
```

- Radar takes a clockwise sweep angle in radians from the right. Contacts use absolute pixels.
  Target draws four tracking brackets. Supply your own detection and lock logic.
- Compass takes a clockwise heading in radians from north. The highlighted ray points north
  relative to the instrument. Horizon takes normalized pitch (−1 to 1) and roll in radians.
  Vector draws a ray from its origin at a clockwise angle from the right.
- Scope and spectrum use normalized samples. A non-finite sample breaks the trace or skips a bin.
  Acquisition, triggering and frequency transforms belong to the caller.
- Heatmap takes a row-major array of precolored cells. It returns false on missing data or
  nonpositive dimensions. Map sensor values to colors and choose the color for invalid returns.

## Example

The [example](./example) draws the picture above in eight-row strips on an ESP32-S3
or a computer. See the [API reference](https://esp-cpp.github.io/espp/display/instruments.html)
and [host tests](./test/instruments_host_test.cpp) for details.
