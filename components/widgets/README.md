# Widgets Component

[![Badge](https://components.espressif.com/components/espp/widgets/badge.svg)](https://components.espressif.com/components/espp/widgets)

Small immediate-mode display elements for C++20. The application owns the data and clock.
This component depends on [render2d](../render2d). It needs no display driver or event loop.

![Charge meter, signal trace and segmented level indicator](./example/picture.png)

<!-- markdown-toc start - Don't edit this section. Run M-x markdown-toc-refresh-toc -->
**Table of Contents**

- [Widgets Component](#widgets-component)
  - [Use it](#use-it)
  - [Example](#example)

<!-- markdown-toc end -->

## Use it

Use `label` and `readout` once per picture with a render2d Renderer. They queue text using
the built-in font. Use the other widgets on a Raster with a pixel callback. Theme colors are
background, muted, accent, highlight. Pass palette indices for indexed storage or native RGB565
values for direct drawing. The caller controls the display byte order.

```cpp
#include <cstdint>
#include <span>

#include "widgets.hpp"

void draw_strip(int first, std::span<uint16_t> pixels) {
  using namespace espp;
  render2d::Raster surface(render2d::Rect{0, first, 240, 8},
      [&](int x, int y, uint16_t ink) { pixels[(y - first) * 240 + x] = ink; });
  widgets::Theme colors{0x0843, 0x2129, 0x97ff, 0xfd48};
  widgets::panel(surface, {4, 4, 232, 48}, 8, colors.muted);
  widgets::indicator(surface, {10, 10, 16, 16}, true, colors);
  widgets::segments(surface, {32, 12, 180, 12}, 18, 2, 0.65f, colors.accent, colors.background);
  widgets::ring(surface, 220, 34, 8, 2, 0.65f, colors);
}
```

Redraw for each intersecting strip, supplying at least 240 × 8 pixels in this example.
A panel with a positive border draws an outline. Use pill for fully rounded ends,
crosshair for an aiming mark, and sparkline for a normalized trace with non-finite gaps.
For a text overlay, set the renderer background to `std::nullopt` and render after the
widgets. Apply dirty-region detection to the completed strip.

## Example

The [example](./example) draws the picture above in eight-row strips on an ESP32-S3
or a computer. See the [API reference](https://esp-cpp.github.io/espp/display/widgets.html)
and [host tests](./test/widgets_host_test.cpp) for details.
