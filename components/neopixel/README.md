# Neopixel Component

[![Badge](https://components.espressif.com/components/espp/neopixel/badge.svg)](https://components.espressif.com/components/espp/neopixel)

The `Neopixel` component provides APIs to control Neopixels: RGB LEDs which are
connected in a row to a single data pin, and can each have a color of their own.
It uses an RMT driver (via the `Rmt` component) to talk to WS2812, WS2811,
WS2813, SK6812, etc. LED strips.

## Features

- `set_color()` sets the color of one LED, `set_all()` the color of all of them,
  each with an `espp::Rgb` or an `espp::Hsv` color.
- `show()` sends the colors to the LEDs. The RMT peripheral makes the timing.
- `num_leds` in the `Config` is the length of the strip.
- `set_power()` switches a power pin, for boards which have one for their LED
  (`power_gpio`). The constructor switches it on.

## Usage

```cpp
#include <chrono>
#include <thread>

#include "neopixel.hpp"

using namespace std::chrono_literals;

espp::Neopixel led({
    .data_gpio = 39,  // Neopixel data pin on QtPy ESP32s3
    .power_gpio = 38, // Neopixel power pin on QtPy ESP32s3
    .num_leds = 1,
});

// red; nothing changes before show() is called
led.set_color(espp::Rgb(1.0f, 0.0f, 0.0f));
led.show();
std::this_thread::sleep_for(1s);

// once through the colors of the rainbow, at 20% brightness
for (int hue = 0; hue < 360; hue++) {
  led.set_all(espp::Hsv((float)hue, 1.0f, 0.2f));
  led.show();
  std::this_thread::sleep_for(10ms);
}

// off
led.set_all(espp::Rgb(0.0f, 0.0f, 0.0f));
led.show();
```

`show()` blocks until the data has been sent, which takes about 30 us per LED.
The LEDs keep their colors when the object is destroyed.

## Example

The [example](./example) shows the use of the `Neopixel` class to control an RGB
LED (WS2812).
