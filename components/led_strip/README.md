# LED Strip Component 

[![Badge](https://components.espressif.com/components/espp/led_strip/badge.svg)](https://components.espressif.com/components/espp/led_strip)

The `LedStrip` component provides APIs to control LED strips. It supports
various LED strip types, such as WS2812, WS2811, WS2813, SK6812, APA102, etc.
You can use it directly with an SPI driver to talk to APA102 LED strips, or you
can use it with a RMT driver (such as the `Rmt` component) to talk to WS2812,
WS2811, WS2813, SK6812, etc. LED strips.

## Usage

The Config struct accepts `std::span<const uint8_t>` for start and end frames,
allowing efficient use of memory. For backwards compatibility, you can:

- Use empty frames: `.start_frame = {}`
- Use the predefined `LedStrip::APA102_START_FRAME` vector (auto-converts to span)
- Use `std::array` with CTAD: `.start_frame = std::array{0x00, 0x00, 0x00, 0x00}`
- Pass any existing vector or array that will be converted to a span

### Colors and brightness

- `set_pixel` / `set_all` with an `espp::Rgb` or `espp::Hsv` take each color
  channel and the brightness as floats in [0.0, 1.0] (clamped).
- The `uint8_t` overloads take color components in [0, 255] and a brightness
  in [0, 31] (`LedStrip::MAX_BRIGHTNESS`, the default; larger values are
  clamped to 31).
- With `send_brightness = true` (APA102) the brightness is sent as the LED's
  5-bit global brightness and the color as given. With `send_brightness =
  false` (WS2812 and similar) the brightness scales the color bytes instead, so
  full brightness sends the color unchanged.
- `shift_left` / `shift_right` take a shift in (-num_leds, num_leds); a
  negative shift moves the LEDs the other way.

## Example

The [example](./example) shows the use of the `LedStrip` class to control a 5x5
array of RGB LEDs (SK6805).

