# Color Component

[![Badge](https://components.espressif.com/components/espp/color/badge.svg)](https://components.espressif.com/components/espp/color)

The `color.hpp` header provides two classes for performing color management,
interpolation, and conversion - `espp::Rgb` and `espp::Hsv` which can be
converted between each other. The RGB (red, green, blue) color space provides
support for additive blending (which includes averaging, as opposed to
light-model-based mixing) and is therefore suited for producing gradients. In
the HSV (hue, saturation, value) color space, one number, the hue, goes through
all the colors, from red (0) over green (120) and blue (240) back to red.

Please see [Computer Graphics and Geometric Modeling: Implementation and
Algorithms](https://isidore.co/calibre/browse/book/5588), specifically section
8.6 for more information.

## Features

- `espp::Rgb` has `r`, `g` and `b` from 0 to 1. It can be made from three
  floats, from a number such as `0xFF8000`, or from an `Hsv`.
- `espp::Hsv` has `h` from 0 to 360, and `s` and `v` from 0 to 1.
- `hsv()` and `rgb()` convert one into the other, and so do the constructors and
  `=`.
- `+` and `+=` blend two RGB colors: the result is their average.
- `hex()` returns an RGB color as `0xRRGGBB`.
- Both can be printed with `libfmt`. An `Rgb` is printed as floats, with `{:d}`
  as integers from 0 to 255, and with `{:x}` as a hex number.
- `espp::color_code()` makes a `libfmt` style from a color, to print text in it.

## Usage

```cpp
#include "color.hpp"
#include "format.hpp"

// go through the colors
for (float hue = 0.0f; hue < 360.0f; hue += 30.0f) {
  espp::Hsv hsv(hue, 1.0f, 1.0f);
  espp::Rgb rgb = hsv.rgb();
  fmt::print(espp::color_code(rgb), "HSV {} -> RGB {}\n", hsv, rgb);
}

// blend two colors
espp::Rgb red(1.0f, 0.0f, 0.0f);
espp::Rgb white(0xFFFFFF);
espp::Rgb pink = red + white;
fmt::print(espp::color_code(pink), "pink: {0:d}, {0:x}\n", pink);

// and back to HSV
espp::Hsv pink_hsv = pink.hsv();
fmt::print("hue: {}, saturation: {}, value: {}\n", pink_hsv.h, pink_hsv.s, pink_hsv.v);
```

If one of the three floats given to the constructor of `Rgb` is above 1, all
three are divided by 255.

## Example

The [example](./example) shows how to use the various classes exposed in the
`color` component to manipulate and convert between color data.
