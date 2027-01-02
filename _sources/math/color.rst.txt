Color APIs
**********

The `color.hpp` header provides two classes for performing color management,
interpolation, and conversion - `espp::Rgb` and `espp::Hsv` which can be
converted between each other. The RGB (red, green, blue) color space provides
support for additive blending (which includes averaging, as opposed to
light-model-based mixing) and is therefore suited for producing gradients. In
the HSV (hue, saturation, value) color space, one number, the hue, goes through
all the colors.

Please see `Computer Graphics and Geometric Modeling: Implementation and
Algorithms <https://isidore.co/calibre/browse/book/5588>`_, specifically section
8.6 for more information.

* `Rgb` has `r`, `g` and `b` from 0 to 1, and can be made from a number such as
  `0xFF8000` too; `hex()` returns that number
* `Hsv` has `h` from 0 to 360, and `s` and `v` from 0 to 1
* `hsv()` and `rgb()` convert one into the other, and so do the constructors and
  the assignment
* Adding two RGB colors blends them: the result is their average
* Both can be printed with `libfmt`, and `color_code()` makes a `libfmt` style
  from a color, to print text in it

.. ------------------------------- Example -------------------------------------

.. toctree::

   color_example

.. ---------------------------- API Reference ----------------------------------

API Reference
-------------

.. include-build-file:: inc/color.inc
