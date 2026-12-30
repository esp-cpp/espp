PNG APIs
********

PNG
---

The `png` component decodes PNG pictures, one row after another. It holds no more of the
picture than a few rows, so a large one can go to a display, or be made smaller, where there
is no room for all of it. It needs no other library.

* `info()` tells how large a picture is.
* `decode()` hands over each row, as four bytes for each pixel: red, green, blue, and how
  opaque it is.
* `decode_indices()` does the same with the numbers of the colors, for a picture that has a
  `palette()`: what :doc:`render2d <render2d>` and :doc:`render3d <render3d>` take as it is.

From Python (the `espp` package) this is `espp.png`.

.. toctree::

   png_example

.. ---------------------------- API Reference ----------------------------------

API Reference
-------------

.. include-build-file:: inc/png.inc
